// SENTINEL ROVER - ESP32-CAM (AI THINKER)
// Stable fixed-IP MJPEG stream, JPEG capture, flash LED, and Wi-Fi reconnect.
// Light endpoints: GET /light/on, /light/off, /light/status. Auto-off: 60 seconds.
// Safety: onboard LED is for short-term illumination, not a continuous headlight.
// Camera WiFi: Hybrid_Robot  |  Camera IP: 192.168.4.200

#include <Arduino.h>
#include <WiFi.h>
#include "esp_camera.h"
#include "esp_http_server.h"

// --- Robot ESP32 DevKit access point ---
// Use a private secrets.h file; AP credentials must match the rover sketch.
#if !__has_include("secrets.h")
  #error "Missing secrets.h: copy secrets.example.h to secrets.h and configure Wi-Fi locally."
#endif
#include "secrets.h"
const char* WIFI_SSID = SENTINEL_CAMERA_WIFI_SSID;
const char* WIFI_PASSWORD = SENTINEL_CAMERA_WIFI_PASSWORD;
IPAddress CAMERA_IP(192, 168, 4, 200);
IPAddress GATEWAY_IP(192, 168, 4, 1);
IPAddress SUBNET(255, 255, 255, 0);

// --- AI-Thinker ESP32-CAM / OV2640 pins ---
#define PWDN_GPIO_NUM   32
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM    0
#define SIOD_GPIO_NUM   26
#define SIOC_GPIO_NUM   27
#define Y9_GPIO_NUM     35
#define Y8_GPIO_NUM     34
#define Y7_GPIO_NUM     39
#define Y6_GPIO_NUM     36
#define Y5_GPIO_NUM     21
#define Y4_GPIO_NUM     19
#define Y3_GPIO_NUM     18
#define Y2_GPIO_NUM      5
#define VSYNC_GPIO_NUM  25
#define HREF_GPIO_NUM   23
#define PCLK_GPIO_NUM   22

// The AI Thinker ESP32-CAM white LED is wired internally to GPIO4.
// GPIO4 shares the SD-card D1 signal: this sketch does not initialize microSD.
constexpr uint8_t FLASH_LED_PIN = 4;
constexpr uint32_t FLASH_MAX_ON_MS = 60000UL;
bool flashIsOn = false;
uint32_t flashOnAt = 0;

void setFlashLed(bool enabled) {
  digitalWrite(FLASH_LED_PIN, enabled ? HIGH : LOW);
  flashIsOn = enabled;
  flashOnAt = enabled ? millis() : 0;
}

httpd_handle_t pageServer = NULL;
httpd_handle_t streamServer = NULL;

// Connection management: keep the HTTP server running across short Wi-Fi drops.
// If startup occurs before the rover AP is ready, reconnect from loop() rather
// than returning permanently from setup().
constexpr uint32_t WIFI_RETRY_INTERVAL_MS = 7000UL;
constexpr uint32_t HTTP_SERVER_RETRY_INTERVAL_MS = 5000UL;
uint32_t lastWifiRetryAt = 0;
uint32_t lastServerRetryAt = 0;
bool wasWifiConnected = false;

const char INDEX_HTML[] PROGMEM = R"HTML(
<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>SENTINEL Camera</title>
<style>
body{font-family:Arial,sans-serif;background:#101827;color:#fff;text-align:center;margin:0;padding:18px}
main{max-width:620px;margin:auto}.box{background:#1e293b;border-radius:16px;padding:18px;margin:14px 0}
img{display:block;width:100%;height:auto;background:#0b1220;border-radius:10px;margin:12px auto}
button{padding:14px 18px;margin:5px;border:0;border-radius:10px;background:#2563eb;color:white;font-size:16px;cursor:pointer}
.small{color:#9ca3af;font-size:13px}
</style></head><body><main>
<h2>SENTINEL Rover - ESP32-CAM</h2>
<div class="box"><h3>Live Video</h3>
<img id="live" alt="Click Start Stream to view video">
<button onclick="startStream()">Start Stream</button>
<button onclick="stopStream()">Stop Stream</button></div>
<div class="box"><h3>Camera Flash LED</h3>
<button onclick="setLight(true)">LIGHT ON</button>
<button onclick="setLight(false)">LIGHT OFF</button>
<p class="small" id="lightStatus">Checking LED status...</p>
<p class="small">Auto-off after 60 seconds to reduce heating.</p></div>
<div class="box"><h3>One-click Photo</h3>
<button onclick="capturePhoto()">Capture &amp; Download</button>
<p id="message" class="small">Photos download to your device.</p></div>
<p class="small">Camera: 192.168.4.200 | Stream: port 81</p>
<script>
function startStream(){document.getElementById('live').src='http://'+location.hostname+':81/stream?t='+Date.now();}
function stopStream(){document.getElementById('live').removeAttribute('src');}
async function setLight(enabled){
  const status=document.getElementById('lightStatus');
  try {
    const response=await fetch('/light/'+(enabled?'on':'off'),{cache:'no-store'});
    if(!response.ok)throw new Error('HTTP '+response.status);
    const state=await response.json();
    status.textContent=state.on?'FLASH ON (60 sec maximum)':'FLASH OFF';
  }catch(error){status.textContent='Light error: '+error.message;}
}
async function refreshLight(){
  try{
    const r=await fetch('/light/status',{cache:'no-store'});
    if(!r.ok)return;
    const s=await r.json();
    document.getElementById('lightStatus').textContent=s.on?'FLASH ON':'FLASH OFF';
  }catch(error){}
}
setInterval(refreshLight,5000);
refreshLight();
async function capturePhoto(){
  const msg=document.getElementById('message');
  msg.textContent='Capturing...';
  try {
    const r=await fetch('/capture?t='+Date.now(),{cache:'no-store'});
    if(!r.ok)throw new Error('Camera returned '+r.status);
    const blob=await r.blob();
    const url=URL.createObjectURL(blob);
    const a=document.createElement('a');
    a.href=url;
    a.download='sentinel_photo_'+new Date().toISOString().replace(/[:.]/g,'-')+'.jpg';
    document.body.appendChild(a);a.click();a.remove();
    setTimeout(()=>URL.revokeObjectURL(url),1000);
    msg.textContent='Photo downloaded!';
  }catch(e){msg.textContent='Capture failed: '+e.message;}
}
</script></main></body></html>
)HTML";

esp_err_t indexHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

// JSON response with CORS for control requests from the 192.168.4.1 dashboard.
esp_err_t sendLightStatus(httpd_req_t *req) {
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, flashIsOn ? "{\"on\":true}" : "{\"on\":false}", HTTPD_RESP_USE_STRLEN);
}

esp_err_t lightOnHandler(httpd_req_t *req) {
  setFlashLed(true);
  return sendLightStatus(req);
}

esp_err_t lightOffHandler(httpd_req_t *req) {
  setFlashLed(false);
  return sendLightStatus(req);
}

esp_err_t lightStatusHandler(httpd_req_t *req) {
  return sendLightStatus(req);
}

esp_err_t captureHandler(httpd_req_t *req) {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Capture failed");
    return ESP_FAIL;
  }
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  esp_err_t result = httpd_resp_send(req, (const char *)fb->buf, fb->len);
  esp_camera_fb_return(fb);
  return result;
}

esp_err_t streamHandler(httpd_req_t *req) {
  esp_err_t result = httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=frame");
  if (result != ESP_OK) return result;
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
  char header[80];
  while (WiFi.status() == WL_CONNECTED) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) { result = ESP_FAIL; break; }
    int n = snprintf(header, sizeof(header),
                     "\r\n--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                     (unsigned)fb->len);
    result = httpd_resp_send_chunk(req, header, n);
    if (result == ESP_OK) result = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    if (result != ESP_OK) break;  // browser disconnected
    delay(30);
  }
  return result;
}

void startServers() {
  // Register handlers once; do not create duplicate server tasks on reconnect.
  if (pageServer == NULL) {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    config.max_uri_handlers = 8;
    config.stack_size = 8192;
    config.lru_purge_enable = true;
    if (httpd_start(&pageServer, &config) == ESP_OK) {
    httpd_uri_t indexUri = { .uri = "/", .method = HTTP_GET, .handler = indexHandler, .user_ctx = NULL };
    httpd_uri_t captureUri = { .uri = "/capture", .method = HTTP_GET, .handler = captureHandler, .user_ctx = NULL };
    httpd_register_uri_handler(pageServer, &indexUri);
    httpd_register_uri_handler(pageServer, &captureUri);
    // Register light endpoints on the same HTTP server as the camera page.
    httpd_uri_t lightOnUri = { .uri = "/light/on", .method = HTTP_GET, .handler = lightOnHandler, .user_ctx = NULL };
    httpd_uri_t lightOffUri = { .uri = "/light/off", .method = HTTP_GET, .handler = lightOffHandler, .user_ctx = NULL };
    httpd_uri_t lightStatusUri = { .uri = "/light/status", .method = HTTP_GET, .handler = lightStatusHandler, .user_ctx = NULL };
    httpd_register_uri_handler(pageServer, &lightOnUri);
    httpd_register_uri_handler(pageServer, &lightOffUri);
    httpd_register_uri_handler(pageServer, &lightStatusUri);
    } else {
      Serial.println("Camera HTTP server (port 80) could not start; will retry.");
    }
  }
  if (streamServer == NULL) {
    httpd_config_t streamConfig = HTTPD_DEFAULT_CONFIG();
    streamConfig.server_port = 81;
    streamConfig.ctrl_port += 1;
    streamConfig.stack_size = 8192;
    streamConfig.send_wait_timeout = 3;
    streamConfig.lru_purge_enable = true;
    if (httpd_start(&streamServer, &streamConfig) == ESP_OK) {
    httpd_uri_t streamUri = { .uri = "/stream", .method = HTTP_GET, .handler = streamHandler, .user_ctx = NULL };
    httpd_register_uri_handler(streamServer, &streamUri);
    } else {
      Serial.println("Camera stream server (port 81) could not start; will retry.");
    }
  }
}

void setup() {
  Serial.begin(115200);
  // Ensure the flash is OFF by default, including after any reset.
  pinMode(FLASH_LED_PIN, OUTPUT);
  setFlashLed(false);
  Serial.println("\nStarting SENTINEL Camera...");

  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = FRAMESIZE_VGA;
  config.jpeg_quality = 12;
  config.fb_count = 1;
  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  config.fb_location = CAMERA_FB_IN_DRAM;
  if (psramFound()) {
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.fb_count = 2;
    config.grab_mode = CAMERA_GRAB_LATEST;
  } else {
    config.frame_size = FRAMESIZE_QVGA;
  }

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera initialization failed: 0x%x\n", err);
    return;
  }

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);       // Reduces latency/stalls in continuous MJPEG video.
  WiFi.setAutoReconnect(true);
  if (!WiFi.config(CAMERA_IP, GATEWAY_IP, SUBNET)) {
    Serial.println("Warning: static IP setup failed");
  }
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  lastWifiRetryAt = millis();
  Serial.println("Connecting to Hybrid_Robot. Automatic retry enabled.");
  // Do not block or return when the rover AP is initially unavailable.
  // loop() connects to Wi-Fi and starts the web servers once ready.
}

void loop() {
  // Limit how long the onboard LED can remain continuously powered.
  if (flashIsOn && (uint32_t)(millis() - flashOnAt) >= FLASH_MAX_ON_MS) {
    setFlashLed(false);
  }

  const bool connected = (WiFi.status() == WL_CONNECTED);
  if (connected != wasWifiConnected) {
    wasWifiConnected = connected;
    if (connected) {
      Serial.print("CAM Wi-Fi CONNECTED. IP: ");
      Serial.println(WiFi.localIP());
      Serial.println("Stream: http://192.168.4.200:81/stream");
    } else {
      Serial.println("CAM Wi-Fi DISCONNECTED. Reconnection pending.");
      // Do not shut down HTTP tasks: sockets are recreated on reconnection.
    }
  }

  if (!connected && (uint32_t)(millis() - lastWifiRetryAt) >= WIFI_RETRY_INTERVAL_MS) {
    lastWifiRetryAt = millis();
    Serial.println("CAM Wi-Fi reconnect attempt...");
    // WiFi.reconnect() usually succeeds for an already-configured station.
    // WiFi.begin() is also used when the first connection never succeeded.
    if (!WiFi.reconnect()) WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }

  if (connected && (pageServer == NULL || streamServer == NULL) &&
      (uint32_t)(millis() - lastServerRetryAt) >= HTTP_SERVER_RETRY_INTERVAL_MS) {
    lastServerRetryAt = millis();
    startServers();
  }

  delay(100);
}
