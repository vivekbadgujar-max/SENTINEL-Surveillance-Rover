/*
 * SENTINEL - Wi-Fi Surveillance Rover Controller
 * ------------------------------------------------------------
 * Target hardware : ESP32 DevKit V1 (Arduino-ESP32 core 3.x)
 * Companion board : AI-Thinker ESP32-CAM, fixed IP 192.168.4.200
 * User interface  : Responsive HTTP dashboard at 192.168.4.1
 *
 * Features
 *   - Manual press-and-hold differential drive with an inactivity watchdog.
 *   - Ultrasonic obstacle avoidance with an SG90 scanning servo.
 *   - Explicit ARM/DISARM interlock for autonomous motor movement.
 *   - ESP32-CAM live video, JPEG capture, gallery, recording, and flash LED.
 *   - Photo capture in both modes with a server-side motor pause interlock.
 *   - Browser video recording in both modes (CORS-enabled stream required).
 *   - Hardware emergency cutoff support and a separate software E-stop.
 *
 * Dashboard customization
 *   Network diagnostic rows (phone hotspot / AP client count) are hidden.
 *   Wi-Fi AP and optional hotspot client connectivity are unchanged.
 *
 * Safety notes
 *   - The 30 cm obstacle threshold is NOT a verified stopping distance.
 *   - One forward-scanning sensor does not measure clearance behind the rover;
 *     autonomous reverse is deliberately disabled.
 *   - PWM duty is not current limiting. Check combined motor startup/stall
 *     current, BTS7960 thermal margins, branch wiring, and fuse coordination
 *     before operating all four motors under load.
 *   - The 3S LiPo battery requires an independent physical cutoff. A browser
 *     STOP command or software watchdog is not a hardware fail-safe.
 *   - Never bridge ESP32 USB 5V with an unprotected external 5V supply.
 *
 * Keep private Wi-Fi credentials out of any public repository.
 *
 * Revision: Wi-Fi reconnection and hotspot support (2026-12-14).
 * Public repository edition: credentials separated into secrets.h.
 */
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <LittleFS.h>

// Network configuration -----------------------------------------------------
// The ESP32 hosts the Hybrid_Robot access point for camera and dashboard
// traffic. Station mode additionally joins the user's 2.4 GHz phone hotspot.
// Both interfaces share a single Wi-Fi radio/channel; hotspot channel changes
// can interrupt ESP32-CAM connectivity. Keep hotspot settings stable.
//
// Credentials are provided through a private, locally created secrets.h.
// Copy secrets.example.h to secrets.h in THIS sketch folder. Never commit
// secrets.h or paste configured credentials into tracked source files.
#if !__has_include("secrets.h")
  #error "Missing secrets.h: copy secrets.example.h to secrets.h and configure Wi-Fi locally."
#endif
#include "secrets.h"

constexpr bool ENABLE_STA_HOTSPOT = SENTINEL_HOTSPOT_ENABLED;
const char* HOTSPOT_SSID = SENTINEL_HOTSPOT_SSID;
const char* HOTSPOT_PASS = SENTINEL_HOTSPOT_PASSWORD;
const char* ROBOT_SSID   = SENTINEL_AP_SSID;
const char* ROBOT_PASS   = SENTINEL_AP_PASSWORD;

IPAddress robotIP(192, 168, 4, 1);
IPAddress robotGW(192, 168, 4, 1);
IPAddress robotMask(255, 255, 255, 0);
WebServer server(80);

String mode = "MANUAL";
String motion = "STOP";
bool emergency = false;
unsigned long lastDriveCommand = 0;
// Held browser buttons send heartbeats approximately every 160ms.
// Button release sends STOP; lost Wi-Fi or hung browser => watchdog stops in 500ms.
int lastThrottleSign = 0;
bool reverseNeedsNeutral = false;
constexpr int MAX_SAFE_PWM = 90; // Modest test-only increase from 80/255; NOT a current limit.
const size_t MAX_PHOTO_BYTES = 400 * 1024;
// Keep the existing LittleFS partition scheme; back up gallery images before flashing. 

// Motor control --------------------------------------------------------------
// Two BTS7960 H-bridges implement independent left/right differential drive.
// Two Johnson geared motors are wired in parallel on each side. Verify the
// actual combined current before any ground-level or sustained operation.
constexpr uint8_t LEFT_RPWM  = 18;
constexpr uint8_t LEFT_LPWM  = 19;
constexpr uint8_t RIGHT_RPWM = 21;
constexpr uint8_t RIGHT_LPWM = 22;

constexpr uint32_t MOTOR_PWM_HZ = 1000;
constexpr uint8_t MOTOR_PWM_BITS = 8;
// SMALL test-only increase from previous firmware; not a current limit.
// Do NOT operate loaded/on ground until 4-motor current, driver thermal limits,
// wiring and 10A fuse coordination have been measured/verified.
constexpr uint8_t MOTOR_DUTY = 90; // legacy manual command path, matches MAX_SAFE_PWM
constexpr uint8_t AUTO_DUTY = 80;  // was 65; motor starting current can be high even at low PWM
// If a physically installed SIDE drives backwards for FORWARD, set true.
constexpr bool LEFT_INVERT = false;
constexpr bool RIGHT_INVERT = false;
// Browser sends control heartbeat while button is physically pressed. Lost heartbeat => STOP.
constexpr unsigned long MOTOR_WATCHDOG_MS = 500;
bool motorReady = false;
// Ignore reordered packets: a late FORWARD must never undo a newer STOP.
uint64_t latestHoldSequence = 0;
// A short zero-output pause is enforced before motor direction reversal.
int lastHoldTravel = 0;
unsigned long reversalPauseUntil = 0;
unsigned long holdNeutralUntil = 0;

/** Write zero duty to every motor PWM output. */
void stopOutputs() {
  if (!motorReady) return;
  ledcWrite(LEFT_RPWM, 0);
  ledcWrite(LEFT_LPWM, 0);
  ledcWrite(RIGHT_RPWM, 0);
  ledcWrite(RIGHT_LPWM, 0);
}

/** Cancel active motor output and reset the reported motion. */
void stopRobot() {
  stopOutputs();
  motion = "STOP";
  lastDriveCommand = 0;
}

/**
 * Apply signed 8-bit PWM to one BTS7960 H-bridge.
 * Positive: RPWM; negative: LPWM; zero: both inactive.
 */
void driveSide(uint8_t rpwm, uint8_t lpwm, int signedDuty) {
  ledcWrite(rpwm, 0);
  ledcWrite(lpwm, 0);
  if (signedDuty > 0) ledcWrite(rpwm, (uint32_t)signedDuty);
  else if (signedDuty < 0) ledcWrite(lpwm, (uint32_t)(-signedDuty));
}

void applyManualDirection(const String &dir) {
  if (!motorReady) { stopRobot(); return; }
  int l=0, r=0;
  if      (dir == "FORWARD")  { l = MOTOR_DUTY;  r = MOTOR_DUTY; }
  else if (dir == "BACKWARD") { l = -MOTOR_DUTY; r = -MOTOR_DUTY; }
  else if (dir == "LEFT")     { l = -MOTOR_DUTY; r = MOTOR_DUTY; }
  else if (dir == "RIGHT")    { l = MOTOR_DUTY;  r = -MOTOR_DUTY; }
  else { stopRobot(); return; }
  if (LEFT_INVERT) l = -l;
  if (RIGHT_INVERT) r = -r;
  driveSide(LEFT_RPWM, LEFT_LPWM, l);
  driveSide(RIGHT_RPWM, RIGHT_LPWM, r);
}

/** Configure motor PWM outputs in the stopped state. */
bool initMotorPins() {
  constexpr uint8_t motorPins[] = {LEFT_RPWM, LEFT_LPWM, RIGHT_RPWM, RIGHT_LPWM};
  for (uint8_t pin : motorPins) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);  // Safe idle level before PWM starts
  }
  bool ok = true;
  for (uint8_t pin : motorPins) ok = ledcAttach(pin, MOTOR_PWM_HZ, MOTOR_PWM_BITS) && ok;
  motorReady = ok;
  stopOutputs();
  return ok;
}



// Ultrasonic range sensing and autonomous navigation ------------------------
// One HC-SR04 sensor is rotated by a servo to measure front, left, and right.
// The ECHO signal MUST be reduced to ESP32-safe 3.3V using the existing divider.
constexpr uint8_t TRIG_PIN = 25;
constexpr uint8_t ECHO_PIN = 26; // REQUIRED 5V->3.3V resistor divider on ECHO
constexpr uint8_t SERVO_PIN = 27;
// Autonomous motion is available only after explicit dashboard arming.
// Every restart and every fresh AUTO session resets the arm interlock.
constexpr bool AUTO_MOTOR_ENABLE = true;
bool autoMotorArmed = false;
// Treat <=30 cm as blocked in every measured direction.
// This is an ultrasonic decision threshold, not a guaranteed stopping distance.
constexpr uint16_t CLEARANCE_CM = 30;
constexpr uint16_t AUTO_TURN_MS = 450; // timed pivot; calibrate with wheels lifted
constexpr uint32_t AUTO_RETRY_MS = 1800; // when blocked or a sensor read fails
constexpr uint16_t SERVO_SETTLE_MS = 600; // matches successful standalone scanning test
constexpr uint32_t AUTO_HEARTBEAT_TIMEOUT_MS = 2500;
// Fast front scan while driving; timed side scans still use multi-ping filter.
constexpr uint32_t FRONT_MEASURE_INTERVAL_MS = 75;
constexpr uint8_t SERVO_CENTER_DEG = 90;
constexpr uint8_t SERVO_LEFT_DEG = 150;
constexpr uint8_t SERVO_RIGHT_DEG = 30;
bool sensorReady = false;
int frontCm = -1, leftCm = -1, rightCm = -1;
unsigned long lastAutoHeartbeat = 0, stageSince = 0, lastFrontMeasure = 0;
bool turnLeftNext = true;

// Camera capture interlock ---------------------------------------------------
// Keep motors OFF while the browser retrieves a JPEG and uploads it to flash.
// A previously armed AUTO run can resume only after a successful upload,
// an active control heartbeat, and a fresh front-distance measurement.
// A failed/abandoned capture always leaves autonomous motors DISARMED.
constexpr uint32_t PHOTO_SESSION_TIMEOUT_MS = 15000UL;
bool photoCaptureActive = false;
bool photoResumeWasArmed = false;
bool photoSavedInSession = false;
unsigned long photoSessionStartedAt = 0;

/** Cancel a pending capture without restarting motor output. */
void cancelPhotoSession() {
  photoCaptureActive = false;
  photoResumeWasArmed = false;
  photoSavedInSession = false;
  photoSessionStartedAt = 0;
}


enum class AutoStage : uint8_t {
  OFF, CENTERING, FRONT_CHECK, CRUISE, LOOK_LEFT, LOOK_RIGHT,
  CENTER_AFTER_SCAN, TURNING, BLOCKED, SENSOR_ERROR
};
// Explicit declaration prevents Arduino's automatic prototype generator from
// referencing AutoStage before the enum is declared.
void setAutoStage(AutoStage state, const char* title);
AutoStage autoStage = AutoStage::OFF;
String autoState = "IDLE";

// Servo calibration verified in the standalone ESP32Servo test:
// attach(GPIO27, 500, 2400); write(30), write(90), write(150).
// Match that exact pulse mapping in the integrated LEDC firmware.
constexpr uint32_t SERVO_MIN_US = 500;
constexpr uint32_t SERVO_MAX_US = 2400;
constexpr uint32_t SERVO_PERIOD_US = 20000; // 50 Hz
void servoAngle(uint8_t angle) {
  if (!sensorReady) return;
  if (angle > 180) angle = 180;
  const uint32_t pulseUs = SERVO_MIN_US +
      ((uint32_t)angle * (SERVO_MAX_US - SERVO_MIN_US)) / 180UL;
  const uint32_t duty = (pulseUs * 65535UL) / SERVO_PERIOD_US;
  ledcWrite(SERVO_PIN, duty);
}
void centerServo() {
  servoAngle(SERVO_CENTER_DEG);
}

bool initSensors() {
  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);
  // Attach motor channels first so the 50 Hz servo gets its own LEDC timer.
  sensorReady = ledcAttach(SERVO_PIN, 50, 16);
  centerServo();
  return sensorReady;
}

// Ultrasonic filtering: three measurements spaced by at least 60 ms.
// Two plausible returns are required to authorize a clear path. A single
// close return can request STOP, but NO ECHO can never authorize movement.
/** Return one sonar distance in centimeters, or -1 when invalid. */
int singleDistanceCm() {
  if (digitalRead(ECHO_PIN) == HIGH) return -1; // line stuck/high, do not trust
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(3);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  const unsigned long us = pulseIn(ECHO_PIN, HIGH, 26000UL);
  if (!us) return -1;
  const int cm = (int)(us * 0.0343f / 2.0f);
  return (cm >= 2 && cm <= 400) ? cm : -1;
}

/** Filter three sonar samples; never classify an invalid echo as clear. */
int distanceCm() {
  int values[3];
  uint8_t valid = 0;
  for (uint8_t i=0; i<3; ++i) {
    if (i) delay(60); // ultrasonic sound has time to dissipate
    const int cm = singleDistanceCm();
    if (cm > 0) values[valid++] = cm;
  }
  if (valid == 0) return -1;
  if (valid == 1) {
    // A single close echo can still force an obstacle STOP; a single far echo
    // is not sufficiently reliable to authorise motion.
    return values[0] <= CLEARANCE_CM ? values[0] : -1;
  }
  if (valid == 2) {
    // Conservative on disagreement, but not overly jittery for close values.
    const int diff = abs(values[0]-values[1]);
    return diff <= 8 ? (values[0]+values[1])/2 : min(values[0],values[1]);
  }
  // Median of three suppresses a single close/far outlier.
  if (values[0] > values[1]) {int t=values[0];values[0]=values[1];values[1]=t;}
  if (values[1] > values[2]) {int t=values[1];values[1]=values[2];values[2]=t;}
  if (values[0] > values[1]) {int t=values[0];values[0]=values[1];values[1]=t;}
  return values[1];
}

void setAutoStage(AutoStage state, const char* title) {
  autoStage = state;
  autoState = title;
  stageSince = millis();
}

// Call after stopRobot() whenever leaving AUTO.
void endAuto(const char* why="IDLE") {
  autoStage = AutoStage::OFF;
  autoState = why;
  centerServo();
}
void autoError(const char* why) {
  stopRobot();
  centerServo();
  setAutoStage(AutoStage::SENSOR_ERROR, why); // latched until mode reselected
}
void startAuto() {
  stopRobot();
  cancelPhotoSession();
  autoMotorArmed = false; // every new AUTO session requires deliberate re-arming
  frontCm = leftCm = rightCm = -1;
  lastAutoHeartbeat = millis();
  centerServo();
  setAutoStage(AutoStage::CENTERING, "CENTERING");
}

void autoDrive(int left, int right, const char* description) {
  if (!AUTO_MOTOR_ENABLE || !autoMotorArmed || !motorReady) {
    stopRobot();
    return;
  }
  if (LEFT_INVERT) left = -left;
  if (RIGHT_INVERT) right = -right;
  driveSide(LEFT_RPWM, LEFT_LPWM, left);
  driveSide(RIGHT_RPWM, RIGHT_LPWM, right);
  motion = description;
}

/**
 * Run one iteration of the autonomous navigation state machine.
 * The loop is predominantly non-blocking except for ultrasonic measurements.
 * Physical reversing is not permitted without rear range sensing.
 */
void serviceAuto() {
  if (mode != "AUTO" || emergency || autoStage == AutoStage::OFF) return;
  unsigned long now = millis();
  if (photoCaptureActive) {
    stopRobot();
    return;
  }
  if (now - lastAutoHeartbeat > AUTO_HEARTBEAT_TIMEOUT_MS) {
    stopRobot();
    cancelPhotoSession();
    autoMotorArmed = false;
    mode = "MANUAL";
    endAuto("CONTROL LOST - STOPPED");
    Serial.println("AUTO STOP: dashboard heartbeat lost");
    return;
  }
  switch (autoStage) {
  case AutoStage::CENTERING:
    if (now - stageSince >= SERVO_SETTLE_MS)
      setAutoStage(AutoStage::FRONT_CHECK, "MEASURING FRONT");
    break;
  case AutoStage::FRONT_CHECK:
    frontCm = distanceCm();
    if (frontCm < 0) {autoError("NO FRONT ECHO - STOPPED"); break;}
    lastFrontMeasure = millis();
    if (frontCm > CLEARANCE_CM) {
      // A single servo sonar cannot monitor sides while looking forward.
      // Clear stale side readings; they are only current during a stopped scan.
      leftCm = rightCm = -1;
      autoDrive(AUTO_DUTY, AUTO_DUTY, "FORWARD");
      setAutoStage(AutoStage::CRUISE, autoMotorArmed ? "DRIVING" : "FRONT CLEAR - UNARMED");
    } else {
      stopRobot();
      servoAngle(SERVO_LEFT_DEG);
      setAutoStage(AutoStage::LOOK_LEFT, "SCANNING LEFT");
    }
    break;
  case AutoStage::CRUISE:
    if (now - lastFrontMeasure < FRONT_MEASURE_INTERVAL_MS) break;
    lastFrontMeasure = millis();
    // Single fast ping while cruising. No echo -> STOP, never treat as clear.
    frontCm = singleDistanceCm();
    if (frontCm < 0) {autoError("NO FRONT ECHO - STOPPED"); break;}
    if (frontCm <= CLEARANCE_CM) {
      stopRobot();
      servoAngle(SERVO_LEFT_DEG);
      setAutoStage(AutoStage::LOOK_LEFT, "SCANNING LEFT");
    }
    break;
  case AutoStage::LOOK_LEFT:
    if (now - stageSince < SERVO_SETTLE_MS) break;
    leftCm = distanceCm();
    if (leftCm < 0) {autoError("NO LEFT ECHO - STOPPED"); break;}
    servoAngle(SERVO_RIGHT_DEG);
    setAutoStage(AutoStage::LOOK_RIGHT, "SCANNING RIGHT");
    break;
  case AutoStage::LOOK_RIGHT:
    if (now - stageSince < SERVO_SETTLE_MS) break;
    rightCm = distanceCm();
    if (rightCm < 0) {autoError("NO RIGHT ECHO - STOPPED"); break;}
    centerServo();
    setAutoStage(AutoStage::CENTER_AFTER_SCAN, "CENTERING AFTER SCAN");
    break;
  case AutoStage::CENTER_AFTER_SCAN:
    if (now - stageSince < SERVO_SETTLE_MS) break;
    if (leftCm <= CLEARANCE_CM && rightCm <= CLEARANCE_CM) {
      stopRobot();
      setAutoStage(AutoStage::BLOCKED, "BOTH SIDES BLOCKED - STOPPED");
      break;
    }
    turnLeftNext = leftCm >= rightCm;
    if (turnLeftNext) autoDrive(-AUTO_DUTY, AUTO_DUTY, "LEFT");
    else autoDrive(AUTO_DUTY, -AUTO_DUTY, "RIGHT");
    setAutoStage(AutoStage::TURNING, turnLeftNext ?
      (autoMotorArmed ? "TURNING LEFT" : "TURN LEFT - UNARMED") :
      (autoMotorArmed ? "TURNING RIGHT" : "TURN RIGHT - UNARMED"));
    break;
  case AutoStage::TURNING:
    if (now - stageSince < AUTO_TURN_MS) break;
    stopRobot();
    centerServo();
    setAutoStage(AutoStage::CENTERING, "CHECKING NEW HEADING");
    break;
  case AutoStage::BLOCKED:
    // If front, left and right are all blocked at <=30cm, STOP.
    // With ONE forward-mounted scanning sensor, there is NO REAR measurement.
    // Never reverse automatically into an unobserved obstacle.
    // Stay stopped and retry the scan periodically until a safe direction opens.
    if (now-stageSince >= AUTO_RETRY_MS) {
      centerServo();
      setAutoStage(AutoStage::CENTERING, "BLOCKED - RECHECKING");
    }
    break;
  case AutoStage::SENSOR_ERROR:
    // No echo is NOT an open path. Retry while stopped; never drive blindly.
    if (now-stageSince >= AUTO_RETRY_MS) {
      centerServo();
      setAutoStage(AutoStage::CENTERING, "SENSOR RETRY");
    }
    break;
  case AutoStage::OFF:
    break;
  }
}


bool fsReady = false;
File uploadFile;
String uploadPath, uploadError;
bool uploadOk = false;
size_t uploadBytes = 0;

const char PAGE[] PROGMEM = R"HTML(
<!doctype html>
<html lang="en"><head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>SENTINEL | Autonomous Surveillance Rover</title>
<style>
:root{color-scheme:dark;--bg:#07111e;--card:#14263a;--border:#28445c;--muted:#9eb5cb;--aqua:#44d2c2;--primary:#286cd5;--red:#ce4055}
*{box-sizing:border-box}
html{scroll-behavior:smooth;overscroll-behavior-x:none}
body{margin:0;padding:16px;overflow-x:hidden;overscroll-behavior-x:none;background:radial-gradient(circle at 50% -5%,#1b3956 0%,#07111e 57%);font:15px Arial,sans-serif;color:#edf5ff}
main{max-width:1480px;margin:0 auto}
button,input{font:inherit}
button{border:0;border-radius:10px;min-height:45px;padding:11px 13px;background:#31506c;color:#fff;font-weight:700;cursor:pointer;touch-action:none;-webkit-tap-highlight-color:transparent;user-select:none;-webkit-user-select:none;-webkit-touch-callout:none;-webkit-user-drag:none}
button:disabled{opacity:.43;cursor:not-allowed}
button.primary{background:#2367ce}button.good{background:#087c62}button.warn{background:#a86e13}button.danger{background:#ba334b}
button.selected{outline:2px solid #7ff6d4;outline-offset:2px}
button:focus-visible,input:focus-visible{outline:3px solid #8ce9ff;outline-offset:3px}
button:focus:not(:focus-visible){outline:none}
dialog::backdrop{background:rgba(0,0,0,.35);backdrop-filter:none;-webkit-backdrop-filter:none}
header{text-align:center;margin:3px 0 17px}
header .overline{color:#79dccf;font-size:12px;letter-spacing:4px;font-weight:700}
h1{margin:7px 0 0;font-size:clamp(25px,3vw,37px);letter-spacing:2px}
h1 span{color:#64e6cd}
h2{font-size:16px;margin:0 0 13px}
.card{background:linear-gradient(145deg,#192d43,#112135);border:1px solid var(--border);border-radius:15px;padding:16px;min-width:0}
.top{display:grid;grid-template-columns:1.1fr .72fr 1.15fr;gap:13px}
.row{display:flex;align-items:center;justify-content:space-between;gap:10px;flex-wrap:wrap}
.statline{margin:7px 0;line-height:1.5}
.muted{color:var(--muted)}
#connection{font-size:12px;font-weight:700;color:#ff7f86}
.modes{display:grid;grid-template-columns:1fr 1fr;gap:9px}
.readings{display:flex;flex-wrap:wrap;gap:14px}
.readings span{white-space:nowrap}
.cockpit{display:grid;grid-template-columns:minmax(200px,240px) minmax(0,1fr) minmax(205px,255px);align-items:stretch;gap:13px;margin-top:13px}
.control-panel{display:flex;flex-direction:column;gap:13px}
.control-title{margin:0;text-align:center;font-size:19px}
.panel-bottom{margin-top:auto;display:grid;gap:9px}
.panel-bottom button{width:100%}
.movement-buttons{display:flex;flex-direction:column;gap:12px;flex:1;justify-content:center;min-height:260px}
.drive-btn{touch-action:none!important;-webkit-touch-callout:none!important;user-select:none!important;-webkit-user-select:none!important;overscroll-behavior:none;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:7px;min-height:115px;width:100%;font-size:17px;cursor:pointer}
.drive-btn .drive-arrow{font-size:30px;line-height:1;pointer-events:none}
.drive-btn *{pointer-events:none}
.drive-btn.held{background:#07977d;box-shadow:inset 0 0 0 2px #9affdf,0 0 16px #0e987655}
#holdState{text-align:center;font-size:12px;color:#bed2e1;min-height:17px;font-weight:700}
.steering-buttons{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-top:25px}
.steering-buttons button{min-height:120px;display:flex;gap:8px;flex-direction:column;align-items:center;justify-content:center}
.steer-arrow{font-size:28px;line-height:1;pointer-events:none}
#steerState{font-size:13px;text-align:center;color:#bed2e1;margin:3px 0 0}
.camera-panel{display:flex;flex-direction:column;gap:11px}
.camera-panel h2{text-align:center;letter-spacing:2px;font-size:19px;margin:0}
.video-window{position:relative;background:#050b12;border:1px solid #35536e;border-radius:12px;aspect-ratio:16/9;min-height:270px;overflow:hidden}
#stream{width:100%;height:100%;object-fit:contain;display:none;background:#050b12}
#cameraHint{position:absolute;inset:0;display:flex;align-items:center;justify-content:center;color:#99b2c5}
#cameraFrame{border:0;display:none;width:100%;height:100%}
.camera-actions{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
.camera-actions button{min-width:0;font-size:13px}
.record-actions{display:grid;grid-template-columns:1fr 1fr;gap:9px}
.record-actions button{font-size:13px}
.record-info{color:#aec5d9;text-align:center;font-size:12px;min-height:16px}
#recordIndicator{color:#ff657b;font-weight:bold}
#notice{color:#afcbdf;min-height:16px;margin:0;font-size:12px;overflow-wrap:anywhere}
.gallery-panel{margin-top:13px}
#gallery{display:grid;grid-template-columns:repeat(auto-fit,minmax(142px,1fr));gap:10px;margin-top:10px}
.photo{background:#101f30;border:1px solid #365068;border-radius:10px;padding:8px;overflow:hidden}
.photo img{width:100%;height:100px;object-fit:cover;border-radius:6px}
.photo p{font-size:11px;color:#a9c4d8;overflow-wrap:anywhere}
.photo button,.photo a{display:inline-block;font-size:12px;min-height:0;margin:3px 4px 0 0;padding:7px 9px;border-radius:7px;background:#315e96;color:#fff;text-decoration:none}
@media(max-width:1050px){.cockpit{grid-template-columns:minmax(160px,205px) minmax(0,1fr) minmax(160px,205px);gap:9px}.card{padding:12px}.video-window{min-height:210px}.steering-buttons button{min-height:96px}.camera-actions{grid-template-columns:1fr 1fr}.camera-actions button:first-child{grid-column:span 2}}
@media(max-width:760px) and (orientation:portrait){.top{grid-template-columns:1fr}.cockpit{grid-template-columns:1fr 1fr;grid-template-areas:'cam cam' 'lever steer'}.camera-panel{grid-area:cam}.movement-panel{grid-area:lever}.steering-panel{grid-area:steer}.movement-buttons{min-height:225px}.drive-btn{min-height:95px}.video-window{min-height:205px}.steering-buttons{margin-top:14px}.steering-buttons button{min-height:80px}.control-title{font-size:16px}}
/* Phone rotated to landscape: controls take first viewport; status/gallery below. */
@media (orientation:landscape) and (max-height:600px) and (max-width:1100px){
  html{scroll-behavior:auto}
  body{padding:5px 6px;overscroll-behavior:contain}
  main{display:flex;flex-direction:column;max-width:none}
  header{order:0;display:flex;align-items:center;justify-content:center;gap:8px;margin:0 0 5px;min-height:22px}
  header .overline{display:none}
  header h1{margin:0;font-size:clamp(13px,2.3vw,18px);letter-spacing:1px;white-space:nowrap}
  .cockpit{order:1;display:grid;grid-template-areas:'lever cam steer';grid-template-columns:clamp(112px,19vw,170px) minmax(0,1fr) clamp(125px,21vw,175px);gap:6px;margin:0;align-items:stretch;height:calc(100dvh - 38px);min-height:270px}
  .movement-panel{grid-area:lever}
  .camera-panel{grid-area:cam}
  .steering-panel{grid-area:steer}
  .top{order:2;grid-template-columns:1fr 1fr 1.1fr;gap:7px;margin-top:10px}
  .top .sonar{grid-column:auto}
  .gallery-panel{order:3;margin-top:9px}
  .card{padding:7px;border-radius:10px}
  .control-panel{gap:5px;min-height:0}
  .control-title{font-size:clamp(10px,1.75vw,14px);line-height:1.15;margin:0}
  .movement-buttons{flex:1;min-height:0;gap:6px;justify-content:stretch}
  .drive-btn{flex:1;min-height:58px;padding:4px 2px;font-size:clamp(10px,1.7vw,13px);border-radius:7px;gap:3px}
  .drive-btn .drive-arrow{font-size:24px}
  #holdState{font-size:9px;min-height:12px}
  .panel-bottom{gap:5px}
  .panel-bottom button{min-height:34px;padding:5px 2px;font-size:11px;border-radius:7px}
  .camera-panel{gap:4px;min-height:0;overflow:hidden}
  .camera-panel h2{font-size:13px;line-height:16px}
  .video-window{flex:1;aspect-ratio:auto;min-height:0;border-radius:8px}
  .camera-actions,.record-actions{gap:4px;grid-template-columns:repeat(3,minmax(0,1fr))}
  .camera-actions button:first-child{grid-column:auto}
  .camera-actions button,.record-actions button{min-height:29px;padding:4px 1px;font-size:clamp(9px,1.35vw,11px);border-radius:6px}
  .record-actions{grid-template-columns:1fr 1fr}
  .record-info{min-height:11px;font-size:9px;line-height:1.1}
  #notice{font-size:9px;line-height:1.1;min-height:10px;max-height:22px;overflow:hidden}
  .steering-buttons{gap:5px;margin-top:9px;grid-template-columns:1fr 1fr;flex:1;align-items:center}
  .steering-buttons button{gap:3px;min-height:82px;padding:3px 1px;font-size:10px;border-radius:7px}
  .steer-arrow{font-size:24px}
  #steerState{font-size:10px;line-height:1.2;margin:3px 0 0}
}
/* Wider landscape phones where the browser viewport is unusually short. */
@media (orientation:landscape) and (max-height:350px) and (max-width:1100px){
  .cockpit{height:calc(100dvh - 31px);min-height:240px}
  header{min-height:16px;margin-bottom:2px}
  header h1{font-size:12px}
  .camera-actions button,.record-actions button{min-height:25px}
  .panel-bottom button{min-height:28px}
  .control-title{font-size:10px}
  .drive-btn{min-height:47px}
  .steering-buttons button{min-height:58px}
  .record-info{display:none}
}

/* Make four camera actions fit the narrow mobile landscape layout. */
.camera-actions{grid-template-columns:repeat(4,minmax(0,1fr))!important}
.camera-actions button:first-child{grid-column:auto!important}
.camera-actions button{min-width:0;overflow:hidden;text-overflow:ellipsis}
</style></head>
<body><main>
<header><div class="overline">ROBOTIC SURVEILLANCE</div><h1><span>SENTINEL</span> ROVER</h1></header>
<div class="top">
  <section class="card">
    <!-- Operational status only. Network diagnostics stay in Serial Monitor. -->
    <div class="row"><h2>Robot Status</h2><span id="connection">CHECKING</span></div>
    <p class="statline">Mode: <b id="mode">MANUAL</b></p>
    <p class="statline">Command: <b id="movement">STOP</b></p>
  </section>
  <section class="card"><h2>Operating Mode</h2>
    <div class="modes"><button class="good" id="manual" onclick="setMode('MANUAL')">MANUAL</button><button id="auto" onclick="setMode('AUTO')">AUTO</button></div>
    <button id="armAuto" class="warn" style="width:100%;margin-top:9px" onclick="toggleAutoArm()">ARM</button>
  </section>
  <section class="card sonar"><h2>Ultrasonic + Servo</h2>
    <div class="readings"><span>Front: <b id="frontCm">--</b> cm</span><span>Left: <b id="leftCm">--</b> cm</span><span>Right: <b id="rightCm">--</b> cm</span></div>
    <p class="statline">Auto status: <b id="autoState">IDLE</b></p>
    <p class="statline muted" style="font-size:12px">Obstacle: 30 cm (front / left / right). Rear: not monitored.</p>
  </section>
</div>
<div class="cockpit">
  <section class="card control-panel movement-panel">
    <h2 class="control-title">Movement</h2>
    <div class="movement-buttons">
      <button type="button" class="primary drive-btn" id="forwardBtn" data-direction="FORWARD"><span class="drive-arrow">▲</span> FORWARD</button>
      <button type="button" class="primary drive-btn" id="backwardBtn" data-direction="BACKWARD"><span class="drive-arrow">▼</span> BACKWARD</button>
    </div>
    <div id="holdState">READY</div>
    <div class="panel-bottom"><button class="warn" onclick="sendStop()">■ STOP</button></div>
  </section>
  <section class="card camera-panel">
    <h2>CAM</h2>
    <div class="video-window"><div id="cameraHint">CAM</div>
      <img id="stream" alt="Live surveillance feed">
      <iframe id="cameraFrame" title="Camera Page" referrerpolicy="no-referrer"></iframe>
    </div>
    <div class="camera-actions">
      <button class="primary" onclick="startStream()">▶ LIVE</button>
      <button onclick="showCameraPage()">CAM PAGE</button>
      <button onclick="stopStream()">■ PAUSE</button>
      <button type="button" id="cameraLightBtn" class="warn" onclick="toggleCameraLight()">LIGHT ON</button>
    </div>
    <div class="record-actions">
      <button id="captureBtn" class="good" onclick="capturePhoto()">📷 CAPTURE PHOTO</button>
      <button id="recordBtn" class="danger" onclick="toggleRecording()">● START RECORDING</button>
    </div>
    <div class="record-info" id="recordIndicator">Video saved to browser downloads (.webm), no audio</div>
    <p id="notice" role="status"></p>
  </section>
  <section class="card control-panel steering-panel">
    <h2 class="control-title">Steering</h2>
    <div class="steering-buttons">
      <button class="primary steer-btn drive-btn" id="leftBtn" data-direction="LEFT"><span class="steer-arrow">◀</span> LEFT</button>
      <button class="primary steer-btn drive-btn" id="rightBtn" data-direction="RIGHT"><span class="steer-arrow">▶</span> RIGHT</button>
    </div>
    <p id="steerState">READY</p>
    <div class="panel-bottom">
      <button class="danger" onclick="eStop()">EMERGENCY STOP</button>
      <button onclick="resetEStop()">RESET EMERGENCY</button>
    </div>
  </section>
</div>
<section class="card gallery-panel">
  <div class="row"><h2>Captured Images</h2><button onclick="loadGallery()">↻ Refresh</button></div>
  <p class="muted" id="storage">Loading storage...</p>
  <div id="gallery">Loading gallery...</div>
</section>
</main>
<!-- In-page safety confirmation: unlike window.confirm(), this does not blur the browser. -->
<dialog id="armConfirmDialog" aria-labelledby="armConfirmTitle"
  style="width:min(92vw,480px);background:#14263a;color:#edf5ff;border:1px solid #37617e;border-radius:16px;padding:22px;box-shadow:0 18px 65px #0009">
  <h2 id="armConfirmTitle">Are you sure you want to ARM?</h2>
  <form method="dialog" style="display:flex;gap:12px;justify-content:flex-end;margin-top:16px">
    <button value="cancel" type="submit">CANCEL</button>
    <button value="arm" type="submit" class="warn">CONFIRM</button>
  </form>
</dialog>
<dialog id="deleteConfirmDialog" aria-labelledby="deleteConfirmTitle"
  style="width:min(92vw,430px);background:#14263a;color:#edf5ff;border:1px solid #37617e;border-radius:16px;padding:22px">
  <h2 id="deleteConfirmTitle">Delete saved photo?</h2>
  <form method="dialog" style="display:flex;gap:12px;justify-content:flex-end;margin-top:16px">
    <button value="cancel" type="submit">CANCEL</button>
    <button value="delete" type="submit" class="danger">DELETE</button>
  </form>
</dialog>
<script src="/app.js?v=31" defer></script>
</body></html>
)HTML";

const char APP_JS[] PROGMEM = R"APPJS(
// Web dashboard --------------------------------------------------------------
// Server-rendered HTML and browser-side JavaScript are stored in program flash.
// The browser manages touch controls and camera display; the ESP32 firmware
// remains authoritative for mode changes, the arm interlock, and motor output.
(function(){
  const el=document.getElementById('connection');
  if(el){el.textContent='CHECKING';el.style.color='#ffc66d';}
})();
const CAMERA='http://192.168.4.200';
const $=id=>document.getElementById(id);
let robotMode='MANUAL',locked=false,motorReady=false,autoMotorArmed=false,streamRequested=false,statusFailed=false;
let cameraRetryDone=false,cameraCORSFallback=false;
let cameraNeedsRecovery=false,cameraProbeFailures=0,cameraProbeBusy=false;
let recording=null,recordCanvas=null,recordTimer=null,recordMaxTimer=null,recordStream=null,recordChunks=[];
const MAX_RECORD_MS=300000;
// Pointer IDs allow two fingers: FORWARD + LEFT, or BACKWARD + RIGHT.
const heldPointers=new Map();
let holdRequestActive=false,lastSeq=0;
function nextSeq(){lastSeq=Math.max(lastSeq+1,Date.now()*1000);return lastSeq;}
function notice(msg){const n=$('notice');if(n)n.textContent=msg;}
async function api(url,opts={}){
  const r=await fetch(url,{cache:'no-store',...opts});
  if(!r.ok)throw Error(await r.text());return r;
}
function canDrive(){return !locked && robotMode==='MANUAL' && motorReady && !statusFailed && !document.hidden;}
function getVector(){
  const dirs=new Set(heldPointers.values());
  const travel=Number(dirs.has('FORWARD'))-Number(dirs.has('BACKWARD'));
  const turn=Number(dirs.has('RIGHT'))-Number(dirs.has('LEFT'));
  return {travel,turn};
}
function updateButtons(){
  const held=new Set(heldPointers.values());
  document.querySelectorAll('.drive-btn').forEach(btn=>btn.classList.toggle('held',held.has(btn.dataset.direction)));
  const v=getVector();
  $('holdState').textContent=v.travel>0?'FORWARD':v.travel<0?'BACKWARD':'READY';
  $('steerState').textContent=v.turn<0?'LEFT':v.turn>0?'RIGHT':'READY';
}
function stopRequest(){
  const seq=nextSeq();
  // Best-effort immediate stop. Older in-flight HOLDs are rejected by MCU sequence guard.
  fetch('/hold?travel=0&turn=0&seq='+seq,{cache:'no-store',keepalive:true}).catch(()=>{});
}
function clearHeld(send=true){
  heldPointers.clear();updateButtons();
  if(send)stopRequest();
}
function updateHeld(){
  updateButtons();
  const v=getVector();
  if(v.travel===0 && v.turn===0){stopRequest();return;}
  sendHeld();
}
async function sendHeld(){
  if(holdRequestActive||!heldPointers.size)return;
  if(!canDrive()){clearHeld(true);return;}
  const v=getVector();
  if(v.travel===0&&v.turn===0){stopRequest();return;}
  const seq=nextSeq();
  holdRequestActive=true;
  try{
    await api('/hold?travel='+v.travel+'&turn='+v.turn+'&seq='+seq);
  }catch(e){
    clearHeld(true);statusFailed=true;notice('Drive stopped: '+e.message);
  }finally{holdRequestActive=false;}
}
function releasePointer(event){
  if(!heldPointers.has(event.pointerId))return;
  heldPointers.delete(event.pointerId);
  if(event.currentTarget && event.currentTarget.hasPointerCapture?.(event.pointerId)){
    try{event.currentTarget.releasePointerCapture(event.pointerId);}catch(e){}
  }
  // Send STOP immediately on the final release. With another finger held,
  // transmit its remaining motion vector instead.
  updateHeld();
  if(event.cancelable)event.preventDefault();
}
function bindHoldButton(btn){
  btn.addEventListener('pointerdown',e=>{
    if(!canDrive()){notice('Use MANUAL mode and check robot connection.');return;}
    if(e.pointerType==='mouse'&&e.button!==0)return;
    e.preventDefault();
    try{btn.setPointerCapture(e.pointerId);}catch(err){}
    heldPointers.set(e.pointerId,btn.dataset.direction);
    updateHeld();
  });
  btn.addEventListener('pointerup',releasePointer);
  btn.addEventListener('pointercancel',releasePointer);
  btn.addEventListener('lostpointercapture',releasePointer);
  btn.addEventListener('pointermove',e=>{
    if(!heldPointers.has(e.pointerId))return;
    const r=btn.getBoundingClientRect();
    if(e.clientX<r.left-5||e.clientX>r.right+5||e.clientY<r.top-5||e.clientY>r.bottom+5)releasePointer(e);
  });
  btn.addEventListener('contextmenu',e=>e.preventDefault());
  btn.addEventListener('dragstart',e=>e.preventDefault());
  btn.addEventListener('selectstart',e=>e.preventDefault());
}
document.querySelectorAll('.drive-btn').forEach(bindHoldButton);
document.querySelectorAll('button').forEach(btn=>{
  btn.addEventListener('contextmenu',e=>e.preventDefault());
  btn.addEventListener('dragstart',e=>e.preventDefault());
  btn.addEventListener('selectstart',e=>e.preventDefault());
});
document.addEventListener('pointerup',releasePointer);
document.addEventListener('pointercancel',releasePointer);
// 160ms heartbeat while fingers pressed; ESP32 watchdog kills output after 500ms if it stops.
setInterval(()=>{if(heldPointers.size)sendHeld();},160);
setInterval(()=>{if(robotMode==='AUTO'&&!document.hidden){fetch('/heartbeat',{cache:'no-store'}).catch(()=>{});}},450);
async function refreshStatus(){
  try{
    const d=await(await api('/status')).json();
    statusFailed=false;robotMode=d.mode;locked=!!d.emergency;motorReady=!!d.motorReady;autoMotorArmed=!!d.autoMotorArmed;
    $('connection').textContent=locked?'EMERGENCY LOCKED':motorReady?'ONLINE':'MOTOR UNAVAILABLE';
    $('connection').style.color=locked||!motorReady?'#ff7f86':'#5fe7aa';
    $('mode').textContent=d.mode;$('movement').textContent=d.movement;
    $('manual').classList.toggle('selected',robotMode==='MANUAL');
    $('auto').classList.toggle('selected',robotMode==='AUTO');
    $('frontCm').textContent=d.frontCm>=0?d.frontCm:'--';
    $('leftCm').textContent=d.leftCm>=0?d.leftCm:'--';
    $('rightCm').textContent=d.rightCm>=0?d.rightCm:'--';
    $('autoState').textContent=d.autoState||'IDLE';
    const arm=$('armAuto');
    arm.disabled=(robotMode!=='AUTO'||locked||!motorReady||statusFailed);
    arm.textContent=autoMotorArmed?'DISARM':'ARM';
    arm.classList.toggle('selected',autoMotorArmed);
    const allowed=canDrive();
    document.querySelectorAll('.drive-btn').forEach(b=>b.disabled=!allowed);
    if(!allowed && heldPointers.size)clearHeld(true);
  }catch(e){
    statusFailed=true;
    $('connection').textContent='OFFLINE';$('connection').style.color='#ff7f86';
    document.querySelectorAll('.drive-btn').forEach(b=>b.disabled=true);
    $('armAuto').disabled=true;
    if(heldPointers.size)clearHeld(true);
  }
}
async function setMode(m){
  clearHeld(true);
  try{await api('/drive?dir=STOP');await api('/mode?value='+m);await refreshStatus();}
  catch(e){notice('Mode: '+e.message);}
}
// In-page confirmations prevent browser-native popups from firing window.blur.
async function confirmDeleteInPage(){
  const dialog=$('deleteConfirmDialog');
  if(!dialog || typeof dialog.showModal!=='function'){
    notice('Delete confirmation unavailable; photo not deleted.');
    return false;
  }
  dialog.returnValue='cancel';
  return new Promise(resolve=>{
    dialog.addEventListener('close',()=>resolve(dialog.returnValue==='delete'),{once:true});
    dialog.showModal();
  });
}
async function confirmAutoArmInPage(){
  const dialog=$('armConfirmDialog');
  if(!dialog || typeof dialog.showModal!=='function'){
    notice('Safety confirmation unavailable - AUTO remains unarmed.');
    return false;
  }
  dialog.returnValue='cancel';
  return new Promise(resolve=>{
    dialog.addEventListener('close',()=>resolve(dialog.returnValue==='arm'),{once:true});
    dialog.showModal();
  });
}
let autoArmRequestPending=false;
async function toggleAutoArm(){
  if(autoArmRequestPending)return;
  if(robotMode!=='AUTO'){notice('Select AUTO first.');return;}
  autoArmRequestPending=true;
  try{
    const enabling=!autoMotorArmed;
    if(enabling){
      if(!await confirmAutoArmInPage())return;
      if(document.hidden || robotMode!=='AUTO'){
        notice('AUTO session inactive; select AUTO again.');
        return;
      }
    }
    await api('/auto-arm?enable='+(enabling?'1':'0'));
    await refreshStatus();
    notice(enabling?'AUTO motors armed.':'AUTO motors disarmed.');
  }catch(e){notice('AUTO arming: '+e.message);}
  finally{autoArmRequestPending=false;}
}
async function sendStop(){
  clearHeld(true);
  try{await api('/drive?dir=STOP');await refreshStatus();notice('Robot stopped.');}
  catch(e){notice('STOP request failed; use physical motor cutoff if needed.');}
}
async function eStop(){
  clearHeld(true);
  try{await api('/emergency');await refreshStatus();notice('Emergency stop active.');}
  catch(e){notice('Emergency request failed; use physical motor cutoff.');}
}
async function resetEStop(){
  clearHeld(true);
  try{await api('/reset');await refreshStatus();notice('Emergency lock reset.');}
  catch(e){notice(e.message);}
}
function onPageInactive(){
  clearHeld(true);
  if(robotMode==='AUTO')fetch('/mode?value=MANUAL',{cache:'no-store',keepalive:true}).catch(()=>{});
}
function onWindowBlur(){
  // Blur means stop and disarm, but do not reset AUTO selection to MANUAL/IDLE.
  clearHeld(true);
  if(robotMode==='AUTO'){
    autoMotorArmed=false;
    fetch('/auto-arm?enable=0',{cache:'no-store',keepalive:true}).catch(()=>{});
  }
}
document.addEventListener('visibilitychange',()=>{if(document.hidden)onPageInactive();else refreshStatus();});
window.addEventListener('pagehide',onPageInactive);
window.addEventListener('blur',onWindowBlur);
// The camera owns GPIO4; the ESP32 controller only requests the LED state
// over Wi-Fi. No motor control endpoint or PWM value is changed here.
let cameraLightOn = false;
function showCameraLightState(isOn) {
  cameraLightOn = !!isOn;
  const button=$('cameraLightBtn');
  if(!button)return;
  button.textContent=cameraLightOn?'LIGHT OFF':'LIGHT ON';
  button.classList.toggle('selected',cameraLightOn);
}
async function toggleCameraLight() {
  const button=$('cameraLightBtn');
  if(button)button.disabled=true;
  try {
    const response=await fetch(CAMERA+'/light/'+(cameraLightOn?'off':'on'),{cache:'no-store'});
    if(!response.ok)throw new Error('HTTP '+response.status);
    const state=await response.json();
    showCameraLightState(state.on);
    notice(state.on?'Camera LED ON (auto-off after 60 sec).':'Camera LED OFF.');
  } catch (error) {
    notice('Camera light unavailable: '+error.message+'. Upload the camera flash firmware.');
  } finally { if(button)button.disabled=false; }
}
async function refreshCameraLight() {
  try {
    const response=await fetch(CAMERA+'/light/status',{cache:'no-store'});
    if(response.ok)showCameraLightState((await response.json()).on);
  }catch(error){}
}
setInterval(refreshCameraLight,5000);
refreshCameraLight();
// Existing camera live/recording controls are retained.
function connectStreamImage(){
  // Refresh the MJPEG URL to release stale sockets after camera Wi-Fi recovery.
  cameraRetryDone=false;
  cameraCORSFallback=false;
  const img=$('stream');
  img.removeAttribute('src');
  img.crossOrigin='anonymous';
  img.style.display='block';
  $('cameraHint').style.display='none';
  img.src=CAMERA+':81/stream?t='+Date.now();
}
function startStream(){
  stopStream();
  streamRequested=true;
  connectStreamImage();
  notice('Connecting CAM... Close other camera stream tabs.');
}
function retryStreamNoCORS(){
  // Some ESP32-CAM builds omit CORS even though direct MJPEG works.
  // Cross-origin images render without CORS, but canvas recording may then be blocked.
  const img=$('stream');
  if(!streamRequested)return;
  cameraRetryDone=true;cameraCORSFallback=true;
  img.removeAttribute('src');img.removeAttribute('crossorigin');
  img.style.display='block';
  img.src=CAMERA+':81/stream?fallback='+Date.now();
  notice('CAM retrying in display-only mode. Video recording may require CORS.');
}
function showCameraPage(){
  stopStream();
  $('cameraHint').style.display='none';
  $('cameraFrame').style.display='block';
  $('cameraFrame').src=CAMERA+'/';
  notice('CAM PAGE opened. Recording is available in LIVE view only.');
}
function stopStream(){
  if(recording)stopRecording();
  streamRequested=false;
  cameraNeedsRecovery=false;
  cameraProbeFailures=0;
  $('stream').removeAttribute('src');$('stream').style.display='none';
  $('cameraFrame').removeAttribute('src');$('cameraFrame').style.display='none';
  $('cameraHint').style.display='flex';
}
$('stream').onload=()=>{if(streamRequested)notice(cameraCORSFallback?'CAM live (recording may be limited).':'CAM live.');};
$('stream').onerror=()=>{
  if(!streamRequested)return;
  if(recording)stopRecording();
  if(!cameraRetryDone){retryStreamNoCORS();return;}
  // A failed stream does not require repeated manual taps on LIVE.
  cameraNeedsRecovery=true;
  $('cameraHint').style.display='flex';
  $('cameraHint').textContent='CAM RECONNECTING...';
  notice('CAM unavailable. Retrying automatically; check camera Wi-Fi/power if it persists.');
};
// A small CORS-enabled camera endpoint indicates whether the camera is reachable.
// Two failed probes prevent a single delayed response from disrupting video.
async function checkCameraHealth(){
  if(!streamRequested || document.hidden || cameraProbeBusy)return;
  cameraProbeBusy=true;
  const controller=new AbortController();
  const timeout=setTimeout(()=>controller.abort(),3000);
  try{
    const response=await fetch(CAMERA+'/light/status?ping='+Date.now(),
      {cache:'no-store',signal:controller.signal});
    if(!response.ok)throw Error('Camera HTTP '+response.status);
    cameraProbeFailures=0;
    if(cameraNeedsRecovery){
      cameraNeedsRecovery=false;
      connectStreamImage();
      notice('CAM reconnected; restoring live stream...');
    }
  }catch(error){
    cameraProbeFailures++;
    if(cameraProbeFailures>=2 && !cameraNeedsRecovery){
      cameraNeedsRecovery=true;
      if(recording)stopRecording(); // Do not silently generate a broken video.
      $('stream').removeAttribute('src');
      $('stream').style.display='none';
      $('cameraHint').style.display='flex';
      $('cameraHint').textContent='CAM RECONNECTING...';
      notice('Camera temporarily offline. Automatic recovery is active.');
    }
  }finally{
    clearTimeout(timeout);
    cameraProbeBusy=false;
  }
}
setInterval(checkCameraHealth,5000);
/**
 * Take one JPEG in either MANUAL or AUTO mode.
 * The controller stops motors before any camera fetch/flash write. AUTO only
 * resumes after successful completion, a live heartbeat, and a new sonar scan.
 * Errors leave AUTO selected but motors disarmed; the user must ARM again.
 */
async function capturePhoto(){
  if(heldPointers.size){notice('Release movement buttons before capturing a photo.');return;}
  const b=$('captureBtn');
  if(b.disabled)return;
  b.disabled=true;
  let sessionStarted=false,photoSaved=false;
  notice('Pausing motors for photo...');
  try{
    await api('/photo-session?op=begin',{method:'POST'});
    sessionStarted=true;
    const response=await fetch(CAMERA+'/capture?t='+Date.now(),{cache:'no-store'});
    if(!response.ok)throw Error('Camera HTTP '+response.status);
    const blob=await response.blob();
    if(!blob.size)throw Error('Camera returned an empty photo');
    const stamp=new Date().toISOString().replace(/[:.]/g,'-');
    const form=new FormData();
    form.append('photo',blob,'sentinel_'+stamp+'.jpg');
    await api('/upload-photo',{method:'POST',body:form});
    photoSaved=true;
  }catch(error){
    notice('Photo error: '+error.message+'; AUTO stays disarmed if interrupted.');
  }finally{
    if(sessionStarted){
      try{
        // Renew a live dashboard heartbeat after any potentially slow upload.
        if(robotMode==='AUTO' && !document.hidden){
          await api('/heartbeat');
        }
        const r=await api('/photo-session?op=finish&success='+(photoSaved?'1':'0'),{method:'POST'});
        const result=await r.json();
        await refreshStatus();
        if(photoSaved){
          notice(result.resumedAfterScan
            ? 'Photo saved. AUTO resuming after fresh obstacle scan.'
            : 'Photo saved. AUTO remains disarmed or MANUAL stopped.');
        }
      }catch(error){
        notice('Capture session ended without automatic resume: '+error.message+'. Check ARM status.');
      }
    }
    b.disabled=false;
  }
  if(photoSaved)await loadGallery();
}
function chooseFormat(){
  if(typeof MediaRecorder==='undefined')return '';
  for(const t of ['video/webm;codecs=vp8','video/webm','video/mp4'])if(MediaRecorder.isTypeSupported(t))return t;
  return '';
}
function toggleRecording(){
  if(recording)stopRecording();else startRecording();
}
/** Live video recording works in both MANUAL and AUTO modes.
 * Encoded media is downloaded by the phone browser; it is not stored in ESP32 flash.
 * An origin-clean CORS MJPEG stream is required for canvas capture.
 */
function startRecording(){
  if(recording)return;
  const img=$('stream');
  if(!streamRequested||img.style.display==='none'||!img.naturalWidth){notice('Start LIVE camera before recording.');return;}
  if(typeof MediaRecorder==='undefined'||typeof HTMLCanvasElement==='undefined'||!HTMLCanvasElement.prototype.captureStream){
    notice('This browser does not support video recording. Try Chrome.');return;
  }
  const fmt=chooseFormat();if(!fmt){notice('No supported video recording format in this browser.');return;}
  try{
    const canvas=document.createElement('canvas');
    // Limit output dimensions to reduce memory use on phones.
    const scale=Math.min(1,640/img.naturalWidth);
    canvas.width=Math.max(1,Math.round(img.naturalWidth*scale));
    canvas.height=Math.max(1,Math.round(img.naturalHeight*scale));
    const ctx=canvas.getContext('2d',{alpha:false});
    ctx.drawImage(img,0,0,canvas.width,canvas.height);
    // Verify origin-clean before starting: otherwise browser blocks cross-origin recording.
    canvas.toDataURL('image/png');
    const cap=canvas.captureStream(10);
    const rec=new MediaRecorder(cap,{mimeType:fmt,videoBitsPerSecond:900000});
    recordCanvas=canvas;recordStream=cap;recordChunks=[];
    rec.ondataavailable=e=>{if(e.data&&e.data.size)recordChunks.push(e.data);};
    rec.onerror=e=>{notice('Video recording error.');stopRecording();};
    rec.onstop=()=>{
      if(recordTimer)clearInterval(recordTimer);
      if(recordMaxTimer)clearTimeout(recordMaxTimer);
      recordTimer=null;recordMaxTimer=null;
      if(recordStream)recordStream.getTracks().forEach(t=>t.stop());
      recordStream=null;recordCanvas=null;
      const chunks=recordChunks;recordChunks=[];
      const type=rec.mimeType||fmt;
      const blob=new Blob(chunks,{type});
      $('recordIndicator').textContent='Video saved to browser downloads (.webm), no audio';
      if(!blob.size){notice('Video empty; check LIVE camera frames.');return;}
      const url=URL.createObjectURL(blob);
      const a=document.createElement('a');a.href=url;
      const ext=type.includes('mp4')?'mp4':'webm';
      a.download='SENTINEL_'+new Date().toISOString().replace(/[:.]/g,'-')+'.'+ext;
      document.body.appendChild(a);a.click();a.remove();
      setTimeout(()=>URL.revokeObjectURL(url),60000);
      notice('Recording downloaded ('+Math.round(blob.size/1024)+' KB).');
    };
    recording=rec;
    const start=Date.now();
    recordTimer=setInterval(()=>{
      if(!recording)return;
      if(!streamRequested||!img.naturalWidth){stopRecording();return;}
      try{ctx.drawImage(img,0,0,canvas.width,canvas.height);}
      catch(e){notice('Cannot capture camera frame: '+e.message);stopRecording();return;}
      $('recordIndicator').textContent='● REC '+Math.floor((Date.now()-start)/1000)+'s';
    },100);
    rec.start(1000);
    $('recordBtn').textContent='■ STOP RECORDING';$('recordBtn').classList.add('selected');
    $('recordIndicator').textContent='● REC 0s';
    recordMaxTimer=setTimeout(()=>{notice('Recording limit reached (5 min). Saving video.');stopRecording();},MAX_RECORD_MS);
  }catch(e){
    recording=null;
    if(recordTimer)clearInterval(recordTimer);recordTimer=null;
    if(recordStream)recordStream.getTracks().forEach(t=>t.stop());recordStream=null;
    $('recordBtn').textContent='● START RECORDING';
    notice('Recording unavailable: '+e.message+' (camera must allow CORS).');
  }
}
function stopRecording(){
  if(!recording)return;
  const r=recording;recording=null;
  if(recordTimer){clearInterval(recordTimer);recordTimer=null;}
  if(recordMaxTimer){clearTimeout(recordMaxTimer);recordMaxTimer=null;}
  $('recordBtn').textContent='● START RECORDING';$('recordBtn').classList.remove('selected');
  $('recordIndicator').textContent='Saving video...';
  try{if(r.state!=='inactive')r.stop();}catch(e){notice('Video stop error: '+e.message);}
}
async function loadGallery(){
  const g=$('gallery');g.textContent='Loading...';
  try{
    const data=await(await api('/photos')).json();
    $('storage').textContent=data.ready?'ESP32 flash: '+Math.round(data.used/1024)+' KB / '+Math.round(data.total/1024)+' KB':'Photo storage unavailable';
    g.replaceChildren();
    if(!data.files.length){g.textContent='No photos yet.';return;}
    for(const f of data.files){
      const card=document.createElement('div');card.className='photo';
      const img=document.createElement('img');img.loading='lazy';img.src='/photo?name='+encodeURIComponent(f.name);
      const p=document.createElement('p');p.textContent=f.name+' ('+Math.round(f.bytes/1024)+' KB)';
      const link=document.createElement('a');link.href='/photo?download=1&name='+encodeURIComponent(f.name);link.textContent='Download';
      const del=document.createElement('button');del.textContent='Delete';del.onclick=async()=>{
        if(!await confirmDeleteInPage())return;
        try{await api('/delete-photo?name='+encodeURIComponent(f.name),{method:'POST'});await loadGallery();}
        catch(e){notice(e.message);}
      };
      card.append(img,p,link,del);g.appendChild(card);
    }
  }catch(e){g.textContent='Gallery unavailable: '+e.message;}
}
updateButtons();
setInterval(refreshStatus,1000);
refreshStatus();loadGallery();startStream();
)APPJS";

bool validName(const String &s) {
  if (s.length() < 5 || s.length() > 90 || !s.endsWith(".jpg") || s.indexOf("..") >= 0) return false;
  for (size_t i=0;i<s.length();i++) {
    char c=s.charAt(i);
    if (!((c>='A'&&c<='Z')||(c>='a'&&c<='z')||(c>='0'&&c<='9')||c=='_'||c=='-'||c=='.')) return false;
  }
  return true;
}

// HTTP API -------------------------------------------------------------------
// Serve only the operational fields needed by the dashboard. Network details
// are intentionally excluded from the visible page and public status response.
void handleStatus() {
  String js = "{\"mode\":\"" + mode + "\",\"movement\":\"" + motion +
              "\",\"emergency\":" + (emergency ? "true" : "false") +
              ",\"motorReady\":" + (motorReady ? "true" : "false") +
              ",\"sensorReady\":" + (sensorReady ? "true" : "false") +
              ",\"autoMotorEnabled\":" + (AUTO_MOTOR_ENABLE ? "true" : "false") +
              ",\"autoMotorArmed\":" + (autoMotorArmed ? "true" : "false") +
              ",\"photoCaptureActive\":" + (photoCaptureActive ? "true" : "false") +
              ",\"autoState\":\"" + autoState + "\"" +
              ",\"frontCm\":" + String(frontCm) +
              ",\"leftCm\":" + String(leftCm) +
              ",\"rightCm\":" + String(rightCm) + "}";
  server.send(200,"application/json",js);
}
void handleMode() {
  stopRobot();cancelPhotoSession();lastHoldTravel=0; // Stop immediately before any mode change.
  autoMotorArmed=false;
  endAuto();
  lastThrottleSign=0;reverseNeedsNeutral=false;
  if (emergency) {server.send(423,"text/plain","Emergency lock active"); return;}
  String m = server.arg("value");
  if (m!="MANUAL" && m!="AUTO") {server.send(400,"text/plain","Invalid mode");return;}
  if (m=="AUTO" && (!motorReady || !sensorReady)) {
    mode="MANUAL";
    server.send(503,"text/plain","Motor or servo PWM unavailable");return;
  }
  mode=m;
  if (mode=="AUTO") startAuto();
  Serial.println("MODE: " + mode + (mode=="AUTO" ? " (requires dashboard ARM)" : ""));
  server.send(200,"text/plain","OK");
}
// Legacy lever endpoint retained for compatibility with older dashboards.
// Current dashboard uses /hold and does not call /control.
/**
 * ARM/DISARM endpoint. Arming requires an active AUTO session, valid sensor
 * setup, an unexpired dashboard heartbeat, and no emergency lock.
 */
void handleAutoArm() {
  const String enable=server.arg("enable");
  if (enable=="0") {
    cancelPhotoSession();
    autoMotorArmed=false; stopRobot();
    if(mode=="AUTO") { centerServo(); setAutoStage(AutoStage::CENTERING,"AUTO DISARMED"); }
    server.send(200,"text/plain","DISARMED");return;
  }
  if(enable!="1") {server.send(400,"text/plain","Invalid arm request");return;}
  if(!AUTO_MOTOR_ENABLE || emergency || photoCaptureActive || mode!="AUTO" || !motorReady || !sensorReady ||
     millis()-lastAutoHeartbeat > AUTO_HEARTBEAT_TIMEOUT_MS) {
    stopRobot();autoMotorArmed=false;
    server.send(423,"text/plain","AUTO unsafe/not ready or dashboard heartbeat missing");return;
  }
  // Recheck the front distance before allowing any motor command.
  autoMotorArmed=true;
  stopRobot();centerServo();
  setAutoStage(AutoStage::CENTERING,"AUTO ARMED - CHECKING FRONT");
  server.send(200,"text/plain","ARMED");
}
void handleControl() {
  if (!server.hasArg("throttle") || !server.hasArg("steer")) {
    server.send(400,"text/plain","Missing throttle or steer"); return;
  }
  const int t=server.arg("throttle").toInt();
  const int s=server.arg("steer").toInt();
  if (t<-100 || t>100 || s<-1 || s>1) {
    stopRobot();server.send(400,"text/plain","Out-of-range lever values");return;
  }
  if (t==0) {
    stopRobot();lastThrottleSign=0;reverseNeedsNeutral=false;
    server.send(200,"text/plain","NEUTRAL"); return;
  }
  if (!motorReady || emergency || mode!="MANUAL") {
    stopRobot();server.send(423,"text/plain","Movement blocked");return;
  }
  const int sign=(t>0)?1:-1;
  if (reverseNeedsNeutral || (lastThrottleSign!=0 && sign!=lastThrottleSign)) {
    stopRobot();reverseNeedsNeutral=true;
    server.send(409,"text/plain","Return lever to NEUTRAL before reversing");return;
  }
  int duty=((abs(t)*MAX_SAFE_PWM)+99)/100;
  if (duty>MAX_SAFE_PWM)duty=MAX_SAFE_PWM;
  int l=duty, r=duty;
  // Reduce inside wheel duty for a gentle differential turn.
  if (s<0) l=(duty*35)/100;
  else if (s>0) r=(duty*35)/100;
  l*=sign;r*=sign;
  if (LEFT_INVERT)l=-l;
  if (RIGHT_INVERT)r=-r;
  driveSide(LEFT_RPWM,LEFT_LPWM,l);
  driveSide(RIGHT_RPWM,RIGHT_LPWM,r);
  lastThrottleSign=sign;
  motion=(sign>0?"FORWARD":"BACKWARD");
  if (s<0)motion+=" + LEFT";
  if (s>0)motion+=" + RIGHT";
  lastDriveCommand=millis();
  server.send(200,"text/plain","OK");
}

// Touch/mouse press-and-hold API. No latched direction is possible from UI.
// travel: -1 backward, 0 neutral, +1 forward; turn: -1 left, +1 right.
// Monotonic client timestamp/sequence prevents late start requests overriding STOP.
/**
 * Handle browser press-and-hold commands. Monotonically increasing sequence
 * IDs discard out-of-order requests so stale motion cannot override STOP.
 */
void handleHold() {
  if (!server.hasArg("seq") || !server.hasArg("travel") || !server.hasArg("turn")) {
    server.send(400,"text/plain","Missing hold controls");return;
  }
  String rawSeq=server.arg("seq");
  char *endPtr=nullptr;
  unsigned long long seq=strtoull(rawSeq.c_str(), &endPtr, 10);
  if (!rawSeq.length() || !endPtr || *endPtr!='\0' || seq==0) {
    server.send(400,"text/plain","Invalid control sequence");return;
  }
  if ((uint64_t)seq<=latestHoldSequence) {
    server.send(200,"text/plain","STALE IGNORED");return;
  }
  latestHoldSequence=(uint64_t)seq;
  String travel=server.arg("travel"), turn=server.arg("turn");
  if ((travel!="-1"&&travel!="0"&&travel!="1") ||
      (turn!="-1"&&turn!="0"&&turn!="1")) {
    stopRobot();lastHoldTravel=0;
    server.send(400,"text/plain","Invalid hold direction");return;
  }
  int t=travel.toInt(), st=turn.toInt();
  if (t==0 && st==0) {
    if(motion!="STOP")holdNeutralUntil=millis()+140;
    stopRobot();lastHoldTravel=0;
    server.send(200,"text/plain","STOP");return;
  }
  if (!motorReady || emergency || mode!="MANUAL") {
    stopRobot();lastHoldTravel=0;
    server.send(423,"text/plain","Movement blocked");return;
  }
  // If direction changes without a full stop, safely introduce a pause.
  if (t!=0 && lastHoldTravel!=0 && t!=lastHoldTravel) {
    stopRobot();lastHoldTravel=0;
    reversalPauseUntil=millis()+180;
  }
  if ((int32_t)(millis()-reversalPauseUntil)<0 || (int32_t)(millis()-holdNeutralUntil)<0) {
    stopRobot();server.send(200,"text/plain","REVERSAL PAUSE");return;
  }
  int l=0,r=0;
  if (t>0) {
    l=MAX_SAFE_PWM;r=MAX_SAFE_PWM;
    if(st<0)l=(MAX_SAFE_PWM*35)/100;
    if(st>0)r=(MAX_SAFE_PWM*35)/100;
  } else if (t<0) {
    l=-MAX_SAFE_PWM;r=-MAX_SAFE_PWM;
    if(st<0)r=-(MAX_SAFE_PWM*35)/100;
    if(st>0)l=-(MAX_SAFE_PWM*35)/100;
  } else if (st<0) {
    l=-MAX_SAFE_PWM;r=MAX_SAFE_PWM; // Left pivot when steering held alone.
  } else if (st>0) {
    l=MAX_SAFE_PWM;r=-MAX_SAFE_PWM; // Right pivot when steering held alone.
  }
  if (LEFT_INVERT)l=-l;
  if (RIGHT_INVERT)r=-r;
  driveSide(LEFT_RPWM,LEFT_LPWM,l);
  driveSide(RIGHT_RPWM,RIGHT_LPWM,r);
  motion=t>0?"FORWARD":t<0?"BACKWARD":st<0?"LEFT":"RIGHT";
  if(t!=0 && st<0)motion+=" + LEFT";
  if(t!=0 && st>0)motion+=" + RIGHT";
  lastHoldTravel=t;
  lastDriveCommand=millis();
  server.send(200,"text/plain","OK");
}

void handleDrive() {
  String d=server.arg("dir");
  if (d=="STOP") {
    stopRobot();cancelPhotoSession();lastHoldTravel=0;
    mode="MANUAL"; autoMotorArmed=false; // STOP must not restart autonomous operation.
    endAuto("STOP BUTTON");
    lastThrottleSign=0;reverseNeedsNeutral=false;
    server.send(200,"text/plain","STOP");return;
  }
  if (!motorReady) {stopRobot();server.send(503,"text/plain","Motor PWM unavailable");return;}
  if (emergency || mode!="MANUAL") {stopRobot();server.send(423,"text/plain","Movement blocked");return;}
  if (d!="FORWARD"&&d!="BACKWARD"&&d!="LEFT"&&d!="RIGHT") {
    stopRobot();server.send(400,"text/plain","Invalid direction");return;
  }
  if (motion != d) Serial.println("DRIVE: " + d);
  applyManualDirection(d);
  motion=d;
  lastDriveCommand=millis();
  server.send(200,"text/plain","OK");
}
/** Apply the software emergency-stop latch; physical cutoff remains primary. */
void handleEmergency() {
  stopRobot();cancelPhotoSession();lastHoldTravel=0;
  emergency=true;autoMotorArmed=false;
  mode="MANUAL";
  endAuto("EMERGENCY STOP");
  lastThrottleSign=0;reverseNeedsNeutral=false;
  server.send(200,"text/plain","STOPPED");
  Serial.println("EMERGENCY STOP (software lock)");
}
void handleReset() {
  stopRobot();cancelPhotoSession();lastHoldTravel=0;
  emergency=false;autoMotorArmed=false;mode="MANUAL";
  endAuto();lastThrottleSign=0;reverseNeedsNeutral=false;
  server.send(200,"text/plain","RESET");
}
void handleHeartbeat() {
  if (mode=="AUTO" && !emergency) lastAutoHeartbeat=millis();
  server.send(200,"text/plain","OK");
}
void handleSensorTest() {
  if (mode!="MANUAL" || motion!="STOP" || emergency || !sensorReady) {
    server.send(423,"text/plain","Stop motors and use MANUAL mode before distance test");return;
  }
  centerServo();
  delay(SERVO_SETTLE_MS); // only diagnostic endpoint; no driving during probe
  frontCm=distanceCm();
  server.send(200,"application/json", "{\"frontCm\":"+String(frontCm)+"}");
}

/**
 * Begin or finish a photo capture session.
 * During the session, no motor commands are issued and AUTO stays selected.
 * Successful completion can restore the pre-existing ARM state, but only
 * after a fresh sensor scan; all failures/interruptions remain DISARMED.
 */
void handlePhotoSession() {
  const String operation = server.arg("op");
  if (operation == "begin") {
    if (emergency || photoCaptureActive || (mode == "MANUAL" && motion != "STOP")) {
      stopRobot();
      server.send(423, "text/plain", "Capture unavailable: stop motors or clear emergency");
      return;
    }
    if (mode == "AUTO" && millis() - lastAutoHeartbeat > AUTO_HEARTBEAT_TIMEOUT_MS) {
      stopRobot();
      autoMotorArmed = false;
      server.send(423, "text/plain", "AUTO control heartbeat expired");
      return;
    }
    const bool previouslyArmed = (mode == "AUTO" && autoMotorArmed);
    stopRobot();
    photoCaptureActive = true;
    photoResumeWasArmed = previouslyArmed;
    photoSavedInSession = false;
    photoSessionStartedAt = millis();
    autoMotorArmed = false;
    if (mode == "AUTO") {
      centerServo();
      setAutoStage(AutoStage::CENTERING, "PHOTO CAPTURE - STOPPED");
    }
    server.send(200, "application/json", "{\"paused\":true}");
    return;
  }
  if (operation == "finish") {
    const bool saved = server.arg("success") == "1" && photoSavedInSession;
    if (!photoCaptureActive) {
      stopRobot();
      server.send(409, "text/plain", "Capture session expired or canceled");
      return;
    }
    const bool resume = saved && photoResumeWasArmed && mode == "AUTO" &&
        !emergency && sensorReady && motorReady &&
        millis() - lastAutoHeartbeat <= AUTO_HEARTBEAT_TIMEOUT_MS &&
        millis() - photoSessionStartedAt <= PHOTO_SESSION_TIMEOUT_MS;
    stopRobot();
    cancelPhotoSession();
    autoMotorArmed = false;
    if (mode == "AUTO") {
      frontCm = leftCm = rightCm = -1;
      centerServo();
      setAutoStage(AutoStage::CENTERING,
          resume ? "PHOTO SAVED - RECHECKING FRONT" : "PHOTO DONE - DISARMED");
      // No immediate movement: serviceAuto() must obtain a new valid front echo.
      if (resume) autoMotorArmed = true;
    }
    server.send(200, "application/json", resume ?
        "{\"resumedAfterScan\":true}" : "{\"resumedAfterScan\":false}");
    return;
  }
  server.send(400, "text/plain", "Unknown photo session operation");
}

void uploadData() {
  HTTPUpload &u = server.upload();
  if (u.status == UPLOAD_FILE_START) {
    // All flash writes require a prior photo-session handshake.
    // In AUTO this preserves the selected mode but keeps motors OFF.
    stopRobot();
    uploadOk=false;uploadError="";uploadPath="";uploadBytes=0;
    if (!photoCaptureActive) {uploadError="Start a photo capture session first";return;}
    if (!fsReady) {uploadError="LittleFS unavailable";return;}
    if (!validName(u.filename)) {uploadError="Invalid JPG filename";return;}
    uploadPath="/captured_images/" + u.filename;
    if (LittleFS.exists(uploadPath)) {uploadError="Filename already exists";return;}
    if (LittleFS.totalBytes()-LittleFS.usedBytes() < MAX_PHOTO_BYTES / 2) {
      uploadError="Insufficient flash space";return;
    }
    uploadFile=LittleFS.open(uploadPath,"w");
    if (!uploadFile) uploadError="Cannot create photo file";
  } else if (u.status == UPLOAD_FILE_WRITE) {
    if (uploadError.length() || !uploadFile) return;
    uploadBytes += u.currentSize;
    if (uploadBytes > MAX_PHOTO_BYTES) {uploadError="Photo exceeds 400KB limit";return;}
    if (uploadFile.write(u.buf,u.currentSize) != u.currentSize) uploadError="Flash write failed";
  } else if (u.status == UPLOAD_FILE_END) {
    if (uploadFile) uploadFile.close();
    if (uploadBytes==0 && uploadError.isEmpty()) uploadError="Empty photo";
    if (!uploadError.isEmpty() && !uploadPath.isEmpty()) LittleFS.remove(uploadPath);
    else if (uploadError.isEmpty()) {
      uploadOk=true;
      photoSavedInSession=true;
    }
  } else if (u.status == UPLOAD_FILE_ABORTED) {
    if (uploadFile) uploadFile.close();
    if (!uploadPath.isEmpty()) LittleFS.remove(uploadPath);
    uploadError="Upload interrupted";
  }
}
void uploadResult() {
  if (uploadOk) server.send(200,"application/json","{\"saved\":true}");
  else server.send(507,"text/plain",uploadError.isEmpty()?"Photo upload failed":uploadError);
}
void listPhotos() {
  if (!fsReady) {server.send(200,"application/json","{\"ready\":false,\"total\":0,\"used\":0,\"files\":[]}");return;}
  String json="{\"ready\":true,\"total\":"+String(LittleFS.totalBytes())+
              ",\"used\":"+String(LittleFS.usedBytes())+",\"files\":[";
  File dir=LittleFS.open("/captured_images");bool first=true;
  if (dir && dir.isDirectory()) {
    File f=dir.openNextFile();
    while(f) {
      if(!f.isDirectory()) {
        String n=String(f.name());int p=n.lastIndexOf('/');if(p>=0)n=n.substring(p+1);
        if(validName(n)) {
          if(!first)json+=",";first=false;
          json+="{\"name\":\""+n+"\",\"bytes\":"+String(f.size())+"}";
        }
      }
      f=dir.openNextFile();
    }
  }
  json+="]}";server.send(200,"application/json",json);
}
void servePhoto() {
  String n=server.arg("name");if (!validName(n)||!fsReady){server.send(400,"text/plain","Invalid photo name");return;}
  String p="/captured_images/"+n;
  File f=LittleFS.open(p,"r");
  if (!f || f.isDirectory()){server.send(404,"text/plain","Photo not found");return;}
  if (server.arg("download")=="1") server.sendHeader("Content-Disposition","attachment; filename=\""+n+"\"");
  server.sendHeader("Cache-Control","no-store");
  server.streamFile(f,"image/jpeg");f.close();
}
void deletePhoto() {
  String n=server.arg("name");if (!validName(n)||!fsReady){server.send(400,"text/plain","Invalid photo");return;}
  bool ok=LittleFS.remove("/captured_images/"+n);
  server.send(ok?200:404,"text/plain",ok?"Deleted":"Photo not found");
}

// Startup and main service loop ---------------------------------------------
// Initialize motor pins before network startup so they remain idle during boot.
void setup() {
  Serial.begin(115200);delay(300);
  if (!initMotorPins()) {
    emergency=true;
    Serial.println("ERROR: Motor PWM init failed; commands locked");
  } else {
    Serial.println("Motor PWM ready (GPIO 18,19,21,22). OUTPUTS OFF.");
  }
  if (!initSensors()) {
    Serial.println("ERROR: Servo PWM init failed. AUTO unavailable.");
  } else {
    Serial.println("Servo PWM ready (GPIO27). HC-SR04 TRIG=25, ECHO=26 (divider required)");
  }
  fsReady=LittleFS.begin(false); // Never auto-format existing gallery.
  if (fsReady && !LittleFS.exists("/captured_images")) LittleFS.mkdir("/captured_images");
  Serial.println(fsReady?"Photo storage ready":"PHOTO STORAGE FAILED");
  // Set DHCP hostname BEFORE any Wi-Fi start. Phone hotspot may display this name.
  WiFi.setHostname("SENTINEL-ROVER");
  WiFi.mode(ENABLE_STA_HOTSPOT ? WIFI_AP_STA : WIFI_AP);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  if (!WiFi.softAPConfig(robotIP,robotGW,robotMask)) Serial.println("Robot AP static IP config failed!");
  const bool apStarted=WiFi.softAP(ROBOT_SSID,ROBOT_PASS);
  Serial.printf("Robot AP: %s\n", apStarted?"STARTED":"FAILED");
  Serial.print("Robot AP IP: ");Serial.println(WiFi.softAPIP());
  if (ENABLE_STA_HOTSPOT) {
    if (HOTSPOT_SSID[0] == '\0') {
      // Keep the rover AP active while the user configures the hotspot.
      Serial.println("HOTSPOT NOT CONFIGURED: set SENTINEL_HOTSPOT_SSID in local secrets.h.");
    } else {
      WiFi.begin(HOTSPOT_SSID, HOTSPOT_PASS);
      Serial.println("Connecting to 2.4 GHz phone hotspot (non-blocking)...");
    }
  }
  server.on("/", HTTP_GET, [](){
    server.sendHeader("Cache-Control", "no-store, max-age=0");
    server.send_P(200, "text/html; charset=utf-8", PAGE);
  });
  server.on("/app.js", HTTP_GET, [](){
    server.sendHeader("Cache-Control", "no-store, max-age=0");
    server.send_P(200, "application/javascript; charset=utf-8", APP_JS);
  });
  server.on("/status",HTTP_GET,handleStatus);
  server.on("/heartbeat",HTTP_GET,handleHeartbeat);
  server.on("/sensor-test",HTTP_GET,handleSensorTest);
  server.on("/mode",HTTP_GET,handleMode);
  server.on("/auto-arm",HTTP_GET,handleAutoArm);
  server.on("/drive",HTTP_GET,handleDrive);
  server.on("/hold",HTTP_GET,handleHold);
  server.on("/control",HTTP_GET,handleControl);
  server.on("/emergency",HTTP_GET,handleEmergency);
  server.on("/reset",HTTP_GET,handleReset);
  server.on("/photo-session",HTTP_POST,handlePhotoSession);
  server.on("/upload-photo",HTTP_POST,uploadResult,uploadData);
  server.on("/photos",HTTP_GET,listPhotos);
  server.on("/photo",HTTP_GET,servePhoto);
  server.on("/delete-photo",HTTP_POST,deletePhoto);
  server.begin();
  Serial.println("Dashboard ready: http://192.168.4.1");
}
/** Process HTTP requests, Wi-Fi state transitions, and motor safety checks. */
void loop() {
  server.handleClient();
  // Print only transitions; useful when checking phone hotspot's device list.
  if (ENABLE_STA_HOTSPOT && HOTSPOT_SSID[0] != '\0') {
    static int previousStationState=-1;
    const int state=(WiFi.status()==WL_CONNECTED)?1:0;
    if (state!=previousStationState) {
      previousStationState=state;
      if (state) {
        Serial.print("Phone hotspot CONNECTED; ESP32 IP: ");
        Serial.println(WiFi.localIP());
      } else Serial.println("Phone hotspot NOT CONNECTED; Robot AP remains available.");
    }
  }
  if (mode=="MANUAL" && motion!="STOP" && (millis()-lastDriveCommand>MOTOR_WATCHDOG_MS)) {
    stopRobot();
    Serial.println("WATCHDOG: motors OFF (lost command heartbeat)");
  }
  // A lost browser request must never leave a capture interlock armed forever.
  if (photoCaptureActive && millis()-photoSessionStartedAt > PHOTO_SESSION_TIMEOUT_MS) {
    stopRobot();
    cancelPhotoSession();
    autoMotorArmed = false;
    if (mode == "AUTO") {
      centerServo();
      setAutoStage(AutoStage::CENTERING, "PHOTO TIMEOUT - DISARMED");
    }
    Serial.println("PHOTO TIMEOUT: motors remain disarmed");
  }
  serviceAuto();
  delay(1);
}
