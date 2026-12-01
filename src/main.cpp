/*
 * esp32-vision-turret — firmware
 *
 * A 2-axis pan/tilt turret driven in four stages:
 *
 *   SLEEP / STANDBY  ->  RADAR_WAKE  ->  CAM_VERIFY_AIM  ->  TRIGGER_FIRE
 *        ^                                                       |
 *        +-------------------------------------------------------+
 *
 *   1. STANDBY   the S3 idles with the servos parked and the camera stream
 *                unused; only the HLK-LD2450 radar is watched.
 *   2. RADAR_WAKE a radar target inside RADAR_MAX_RANGE_MM wakes the turret and
 *                the X/Y coordinates give a first pan/tilt aim (atan2(X, Y)).
 *   3. CAM_VERIFY_AIM the camera + host OpenCV tracker confirms the target and
 *                sends "LOCK" over UDP; the aim is refined from the image.
 *   4. TRIGGER_FIRE the trigger output pulses once (relay / MOSFET / servo),
 *                then the turret returns to STANDBY after a cooldown.
 *
 * Safety defaults: the trigger is DISARMED at boot (the ARM command enables it),
 * a single pulse is limited to FIRE_DURATION_MS, a cooldown is enforced, and
 * every stage has a timeout that falls back to STANDBY.
 *
 * Commands (USB serial or UDP, port 4210, one command per line/datagram):
 *   90,120 | P90 | T120 | PAN,90 | P90,T120   absolute angles
 *   CENTER / C       go to 90/90
 *   SWEEP / STOP     test sweep on / freeze
 *   AUTO / MANUAL    enable / disable the 4-stage state machine
 *   ARM / DISARM     allow / block the trigger
 *   LOCK             camera confirmation (sent by host/tracker_example.py)
 *   FIRE             manual trigger pulse (requires ARM)
 *   STATUS / ?       print state
 *
 * License: MIT (see LICENSE)
 */

#include <Arduino.h>
#include <ESP32Servo.h>
#include <math.h>

// Optional Wi-Fi credentials, kept out of git:
//   cp include/wifi_secrets.example.h include/wifi_secrets.h  (then edit)
#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#endif

#if defined(TURRET_WIFI_SSID) && defined(TURRET_WIFI_PASS)
#include <WiFi.h>
#include <WiFiUdp.h>
#define TURRET_USE_WIFI 1
#endif

// HLK-LD2450 radar as the wake-up / coarse-aim sensor.
// Enabled with -DTURRET_USE_RADAR in platformio.ini build_flags.
#ifdef TURRET_USE_RADAR
#include "ld2450_helper.h"
#endif

// ---------------------------------------------------------------------------
// Build-time configuration (override with -D... in platformio.ini)
// ---------------------------------------------------------------------------
#ifndef PAN_PIN
#define PAN_PIN 4           // esp32cam: 12 | esp32-s3-devkitc-1: 4
#endif
#ifndef TILT_PIN
#define TILT_PIN 5          // esp32cam: 13 | esp32-s3-devkitc-1: 5
#endif
#ifndef UDP_PORT
#define UDP_PORT 4210
#endif

// LD2450 UART (256000 8N1). ESP32-CAM: GPIO16/17 belong to PSRAM, so use
// 14/15 (and no SD card) there — see README.
#ifndef RADAR_RX_PIN
#define RADAR_RX_PIN 16     // ESP32 RX <- radar TX
#endif
#ifndef RADAR_TX_PIN
#define RADAR_TX_PIN 17     // ESP32 TX -> radar RX (configuration only)
#endif

// Trigger output: relay / MOSFET gate / small servo. Set to -1 to disable.
#ifndef TRIGGER_PIN
#define TRIGGER_PIN 26
#endif
#ifndef TRIGGER_ACTIVE_HIGH
#define TRIGGER_ACTIVE_HIGH 1
#endif

// Optional camera power switch (MOSFET on the ESP32-CAM 5V line).
// #define CAM_PWR_PIN 7

// Mechanical limits — keep the bracket away from the servo end stops.
#define PAN_MIN_DEG 0
#define PAN_MAX_DEG 180
#define TILT_MIN_DEG 30
#define TILT_MAX_DEG 150

#define PAN_CENTER_DEG 90
#define TILT_CENTER_DEG 90

// Servo pulse width (microseconds). SG90 / MG90S both work with this range.
#define SERVO_MIN_US 500
#define SERVO_MAX_US 2400

// Smoothing: maximum degrees per second the arm may travel.
#define SLEW_RATE_DPS 180.0f

// Idle sweep (started with the SWEEP command)
#define SWEEP_PERIOD_MS 8000
#define SWEEP_PAN_AMPLITUDE 60.0f
#define SWEEP_TILT_AMPLITUDE 20.0f

// --- State machine tuning --------------------------------------------------
#define RADAR_MAX_RANGE_MM 6000       // ignore targets further than this
#define RADAR_MIN_RANGE_MM 200        // ignore the desk right in front of it
#define RADAR_HEIGHT_MM 300           // sensor height above the target plane
#define AIM_TOLERANCE_DEG 5.0f        // "aimed" window before camera verify
#define RADAR_WAKE_TIMEOUT_MS 4000    // never reach camera stage -> standby
#define CAM_VERIFY_TIMEOUT_MS 3000    // no LOCK from the camera -> standby
#define CAM_LOCK_HOLD_MS 800          // a LOCK is valid this long without refresh
#define FIRE_DURATION_MS 150          // single trigger pulse
#define FIRE_COOLDOWN_MS 2500         // minimum gap between shots

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------
enum class Mode : uint8_t { Standby, RadarWake, CamVerify, TriggerFire };

static const char *modeName(Mode m) {
  switch (m) {
    case Mode::Standby: return "STANDBY";
    case Mode::RadarWake: return "RADAR_WAKE";
    case Mode::CamVerify: return "CAM_VERIFY_AIM";
    case Mode::TriggerFire: return "TRIGGER_FIRE";
  }
  return "?";
}

Servo panServo;
Servo tiltServo;

static float currentPan = PAN_CENTER_DEG;
static float currentTilt = TILT_CENTER_DEG;
static float targetPan = PAN_CENTER_DEG;
static float targetTilt = TILT_CENTER_DEG;

static int writtenPan = -1;   // last angle actually pushed to the servo
static int writtenTilt = -1;

static bool sweepEnabled = false;
static uint32_t sweepStartMs = 0;

static Mode mode = Mode::Standby;
static uint32_t modeSince = 0;
static bool autoMode =
#ifdef TURRET_USE_RADAR
    true;                     // radar build runs the mission by default
#else
    false;                    // servo-only build starts in manual mode
#endif
static bool armed = false;              // trigger permission, off at boot
static uint32_t camLockMs = 0;
static uint32_t nextFireAllowedMs = 0;
static uint32_t fireUntilMs = 0;
static bool firePulseActive = false;
static bool shotFired = false;

static char serialLine[64];
static size_t serialLen = 0;

#ifdef TURRET_USE_WIFI
WiFiUDP udp;
#endif

#ifdef TURRET_USE_RADAR
HardwareSerial radarSerial(1);
ld2450::Parser radarParser;
ld2450::Frame radarFrame;
static ld2450::Target radarTarget;
static bool radarHasTarget = false;
static uint32_t lastRadarFrameMs = 0;
#endif

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------
static float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static int clampPan(int v) { return (int)clampf((float)v, PAN_MIN_DEG, PAN_MAX_DEG); }
static int clampTilt(int v) { return (int)clampf((float)v, TILT_MIN_DEG, TILT_MAX_DEG); }

static float moveToward(float from, float to, float maxStep) {
  float diff = to - from;
  if (fabsf(diff) <= maxStep) return to;
  return from + (diff > 0 ? maxStep : -maxStep);
}

// Strict integer parse: rejects "12abc", accepts "-90", "+45".
static bool parseIntStrict(const String &s, int &out) {
  if (s.length() == 0 || s.length() > 6) return false;
  size_t i = 0;
  if (s[0] == '+' || s[0] == '-') i = 1;
  if (i >= s.length()) return false;
  for (size_t k = i; k < s.length(); k++) {
    if (!isDigit(s[k])) return false;
  }
  out = s.toInt();
  return true;
}

static void setMode(Mode m) {
  if (m == mode) return;
  mode = m;
  modeSince = millis();
  Serial.printf("[STATE] -> %s\n", modeName(m));
}

static void setTrigger(bool on) {
#if TRIGGER_PIN >= 0
  bool level = TRIGGER_ACTIVE_HIGH ? on : !on;
  digitalWrite(TRIGGER_PIN, level ? HIGH : LOW);
#else
  (void)on;
#endif
}

static void printStatus(String &out) {
  out += "OK P=" + String((int)lroundf(currentPan)) +
         " T=" + String((int)lroundf(currentTilt)) +
         " target=" + String((int)lroundf(targetPan)) + "," +
         String((int)lroundf(targetTilt)) +
         " mode=" + String(modeName(mode)) +
         " auto=" + String(autoMode ? 1 : 0) +
         " arm=" + String(armed ? 1 : 0) +
         " sweep=" + String(sweepEnabled ? 1 : 0);
}

// ---------------------------------------------------------------------------
// Command parser
// ---------------------------------------------------------------------------
static bool handleCommand(String raw, String &reply) {
  raw.trim();
  if (raw.length() == 0) return false;

  String cmd = raw;
  cmd.toUpperCase();

  if (cmd == "?" || cmd == "STATUS") {
    printStatus(reply);
    return true;
  }
  if (cmd == "C" || cmd == "CENTER") {
    autoMode = false;
    sweepEnabled = false;
    targetPan = PAN_CENTER_DEG;
    targetTilt = TILT_CENTER_DEG;
    reply = "OK CENTER";
    return true;
  }
  if (cmd == "SWEEP") {
    autoMode = false;
    sweepEnabled = true;
    sweepStartMs = millis();
    reply = "OK SWEEP";
    return true;
  }
  if (cmd == "STOP" || cmd == "HOLD" || cmd == "S") {
    autoMode = false;
    sweepEnabled = false;
    targetPan = currentPan;
    targetTilt = currentTilt;
    reply = "OK HOLD";
    return true;
  }
  if (cmd == "AUTO") {
    autoMode = true;
    sweepEnabled = false;
    setMode(Mode::Standby);
    modeSince = millis();
    reply = "OK AUTO";
    return true;
  }
  if (cmd == "MANUAL") {
    autoMode = false;
    sweepEnabled = false;
    setMode(Mode::Standby);
    reply = "OK MANUAL";
    return true;
  }
  if (cmd == "ARM") {
    armed = true;
    reply = "OK ARMED";
    return true;
  }
  if (cmd == "DISARM") {
    armed = false;
    setTrigger(false);
    firePulseActive = false;
    reply = "OK DISARMED";
    return true;
  }
  if (cmd == "LOCK") {
    camLockMs = millis();
    reply = "OK LOCK";
    return true;
  }
  if (cmd == "FIRE") {
    if (!armed) {
      reply = "ERR DISARMED";
      return false;
    }
    if (millis() < nextFireAllowedMs) {
      reply = "ERR COOLDOWN";
      return false;
    }
    shotFired = false;
    setMode(Mode::TriggerFire);    // manual shot: skip the mission stages
    modeSince = millis();
    reply = "OK FIRE";
    return true;
  }

  // Normalise the long axis names so "PAN,90" becomes "P,90".
  cmd.replace("PAN", "P");
  cmd.replace("TILT", "T");

  bool touchedPan = false;
  bool touchedTilt = false;

  int from = 0;
  int len = (int)cmd.length();
  while (from <= len) {
    int to = cmd.indexOf(',', from);
    if (to < 0) to = len;
    String tok = cmd.substring(from, to);
    tok.trim();
    from = to + 1;

    if (tok.length() == 0) {
      reply = "ERR empty field";
      return false;
    }

    char kind = 0;
    if (tok[0] == 'P' || tok[0] == 'T') {
      kind = tok[0];
      tok = tok.substring(1);
      tok.trim();
    }

    int val = 0;
    if (!parseIntStrict(tok, val)) {
      reply = "ERR bad number '" + tok + "'";
      return false;
    }

    if (kind == 0) {
      // A bare number fills the first free axis: "90,120" -> pan, tilt.
      kind = touchedPan ? 'T' : 'P';
    }

    if (kind == 'P') {
      targetPan = (float)clampPan(val);
      touchedPan = true;
    } else {
      targetTilt = (float)clampTilt(val);
      touchedTilt = true;
    }

    if (to >= len) break;
  }

  if (!touchedPan && !touchedTilt) {
    reply = "ERR unknown command";
    return false;
  }

  autoMode = false;      // a manual target takes over from the state machine
  sweepEnabled = false;
  printStatus(reply);
  return true;
}

// ---------------------------------------------------------------------------
// Serial input (line based, '\n' or '\r' terminated)
// ---------------------------------------------------------------------------
static void pollSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialLen > 0) {
        serialLine[serialLen] = '\0';
        String reply;
        handleCommand(String(serialLine), reply);
        Serial.println(reply);
        serialLen = 0;
      }
    } else if (serialLen < sizeof(serialLine) - 1) {
      serialLine[serialLen++] = c;
    }
  }
}

// ---------------------------------------------------------------------------
// UDP input: one command per datagram, reply goes back to the sender
// ---------------------------------------------------------------------------
#ifdef TURRET_USE_WIFI
static void pollUdp() {
  int size = udp.parsePacket();
  if (size <= 0) return;

  char buf[64];
  int n = udp.read(buf, sizeof(buf) - 1);
  if (n <= 0) return;
  buf[n] = '\0';

  String reply;
  handleCommand(String(buf), reply);

  udp.beginPacket(udp.remoteIP(), udp.remotePort());
  udp.write((const uint8_t *)reply.c_str(), reply.length());
  udp.endPacket();
}
#endif

// ---------------------------------------------------------------------------
// Motion
// ---------------------------------------------------------------------------
static void writeServos() {
  int p = (int)lroundf(currentPan);
  int t = (int)lroundf(currentTilt);
  if (p != writtenPan) {
    panServo.write(p);
    writtenPan = p;
  }
  if (t != writtenTilt) {
    tiltServo.write(t);
    writtenTilt = t;
  }
}

static void updateMotion() {
  static uint32_t lastMs = 0;
  uint32_t now = millis();
  float dt = (now - lastMs) / 1000.0f;
  lastMs = now;
  if (dt > 0.2f) dt = 0.2f;   // after a stall, do not jump

  float step = SLEW_RATE_DPS * dt;
  currentPan = moveToward(currentPan, targetPan, step);
  currentTilt = moveToward(currentTilt, targetTilt, step);
  writeServos();
}

static void updateIdleSweep() {
  if (!sweepEnabled) return;
  float phase = (float)((millis() - sweepStartMs) % SWEEP_PERIOD_MS) / (float)SWEEP_PERIOD_MS;
  float wave = sinf(phase * 2.0f * (float)PI);
  targetPan = clampf(PAN_CENTER_DEG + SWEEP_PAN_AMPLITUDE * wave, PAN_MIN_DEG, PAN_MAX_DEG);
  targetTilt = clampf(TILT_CENTER_DEG + SWEEP_TILT_AMPLITUDE * wave, TILT_MIN_DEG, TILT_MAX_DEG);
}

// ---------------------------------------------------------------------------
// Radar (stage 1 sensor)
// ---------------------------------------------------------------------------
#ifdef TURRET_USE_RADAR
static void updateRadar() {
  if (radarParser.poll(radarFrame)) {
    lastRadarFrameMs = millis();
    ld2450::Target t = ld2450::nearestTarget(radarFrame);
    bool usable = t.valid && t.y_mm >= RADAR_MIN_RANGE_MM &&
                  t.y_mm <= RADAR_MAX_RANGE_MM;
    radarTarget = t;
    radarHasTarget = usable;
  }
  if (millis() - lastRadarFrameMs > 1000) {
    radarHasTarget = false;   // radar went quiet
  }
}

// Stage 2 aim: radar X/Y -> pan (atan2) + a light tilt hint from range.
static void aimFromRadar() {
  if (!radarHasTarget) return;
  float pan = ld2450::panAngleFor(radarTarget, (float)PAN_CENTER_DEG);
  float tilt = ld2450::tiltHintDeg(radarTarget, (float)TILT_CENTER_DEG,
                                   (float)RADAR_HEIGHT_MM);
  if (!isnan(pan)) targetPan = clampf(pan, PAN_MIN_DEG, PAN_MAX_DEG);
  if (!isnan(tilt)) targetTilt = clampf(tilt, TILT_MIN_DEG, TILT_MAX_DEG);
}

static bool aimReached() {
  return fabsf(currentPan - targetPan) <= AIM_TOLERANCE_DEG &&
         fabsf(currentTilt - targetTilt) <= AIM_TOLERANCE_DEG;
}
#endif

// ---------------------------------------------------------------------------
// The four-stage mission
// ---------------------------------------------------------------------------
static void enterStandby() {
  setTrigger(false);
  firePulseActive = false;
  shotFired = false;
  targetPan = PAN_CENTER_DEG;
  targetTilt = TILT_CENTER_DEG;
  setMode(Mode::Standby);
}

static void updateMission() {
  uint32_t now = millis();

#ifdef TURRET_USE_RADAR
  updateRadar();
#endif

  // Trigger pulse handling runs in every mode so it always ends.
  if (firePulseActive && now >= fireUntilMs) {
    setTrigger(false);
    firePulseActive = false;
    nextFireAllowedMs = now + FIRE_COOLDOWN_MS;
    Serial.println("[TRIGGER] pulse done, cooldown");
    if (mode == Mode::TriggerFire) {
      enterStandby();
    }
  }

  if (!autoMode) return;

  switch (mode) {
    case Mode::Standby:
#ifdef TURRET_USE_RADAR
      if (radarHasTarget) {
        aimFromRadar();
#ifdef CAM_PWR_PIN
        digitalWrite(CAM_PWR_PIN, HIGH);   // camera on for stage 3
#endif
        Serial.printf("[RADAR] target x=%dmm y=%dmm -> P%.0f T%.0f\n",
                      radarTarget.x_mm, radarTarget.y_mm, targetPan, targetTilt);
        setMode(Mode::RadarWake);
      } else
#endif
      // Camera-only deployment: a LOCK from the host tracker is the wake event.
      if (camLockMs != 0 && now - camLockMs < CAM_LOCK_HOLD_MS) {
        setMode(Mode::CamVerify);
      }
      break;

    case Mode::RadarWake:
#ifdef TURRET_USE_RADAR
      if (!radarHasTarget) {
        enterStandby();
        break;
      }
      aimFromRadar();                       // keep refining while slewing
      if (aimReached()) {
        setMode(Mode::CamVerify);
      } else if (now - modeSince > RADAR_WAKE_TIMEOUT_MS) {
        Serial.println("[RADAR] wake timeout");
        enterStandby();
      }
#endif
      break;

    case Mode::CamVerify: {
#ifdef TURRET_USE_RADAR
      if (!radarHasTarget) {
        enterStandby();               // radar lost the target
        break;
      }
#endif
      bool locked = camLockMs != 0 && (now - camLockMs) < CAM_LOCK_HOLD_MS;
      if (locked) {
        if (!armed) {
          // Aim is confirmed but the trigger is not enabled: hold and report.
          static uint32_t lastNotice = 0;
          if (now - lastNotice > 2000) {
            Serial.println("[CAM] LOCK confirmed (disarmed — send ARM to allow firing)");
            lastNotice = now;
          }
        } else if (now >= nextFireAllowedMs) {
          setMode(Mode::TriggerFire);
        }
        break;
      }
      if (now - modeSince > CAM_VERIFY_TIMEOUT_MS) {
        Serial.println("[CAM] verify timeout, no LOCK");
        enterStandby();
      }
      break;
    }

    case Mode::TriggerFire:
      if (!shotFired) {
        setTrigger(true);
        firePulseActive = true;
        shotFired = true;
        fireUntilMs = now + FIRE_DURATION_MS;
        Serial.println("[TRIGGER] fire");
      }
      break;
  }
}

// ---------------------------------------------------------------------------
// Boot self test: slow sweep so you can see both axes move and check wiring
// ---------------------------------------------------------------------------
static void selfTestSweep() {
  Serial.println("Self test: pan 45 -> 135, tilt 60 -> 120");

  const int panPath[] = {PAN_CENTER_DEG, 45, 135, PAN_CENTER_DEG};
  const int tiltPath[] = {TILT_CENTER_DEG, 60, 120, TILT_CENTER_DEG};

  for (size_t i = 0; i < sizeof(panPath) / sizeof(panPath[0]); i++) {
    targetPan = (float)panPath[i];
    targetTilt = (float)tiltPath[i];
    uint32_t start = millis();
    while (millis() - start < 1200) {
      updateMotion();
      delay(10);
    }
  }
  targetPan = PAN_CENTER_DEG;
  targetTilt = TILT_CENTER_DEG;
  currentPan = PAN_CENTER_DEG;
  currentTilt = TILT_CENTER_DEG;
  writeServos();
  Serial.println("Ready. Commands: 90,120 | AUTO | ARM | LOCK | FIRE | SWEEP | STATUS");
}

// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(200);

#if TRIGGER_PIN >= 0
  pinMode(TRIGGER_PIN, OUTPUT);
  setTrigger(false);            // disarmed low at boot
#else
  Serial.println("Trigger: disabled (TRIGGER_PIN=-1)");
#endif
#ifdef CAM_PWR_PIN
  pinMode(CAM_PWR_PIN, OUTPUT);
  digitalWrite(CAM_PWR_PIN, LOW);   // camera off until a target appears
#endif

  // Give each servo its own LEDC timer so they do not fight over channels.
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);

  panServo.setPeriodHertz(50);
  tiltServo.setPeriodHertz(50);
  if (!panServo.attach(PAN_PIN, SERVO_MIN_US, SERVO_MAX_US)) {
    Serial.printf("ERROR: pan servo failed to attach on GPIO%d\n", PAN_PIN);
  }
  if (!tiltServo.attach(TILT_PIN, SERVO_MIN_US, SERVO_MAX_US)) {
    Serial.printf("ERROR: tilt servo failed to attach on GPIO%d\n", TILT_PIN);
  }

  panServo.write(PAN_CENTER_DEG);
  tiltServo.write(TILT_CENTER_DEG);
  writtenPan = PAN_CENTER_DEG;
  writtenTilt = TILT_CENTER_DEG;

  Serial.printf("esp32-vision-turret | pan=GPIO%d tilt=GPIO%d\n", PAN_PIN, TILT_PIN);

#ifdef TURRET_USE_WIFI
  Serial.printf("Wi-Fi: connecting to \"%s\"", TURRET_WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(TURRET_WIFI_SSID, TURRET_WIFI_PASS);
  uint32_t wifiStart = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - wifiStart < 15000) {
    delay(300);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    udp.begin(UDP_PORT);
    Serial.printf("Wi-Fi: %s | UDP listening on port %d\n",
                  WiFi.localIP().toString().c_str(), UDP_PORT);
  } else {
    Serial.println("Wi-Fi: not connected — serial commands only");
  }
#else
  Serial.println("Wi-Fi: disabled (copy include/wifi_secrets.example.h to wifi_secrets.h to enable UDP)");
#endif

#ifdef TURRET_USE_RADAR
  radarSerial.begin(ld2450::kBaud, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
  radarParser.begin(radarSerial);
  Serial.printf("Radar: LD2450 on RX=GPIO%d TX=GPIO%d @ %u bps\n",
                RADAR_RX_PIN, RADAR_TX_PIN, (unsigned)ld2450::kBaud);
#endif

  selfTestSweep();
  modeSince = millis();
}

void loop() {
  pollSerial();
#ifdef TURRET_USE_WIFI
  pollUdp();
#endif
  updateMission();
  updateIdleSweep();
  updateMotion();
  delay(10);
}
