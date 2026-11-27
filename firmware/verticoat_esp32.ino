/**
 * @file verticoat_esp32.ino
 * @brief Verticoat Autonomous Interior Wall-Painting Robot Firmware
 *
 * Implements a deterministic Finite State Machine (FSM) for Boustrophedon
 * (raster scan) wall coverage on an ESP32 (240 MHz dual-core, Soft-AP mode).
 *
 * Hardware Architecture:
 *  - L298N Driver #1 : 4-wheel differential-drive rover base (horizontal step)
 *  - L298N Driver #2 : 2020 V-Slot vertical rail carriage (GT2 belt & pulley)
 *  - IRF520 MOSFET   : 12V diaphragm paint pump PWM modulation (65% optimal)
 *  - Limit Switches  : Top (GPIO 34) & Bottom (GPIO 35) active-LOW end-stops
 *  - Soft-AP Web UI  : Self-hosted HTML5 dashboard at http://192.168.4.1
 *
 * Compatibility: ESP32 Arduino Core 2.x / 3.x (uses analogWrite)
 * Project: BroadBeat Labs — Sri Eshwar College of Engineering
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>

// ============================================================================
// GPIO Pin Definitions (Single Source of Truth: Project Report Table 7 & Ann. VII)
// ============================================================================

// L298N Driver #1: Differential-Drive Rover Base Motors
constexpr uint8_t ENA_BASE = 4;    // PWM Output: Left wheels speed
constexpr uint8_t IN1_BASE = 16;   // Digital Output: Left wheels forward
constexpr uint8_t IN2_BASE = 17;   // Digital Output: Left wheels reverse
constexpr uint8_t IN3_BASE = 18;   // Digital Output: Right wheels forward
constexpr uint8_t IN4_BASE = 19;   // Digital Output: Right wheels reverse
constexpr uint8_t ENB_BASE = 2;    // PWM Output: Right wheels speed

// L298N Driver #2: Vertical 2020 V-Slot Rail Carriage Motor (GT2 Belt)
constexpr uint8_t ENA_RAIL = 27;   // PWM Output: Vertical carriage speed
constexpr uint8_t IN1_RAIL = 25;   // Digital Output: Rail motor UP
constexpr uint8_t IN2_RAIL = 26;   // Digital Output: Rail motor DOWN

// IRF520 MOSFET Module: 12V Diaphragm Paint Pump
constexpr uint8_t PUMP_PWM_PIN = 33; // PWM Output: Pump flow control (SIG)

// Mechanical Roller Limit Switches (Active-LOW, external 10k pull-up required;
// GPIO 34 and GPIO 35 are input-only pins on ESP32 without internal pull-ups)
constexpr uint8_t LIMIT_TOP_PIN = 34; // Digital Input: Top end-stop signal
constexpr uint8_t LIMIT_BOT_PIN = 35; // Digital Input: Bottom end-stop signal

// ============================================================================
// Wi-Fi Soft-AP Configuration
// ============================================================================

const char* AP_SSID = "VertiCoat_Control";
const char* AP_PASS = "verticoat123";

// ============================================================================
// Calibrated Default Motion & Spray Parameters
// ============================================================================

int baseDriveSpeed   = 180;   // Rover speed (0-255)   -> ~0.10 m/s
int turningSpeed     = 150;   // Differential turn PWM (0-255)
int verticalLiftSpd  = 200;   // Rail speed (0-255)    -> ~0.14 m/s
int sprayPumpFlow    = 165;   // Pump PWM (0-255)      -> 65% duty cycle
float shiftTimeSec   = 0.5f;  // Lateral step duration -> 0.5 s (~5 cm step)
unsigned long shiftDurationMs = 500UL;

constexpr unsigned long LIMIT_DEBOUNCE_MS = 15UL;

// ============================================================================
// Finite State Machine (FSM) State Definitions
// ============================================================================

enum SystemState {
  STATE_IDLE,
  STATE_VERTICAL_MOVE,
  STATE_CHASSIS_SHIFT,
  STATE_SAFETY_STOP
};

SystemState currentState = STATE_IDLE;
bool movingUp = true;                // true = upward sweep, false = downward sweep
unsigned long shiftStartTime = 0;    // Timestamp when lateral rover step started
unsigned long limitHitTime   = 0;    // Debounce timer for mechanical switches

WebServer server(80);

// ============================================================================
// Embedded HTML5 / CSS / JS Control Dashboard (Stored in Flash via PROGMEM)
// ============================================================================

const char MAIN_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>VertiCoat Control Panel</title>
  <style>
    body { background:#12161f; color:#e2e8f0; font-family:sans-serif; text-align:center; margin:0; padding:12px; }
    .panel { background:#1e2433; border-radius:12px; padding:16px; max-width:420px; margin:12px auto; box-shadow:0 4px 12px rgba(0,0,0,0.4); }
    h2 { margin:0 0 6px; font-size:18px; color:#38bdf8; letter-spacing:1px; }
    h3 { font-size:13px; color:#94a3b8; letter-spacing:1px; text-align:left; margin-top:0; }
    .status { font-size:12px; color:#94a3b8; margin-bottom:8px; }
    .row { display:flex; align-items:center; justify-content:space-between; margin:10px 0; font-size:13px; font-weight:bold; }
    input[type=range] { width:52%; accent-color:#38bdf8; }
    .val { color:#38bdf8; width:35px; text-align:right; }
    .btn { border:none; border-radius:8px; padding:12px 16px; font-weight:bold; font-size:14px; cursor:pointer; color:#fff; margin:4px; }
    .btn-full { width:95%; padding:14px; font-size:15px; }
    .btn-start { background:#10b981; }
    .btn-cancel { background:#475569; }
    .btn-stop { background:#ef4444; }
    .btn-lift { background:#7c3aed; width:30%; }
    .btn-pump-on { background:#f59e0b; width:45%; }
    .btn-pump-off { background:#475569; width:45%; }
    .dpad { display:grid; grid-template-columns:repeat(3, 70px); gap:8px; justify-content:center; margin:12px 0; }
    .dpad-btn { background:#38bdf8; color:#0f172a; border:none; border-radius:8px; height:48px; font-size:18px; font-weight:bold; cursor:pointer; }
    input[type=number] { background:#0f172a; color:#38bdf8; border:1px solid #334155; border-radius:6px; padding:6px; width:65px; text-align:center; font-weight:bold; }
  </style>
</head>
<body>
  <div class="panel">
    <h2>VERTICOAT CONTROL</h2>
    <div class="status" id="st">STATE: READY</div>
    <button class="btn btn-start btn-full" onclick="cmd('/start', 'AUTONOMOUS SWEEP')">START AUTONOMOUS ROUTINE</button>
    <button class="btn btn-cancel btn-full" onclick="cmd('/stop', 'STOPPED')">CANCEL ROUTINE</button>
  </div>

  <div class="panel">
    <h3>SPEED &amp; SHIFT PARAMETERS</h3>
    <div class="row"><span>BASE DRIVE</span><input type="range" min="0" max="255" value="180" oninput="upd('base',this.value,'v_bd')"><span class="val" id="v_bd">180</span></div>
    <div class="row"><span>TURNING SPEED</span><input type="range" min="0" max="255" value="150" oninput="upd('turn',this.value,'v_ts')"><span class="val" id="v_ts">150</span></div>
    <div class="row"><span>VERTICAL LIFT</span><input type="range" min="0" max="255" value="200" oninput="upd('lift',this.value,'v_vl')"><span class="val" id="v_vl">200</span></div>
    <div class="row"><span>SPRAY PUMP</span><input type="range" min="0" max="255" value="165" oninput="upd('pump',this.value,'v_sp')"><span class="val" id="v_sp">165</span></div>
    <div class="row"><span>SHIFT TIME (SEC)</span><input type="number" step="0.1" min="0.1" max="3.0" value="0.5" onchange="upd('shift',this.value,'')"></div>
  </div>

  <div class="panel">
    <h3>MANUAL CHASSIS STEERING</h3>
    <div class="dpad">
      <div></div><button class="dpad-btn" onclick="cmd('/manual?dir=fwd', 'MANUAL FWD')">&#9650;</button><div></div>
      <button class="dpad-btn" onclick="cmd('/manual?dir=left', 'MANUAL LEFT')">&#9664;</button><div></div><button class="dpad-btn" onclick="cmd('/manual?dir=right', 'MANUAL RIGHT')">&#9654;</button>
      <div></div><button class="dpad-btn" onclick="cmd('/manual?dir=rev', 'MANUAL REV')">&#9660;</button><div></div>
    </div>
    <button class="btn btn-stop btn-full" onclick="cmd('/stop', 'EMERGENCY STOP')">HALT ALL MOTORS</button>
  </div>

  <div class="panel">
    <h3>VERTICAL LIFT &amp; SPRAY OVERRIDES</h3>
    <div>
      <button class="btn btn-lift" onclick="cmd('/override?act=up', 'LIFT UP')">LIFT UP &#9650;</button>
      <button class="btn btn-lift" onclick="cmd('/override?act=down', 'LIFT DOWN')">LIFT DOWN &#9660;</button>
      <button class="btn btn-stop" style="width:28%" onclick="cmd('/stop', 'EMERGENCY STOP')">STOP</button>
    </div>
    <div style="margin-top:8px;">
      <button class="btn btn-pump-on" onclick="cmd('/override?act=pumpon', 'PUMP ON')">PUMP ON</button>
      <button class="btn btn-pump-off" onclick="cmd('/override?act=pumpoff', 'PUMP OFF')">PUMP OFF</button>
    </div>
  </div>

  <script>
    function cmd(url, label) {
      if (label) document.getElementById('st').innerText = 'STATE: ' + label;
      fetch(url);
    }
    function upd(param, val, id) {
      if (id) document.getElementById(id).innerText = val;
      fetch('/set?' + param + '=' + val);
    }
  </script>
</body>
</html>
)rawliteral";

// ============================================================================
// Low-Level Actuator Control Helpers
// ============================================================================

void stopRoverBase() {
  analogWrite(ENA_BASE, 0);
  analogWrite(ENB_BASE, 0);
  digitalWrite(IN1_BASE, LOW);
  digitalWrite(IN2_BASE, LOW);
  digitalWrite(IN3_BASE, LOW);
  digitalWrite(IN4_BASE, LOW);
}

void stopRailMotor() {
  analogWrite(ENA_RAIL, 0);
  digitalWrite(IN1_RAIL, LOW);
  digitalWrite(IN2_RAIL, LOW);
}

void setPumpOutput(bool active) {
  analogWrite(PUMP_PWM_PIN, active ? sprayPumpFlow : 0);
}

void stopAllActuators() {
  stopRoverBase();
  stopRailMotor();
  setPumpOutput(false);
}

void driveRailUp() {
  digitalWrite(IN1_RAIL, HIGH);
  digitalWrite(IN2_RAIL, LOW);
  analogWrite(ENA_RAIL, verticalLiftSpd);
}

void driveRailDown() {
  digitalWrite(IN1_RAIL, LOW);
  digitalWrite(IN2_RAIL, HIGH);
  analogWrite(ENA_RAIL, verticalLiftSpd);
}

void driveRoverForward(int speedVal) {
  digitalWrite(IN1_BASE, HIGH);
  digitalWrite(IN2_BASE, LOW);
  digitalWrite(IN3_BASE, HIGH);
  digitalWrite(IN4_BASE, LOW);
  analogWrite(ENA_BASE, speedVal);
  analogWrite(ENB_BASE, speedVal);
}

void driveRoverReverse(int speedVal) {
  digitalWrite(IN1_BASE, LOW);
  digitalWrite(IN2_BASE, HIGH);
  digitalWrite(IN3_BASE, LOW);
  digitalWrite(IN4_BASE, HIGH);
  analogWrite(ENA_BASE, speedVal);
  analogWrite(ENB_BASE, speedVal);
}

void turnRoverLeft(int speedVal) {
  digitalWrite(IN1_BASE, LOW);
  digitalWrite(IN2_BASE, HIGH);
  digitalWrite(IN3_BASE, HIGH);
  digitalWrite(IN4_BASE, LOW);
  analogWrite(ENA_BASE, speedVal);
  analogWrite(ENB_BASE, speedVal);
}

void turnRoverRight(int speedVal) {
  digitalWrite(IN1_BASE, HIGH);
  digitalWrite(IN2_BASE, LOW);
  digitalWrite(IN3_BASE, LOW);
  digitalWrite(IN4_BASE, HIGH);
  analogWrite(ENA_BASE, speedVal);
  analogWrite(ENB_BASE, speedVal);
}

bool isLimitTriggered(uint8_t pin) {
  if (digitalRead(pin) == LOW) {
    if (limitHitTime == 0) {
      limitHitTime = millis();
    } else if (millis() - limitHitTime >= LIMIT_DEBOUNCE_MS) {
      return true;
    }
  } else {
    limitHitTime = 0;
  }
  return false;
}

// ============================================================================
// HTTP Web Server Handlers
// ============================================================================

void handleSetParams() {
  if (server.hasArg("base")) {
    baseDriveSpeed = constrain(server.arg("base").toInt(), 0, 255);
  }
  if (server.hasArg("turn")) {
    turningSpeed = constrain(server.arg("turn").toInt(), 0, 255);
  }
  if (server.hasArg("lift")) {
    verticalLiftSpd = constrain(server.arg("lift").toInt(), 0, 255);
  }
  if (server.hasArg("pump")) {
    sprayPumpFlow = constrain(server.arg("pump").toInt(), 0, 255);
  }
  if (server.hasArg("shift")) {
    shiftTimeSec = constrain(server.arg("shift").toFloat(), 0.1f, 3.0f);
    shiftDurationMs = static_cast<unsigned long>(shiftTimeSec * 1000.0f);
  }
  server.send(200, "text/plain", "UPDATED");
}

void handleManualSteering() {
  currentState = STATE_IDLE;
  stopRailMotor();
  setPumpOutput(false);

  const String dir = server.arg("dir");
  if (dir == "fwd") {
    driveRoverForward(baseDriveSpeed);
  } else if (dir == "rev") {
    driveRoverReverse(baseDriveSpeed);
  } else if (dir == "left") {
    turnRoverLeft(turningSpeed);
  } else if (dir == "right") {
    turnRoverRight(turningSpeed);
  }
  server.send(200, "text/plain", "MANUAL_OK");
}

void handleOverrides() {
  currentState = STATE_IDLE;
  stopRoverBase();

  const String act = server.arg("act");
  if (act == "up") {
    if (digitalRead(LIMIT_TOP_PIN) == HIGH) {
      driveRailUp();
    } else {
      stopRailMotor();
    }
  } else if (act == "down") {
    if (digitalRead(LIMIT_BOT_PIN) == HIGH) {
      driveRailDown();
    } else {
      stopRailMotor();
    }
  } else if (act == "pumpon") {
    setPumpOutput(true);
  } else if (act == "pumpoff") {
    setPumpOutput(false);
  }
  server.send(200, "text/plain", "OVERRIDE_OK");
}

// ============================================================================
// Setup & Main FSM Execution Loop
// ============================================================================

void setup() {
  // Configure L298N Rover Base pins
  pinMode(ENA_BASE, OUTPUT);
  pinMode(ENB_BASE, OUTPUT);
  pinMode(IN1_BASE, OUTPUT);
  pinMode(IN2_BASE, OUTPUT);
  pinMode(IN3_BASE, OUTPUT);
  pinMode(IN4_BASE, OUTPUT);

  // Configure L298N Vertical Rail pins
  pinMode(ENA_RAIL, OUTPUT);
  pinMode(IN1_RAIL, OUTPUT);
  pinMode(IN2_RAIL, OUTPUT);

  // Configure IRF520 Paint Pump MOSFET pin
  pinMode(PUMP_PWM_PIN, OUTPUT);

  // GPIO 34 and GPIO 35 are input-only without internal pull-ups (external pull-ups required)
  pinMode(LIMIT_TOP_PIN, INPUT);
  pinMode(LIMIT_BOT_PIN, INPUT);

  stopAllActuators();

  // Launch self-hosted Soft-AP (default IP: 192.168.4.1)
  WiFi.softAP(AP_SSID, AP_PASS);

  server.on("/", []() {
    server.send_P(200, "text/html", MAIN_PAGE);
  });

  server.on("/start", []() {
    // Begin upward sweep unless already resting at the top end-stop
    movingUp = (digitalRead(LIMIT_TOP_PIN) != LOW);
    limitHitTime = 0;
    currentState = STATE_VERTICAL_MOVE;
    server.send(200, "text/plain", "AUTO_STARTED");
  });

  server.on("/stop", []() {
    currentState = STATE_SAFETY_STOP;
    stopAllActuators();
    server.send(200, "text/plain", "HALTED");
  });

  server.on("/set", handleSetParams);
  server.on("/manual", handleManualSteering);
  server.on("/override", handleOverrides);
  server.begin();
}

void loop() {
  server.handleClient();

  switch (currentState) {
    case STATE_VERTICAL_MOVE:
      stopRoverBase();
      setPumpOutput(true);

      if (movingUp) {
        driveRailUp();
        // Check Top Limit Switch (Active-LOW on GPIO 34)
        if (isLimitTriggered(LIMIT_TOP_PIN)) {
          stopRailMotor();
          setPumpOutput(false); // Pause spray at turnaround to eliminate corner drips
          limitHitTime = 0;
          shiftStartTime = millis();
          currentState = STATE_CHASSIS_SHIFT;
        }
      } else {
        driveRailDown();
        // Check Bottom Limit Switch (Active-LOW on GPIO 35)
        if (isLimitTriggered(LIMIT_BOT_PIN)) {
          stopRailMotor();
          setPumpOutput(false); // Pause spray at turnaround to eliminate corner drips
          limitHitTime = 0;
          shiftStartTime = millis();
          currentState = STATE_CHASSIS_SHIFT;
        }
      }
      break;

    case STATE_CHASSIS_SHIFT:
      stopRailMotor();
      setPumpOutput(false);
      driveRoverForward(baseDriveSpeed);

      if (millis() - shiftStartTime >= shiftDurationMs) {
        stopRoverBase();
        movingUp = !movingUp; // Reverse vertical direction for next Boustrophedon pass
        limitHitTime = 0;
        currentState = STATE_VERTICAL_MOVE;
      }
      break;

    case STATE_SAFETY_STOP:
    case STATE_IDLE:
    default:
      stopAllActuators();
      break;
  }
}
