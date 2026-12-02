
#include <WiFi.h>
#include <WebServer.h>
#include <soc/gpio_reg.h>

// =====================================================
// WIFI ACCESS POINT
// =====================================================
const char* ssid = "SpeedSync";
const char* password = "speed1234";

WebServer server(80);

// =====================================================
// PIN MOTOR L298N
// =====================================================
const int ENA = 14;
const int IN1 = 27;
const int IN2 = 26;

const int ENB = 25;
const int IN3 = 33;
const int IN4 = 32;

// =====================================================
// PIN SENSOR LM393
// (must be GPIO < 32, the ISR reads GPIO_IN_REG directly)
// =====================================================
const int SENSOR_LEFT  = 19;
const int SENSOR_RIGHT = 18;   // was 13: no signal ever reached GPIO 13

// =====================================================
// SENSOR / WHEEL CONFIGURATION
// =====================================================
const int PPR = 20;                       // slots on encoder disk
const float WHEEL_DIAMETER_MM = 65.0;
const float WHEEL_CIRC_CM = PI * WHEEL_DIAMETER_MM / 10.0;   // ~20.4 cm

// Minimum time between two valid pulses.
// TT motor tops out around 250-300 RPM -> ~100 pulses/s -> 10 ms period,
// so 2 ms rejects comparator chatter without dropping real pulses.
const unsigned long DEBOUNCE_US = 2000;

// A slot only counts if the sensor was LOW (blocked) for at least this
// long before going HIGH. LM393 boards chatter at each slot edge, which
// made one slot produce two counts (40 per revolution instead of 20).
// At ~300 RPM the LOW phase is ~5 ms, so 1.5 ms is safe.
const unsigned long MIN_LOW_US = 1500;

// RPM display update interval
const unsigned long RPM_INTERVAL_MS = 250;

// No pulse for this long -> wheel considered stopped
const unsigned long STALL_TIMEOUT_US = 600000;

// =====================================================
// MOTOR CONFIGURATION
// =====================================================
int basePwm = 150;

const int MIN_PWM = 0;
const int MAX_PWM = 255;

// PWM change per control tick while ramping (both directions)
const int RAMP_STEP = 3;

// TT motors don't turn below ~PWM 90 (measured). Starting the ramp here
// skips the humming dead zone, so both wheels break free together
// instead of one starting first and making the car wiggle.
const int START_PWM = 85;

// =====================================================
// SPEED SYNCHRONIZATION (PI on pulse-count difference)
//
// The controller keeps both wheels at the same travelled distance:
//   posError = signed (left - right) distance in the direction of travel,
//              kept across runs so BACKWARD undoes FORWARD's heading error
// Proportional on position == integral on speed, so a permanent
// difference between the motors is corrected without any steady-state
// drift. The extra I term removes the small remaining heading offset.
// =====================================================
const unsigned long CONTROL_INTERVAL_MS = 50;

float KP = 4.0;    // PWM per pulse of position error
float KI = 3.0;    // PWM per (pulse * second)
float KD = 0.8;    // PWM per (pulse / second): damps the left/right see-saw,
                   // which was worst when driving backward

// Error rate is measured over this many control ticks (4 x 50 ms = 200 ms),
// because a 1-pulse step over a single tick would be too noisy.
const int D_WINDOW = 4;
long errHistory[D_WINDOW];
int errHistIdx = 0;
bool errHistValid = false;

const int MAX_CORRECTION = 60;

// =====================================================
// MOTOR DIRECTION
// =====================================================
bool INVERT_LEFT = false;
bool INVERT_RIGHT = false;

// =====================================================
// PWM CONFIGURATION
// =====================================================
// 1 kHz: the L298N is a slow bipolar driver and loses a lot of voltage
// at 20 kHz, so TT motors would not start below ~PWM 170.
const int PWM_FREQ = 1000;
const int PWM_RESOLUTION = 8;

#if ESP_ARDUINO_VERSION_MAJOR < 3
const int PWM_CHANNEL_LEFT = 0;
const int PWM_CHANNEL_RIGHT = 1;
#endif

// =====================================================
// ENCODER VARIABLES (written by ISR)
// =====================================================
portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;

volatile uint32_t countLeft = 0;       // total since boot, never reset
volatile uint32_t countRight = 0;
volatile uint32_t lastEdgeLeftUs = 0;
volatile uint32_t lastEdgeRightUs = 0;
volatile uint32_t lastFallLeftUs = 0;
volatile uint32_t lastFallRightUs = 0;

// Diagnostic: every interrupt, before any filtering
volatile uint32_t rawEdgesLeft = 0;
volatile uint32_t rawEdgesRight = 0;

// =====================================================
// RPM VARIABLES
// =====================================================
float rpmLeft = 0;
float rpmRight = 0;

float filteredRpmLeft = 0;
float filteredRpmRight = 0;

const float FILTER_ALPHA = 0.5;

// =====================================================
// MOTOR CONTROL VARIABLES
// =====================================================
bool motorRunning = false;
bool driveForward = true;
bool syncEnabled = true;

// If one wheel falls this far behind, assume a dead/misaligned encoder
// and stop correcting (otherwise the good wheel gets throttled to a stall).
const long FAULT_PULSES = 2 * PPR;   // 2 wheel revolutions
bool sensorFault = false;

// Diagnostic: run a single motor, sync off, for TEST_DURATION_MS
// after the ramp has reached basePwm
enum TestMode { TEST_NONE, TEST_LEFT, TEST_RIGHT };
TestMode testMode = TEST_NONE;
unsigned long testStartMs = 0;
const unsigned long TEST_DURATION_MS = 3000;

// Signed odometry in pulses (+ forward, - backward). The encoders can't
// sense direction, so pulses are signed with the direction the wheels are
// known to be turning, including while coasting/braking after a run.
long odoLeft = 0;
long odoRight = 0;
uint32_t odoCountLeft = 0;
uint32_t odoCountRight = 0;
int motionDir = 0;                 // +1 forward, -1 backward, 0 = at rest
bool resetOdoWhenStopped = false;  // after a motor test

// Braking (L298N fast stop) before a direction change or after STOP,
// so both wheels stop together instead of coasting unevenly.
bool braking = false;
unsigned long brakeStartMs = 0;
bool pendingStart = false;
bool pendingForward = true;
TestMode pendingMode = TEST_NONE;
const unsigned long BRAKE_MAX_MS = 1500;
const uint32_t STOPPED_US = 150000;     // no pulse for 150 ms = wheel stopped
const uint32_t AT_REST_US = 500000;     // no pulse for 500 ms = car at rest

int currentPwm = 0;

uint32_t startCountLeft = 0;
uint32_t startCountRight = 0;

long posError = 0;
float integral = 0;

// Integral term learned per direction and kept between runs:
// [0] = forward, [1] = backward. Reset only at power-up.
float learnedTrim[2] = {0, 0};
int correction = 0;

int outputLeft = 0;
int outputRight = 0;

// =====================================================
// SENSOR INTERRUPTS
// =====================================================
static inline bool IRAM_ATTR pinHigh(int pin) {
  return (REG_READ(GPIO_IN_REG) >> pin) & 1;
}

// Called on BOTH edges (CHANGE). Falling edges only record their time;
// a rising edge counts as one slot only if the LOW phase before it was
// long enough and the previous counted slot is not too recent.
static inline void IRAM_ATTR handleEdge(int pin,
                                        volatile uint32_t &count,
                                        volatile uint32_t &lastEdgeUs,
                                        volatile uint32_t &lastFallUs,
                                        volatile uint32_t &rawEdges) {
  uint32_t now = micros();
  rawEdges = rawEdges + 1;

  if (!pinHigh(pin)) {
    lastFallUs = now;
    return;
  }

  if (now - lastFallUs < MIN_LOW_US) return;    // glitch right after falling
  if (now - lastEdgeUs < DEBOUNCE_US) return;   // chatter after rising

  portENTER_CRITICAL_ISR(&encMux);
  count = count + 1;
  lastEdgeUs = now;
  portEXIT_CRITICAL_ISR(&encMux);
}

void IRAM_ATTR countLeftPulse() {
  handleEdge(SENSOR_LEFT, countLeft, lastEdgeLeftUs, lastFallLeftUs, rawEdgesLeft);
}

void IRAM_ATTR countRightPulse() {
  handleEdge(SENSOR_RIGHT, countRight, lastEdgeRightUs, lastFallRightUs, rawEdgesRight);
}

void readEncoders(uint32_t &cL, uint32_t &cR, uint32_t &tL, uint32_t &tR) {
  portENTER_CRITICAL(&encMux);
  cL = countLeft;
  cR = countRight;
  tL = lastEdgeLeftUs;
  tR = lastEdgeRightUs;
  portEXIT_CRITICAL(&encMux);
}

// =====================================================
// PWM INITIALIZATION
// =====================================================
void setupPWM() {

#if ESP_ARDUINO_VERSION_MAJOR >= 3

  ledcAttach(ENA, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(ENB, PWM_FREQ, PWM_RESOLUTION);

#else

  ledcSetup(PWM_CHANNEL_LEFT, PWM_FREQ, PWM_RESOLUTION);
  ledcSetup(PWM_CHANNEL_RIGHT, PWM_FREQ, PWM_RESOLUTION);

  ledcAttachPin(ENA, PWM_CHANNEL_LEFT);
  ledcAttachPin(ENB, PWM_CHANNEL_RIGHT);

#endif

}

// =====================================================
// PWM WRITE
// =====================================================
void writePWMLeft(int value) {
  value = constrain(value, MIN_PWM, MAX_PWM);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(ENA, value);
#else
  ledcWrite(PWM_CHANNEL_LEFT, value);
#endif
}

void writePWMRight(int value) {
  value = constrain(value, MIN_PWM, MAX_PWM);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(ENB, value);
#else
  ledcWrite(PWM_CHANNEL_RIGHT, value);
#endif
}

// =====================================================
// MOTOR DIRECTION
// =====================================================
void setMotorDirectionLeft(bool forward) {
  if (INVERT_LEFT) forward = !forward;

  digitalWrite(IN1, forward ? HIGH : LOW);
  digitalWrite(IN2, forward ? LOW : HIGH);
}

void setMotorDirectionRight(bool forward) {
  if (INVERT_RIGHT) forward = !forward;

  digitalWrite(IN3, forward ? HIGH : LOW);
  digitalWrite(IN4, forward ? LOW : HIGH);
}

// =====================================================
// MOTOR OUTPUT
// =====================================================
void setMotor(int leftPWM, int rightPWM) {

  leftPWM = constrain(leftPWM, MIN_PWM, MAX_PWM);
  rightPWM = constrain(rightPWM, MIN_PWM, MAX_PWM);

  writePWMLeft(leftPWM);
  writePWMRight(rightPWM);

  outputLeft = leftPWM;
  outputRight = rightPWM;
}

// =====================================================
// WHEEL STATE / ODOMETRY
// =====================================================
bool wheelsQuietFor(uint32_t quietUs) {
  uint32_t cL, cR, tL, tR;
  readEncoders(cL, cR, tL, tR);
  uint32_t now = micros();
  return (now - tL > quietUs) && (now - tR > quietUs);
}

void updateOdometry() {
  uint32_t cL, cR, tL, tR;
  readEncoders(cL, cR, tL, tR);

  long dL = (long)(cL - odoCountLeft);
  long dR = (long)(cR - odoCountRight);
  odoCountLeft = cL;
  odoCountRight = cR;

  // Pulses while at rest (e.g. wheel turned by hand) have no known
  // direction and are ignored.
  if (motionDir != 0) {
    odoLeft  += motionDir * dL;
    odoRight += motionDir * dR;
  }

  if (!motorRunning && !braking && motionDir != 0 && wheelsQuietFor(AT_REST_US)) {
    motionDir = 0;
    if (resetOdoWhenStopped) {
      odoLeft = 0;
      odoRight = 0;
      resetOdoWhenStopped = false;
    }
  }
}

// L298N fast stop: EN high, both inputs of each bridge HIGH
void brakeMotors() {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, HIGH);
  writePWMLeft(MAX_PWM);
  writePWMRight(MAX_PWM);
  outputLeft = 0;
  outputRight = 0;
}

void startBraking() {
  braking = true;
  brakeStartMs = millis();
  brakeMotors();
}

// =====================================================
// STOP MOTOR
// =====================================================
void stopMotors() {

  if (testMode != TEST_NONE) resetOdoWhenStopped = true;

  motorRunning = false;
  testMode = TEST_NONE;
  pendingStart = false;

  currentPwm = 0;
  correction = 0;
  integral = 0;

  if (!wheelsQuietFor(STOPPED_US)) {
    startBraking();
  } else {
    braking = false;
    setMotor(0, 0);
  }
}

// =====================================================
// START MOTOR
// =====================================================
void beginRun(bool forward, TestMode mode) {

  braking = false;
  pendingStart = false;

  uint32_t cL, cR, tL, tR;
  readEncoders(cL, cR, tL, tR);

  // For the "pulses since start" display
  startCountLeft = cL;
  startCountRight = cR;

  // A motor test turns the car on purpose: don't let it count as heading
  if (mode != TEST_NONE) {
    odoLeft = 0;
    odoRight = 0;
    resetOdoWhenStopped = false;
  }

  // Start from the balance learned for this direction (motors differ
  // a lot between forward and reverse), not from zero
  integral = (mode == TEST_NONE) ? learnedTrim[forward ? 0 : 1] : 0;
  correction = 0;
  errHistValid = false;
  if (!motorRunning) currentPwm = 0;   // ramp (jumps straight to START_PWM)

  driveForward = forward;
  motionDir = forward ? 1 : -1;
  testMode = mode;
  sensorFault = false;
  testStartMs = millis();

  setMotorDirectionLeft(forward);
  setMotorDirectionRight(forward);

  motorRunning = true;
}

void startMotors(bool forward, TestMode mode = TEST_NONE) {

  int dir = forward ? 1 : -1;

  // Already doing exactly this
  if (motorRunning && motionDir == dir && testMode == mode) return;

  // Wheels still turning the other way: brake to a stop first,
  // synchronizeMotors() starts the new run once they have stopped
  if (motionDir != 0 && motionDir != dir && !wheelsQuietFor(STOPPED_US)) {
    motorRunning = false;
    testMode = TEST_NONE;
    currentPwm = 0;
    correction = 0;
    integral = 0;
    pendingStart = true;
    pendingForward = forward;
    pendingMode = mode;
    startBraking();
    return;
  }

  beginRun(forward, mode);
}

// =====================================================
// RPM CALCULATION (edge-to-edge timing, display only)
//
// Uses the time between the last pulse of the previous window and the
// last pulse of this window, so the result is not quantized to
// 1 pulse per window (which was 10 RPM per step before).
// =====================================================
float computeRpm(uint32_t count, uint32_t edgeUs,
                 uint32_t &prevCount, uint32_t &prevEdgeUs,
                 float lastRpm, uint32_t nowUs) {

  uint32_t pulses = count - prevCount;
  float rpm = lastRpm;

  if (pulses > 0 && prevEdgeUs != 0 && edgeUs != prevEdgeUs) {
    rpm = (pulses * 60000000.0f) / (PPR * (float)(edgeUs - prevEdgeUs));
  }
  else if (pulses == 0) {
    uint32_t sinceEdge = nowUs - edgeUs;

    if (edgeUs == 0 || sinceEdge > STALL_TIMEOUT_US) {
      rpm = 0;
    } else {
      // Slowing down: speed can be at most one pulse per "sinceEdge"
      float upper = 60000000.0f / (PPR * (float)sinceEdge);
      if (upper < rpm) rpm = upper;
    }
  }

  if (pulses > 0) {
    prevCount = count;
    prevEdgeUs = edgeUs;
  }

  return rpm;
}

void calculateRPM() {

  static unsigned long previousMillis = 0;
  static uint32_t prevCountL = 0, prevCountR = 0;
  static uint32_t prevEdgeL = 0, prevEdgeR = 0;

  unsigned long now = millis();

  if (now - previousMillis < RPM_INTERVAL_MS) return;
  previousMillis = now;

  uint32_t cL, cR, tL, tR;
  readEncoders(cL, cR, tL, tR);

  uint32_t nowUs = micros();

  rpmLeft  = computeRpm(cL, tL, prevCountL, prevEdgeL, rpmLeft,  nowUs);
  rpmRight = computeRpm(cR, tR, prevCountR, prevEdgeR, rpmRight, nowUs);

  filteredRpmLeft  = FILTER_ALPHA * rpmLeft  + (1.0 - FILTER_ALPHA) * filteredRpmLeft;
  filteredRpmRight = FILTER_ALPHA * rpmRight + (1.0 - FILTER_ALPHA) * filteredRpmRight;

  if (rpmLeft == 0)  filteredRpmLeft = 0;
  if (rpmRight == 0) filteredRpmRight = 0;
}

// =====================================================
// SPEED SYNCHRONIZATION
// =====================================================
void synchronizeMotors() {

  updateOdometry();

  if (braking) {
    if (wheelsQuietFor(STOPPED_US) || millis() - brakeStartMs >= BRAKE_MAX_MS) {
      braking = false;
      setMotor(0, 0);
      if (pendingStart) beginRun(pendingForward, pendingMode);
    }
    return;
  }

  if (!motorRunning) return;

  // Ramp toward basePwm in both directions, skipping the dead zone
  if (currentPwm < START_PWM && basePwm >= START_PWM) {
    currentPwm = START_PWM;
  } else if (currentPwm < basePwm) {
    currentPwm = min(currentPwm + RAMP_STEP, basePwm);
  } else if (currentPwm > basePwm) {
    currentPwm = max(currentPwm - RAMP_STEP, basePwm);
  }

  if (currentPwm == 0) {
    setMotor(0, 0);
    return;
  }

  // Positive = left wheel is ahead in the direction of travel.
  // Uses the signed odometry, so a heading error left over from the
  // previous run (e.g. FORWARD) is corrected by the next (BACKWARD).
  posError = motionDir * (odoLeft - odoRight);

  // Single-motor test: no sync, auto stop
  if (testMode != TEST_NONE) {
    if (currentPwm != basePwm) testStartMs = millis();   // still ramping
    if (millis() - testStartMs >= TEST_DURATION_MS) {
      stopMotors();
      return;
    }
    correction = 0;
    setMotor(testMode == TEST_LEFT ? currentPwm : 0,
             testMode == TEST_RIGHT ? currentPwm : 0);
    return;
  }

  if (labs(posError) > FAULT_PULSES) sensorFault = true;

  // Sync disabled or encoder fault: both motors get the same PWM (open loop)
  if (!syncEnabled || sensorFault) {
    correction = 0;
    integral = learnedTrim[motionDir > 0 ? 0 : 1];
    errHistValid = false;
    setMotor(currentPwm, currentPwm);
    return;
  }

  const float dt = CONTROL_INTERVAL_MS / 1000.0;

  integral += KI * posError * dt;
  integral = constrain(integral, (float)-MAX_CORRECTION, (float)MAX_CORRECTION);
  learnedTrim[motionDir > 0 ? 0 : 1] = integral;

  if (!errHistValid) {
    for (int i = 0; i < D_WINDOW; i++) errHistory[i] = posError;
    errHistValid = true;
  }
  // errHistory[errHistIdx] is the oldest value (D_WINDOW ticks ago)
  float errRate = (posError - errHistory[errHistIdx]) / (D_WINDOW * dt);
  errHistory[errHistIdx] = posError;
  errHistIdx = (errHistIdx + 1) % D_WINDOW;

  float c = KP * posError + integral + KD * errRate;
  correction = (int)constrain(c, (float)-MAX_CORRECTION, (float)MAX_CORRECTION);

  // Left ahead (correction > 0): slow left, speed up right
  int leftPWM  = currentPwm - correction;
  int rightPWM = currentPwm + correction;

  // Keep the difference intact when one side would saturate
  int over = max(leftPWM, rightPWM) - MAX_PWM;
  if (over > 0) {
    leftPWM -= over;
    rightPWM -= over;
  }

  setMotor(leftPWM, rightPWM);
}

// =====================================================
// WEB PAGE
// =====================================================
const char webpage[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>SpeedSync ESP32</title>

<style>
body {
  font-family: Arial, sans-serif;
  background: #101820;
  color: white;
  text-align: center;
  margin: 0;
  padding: 20px;
}
.container { max-width: 450px; margin: auto; }
.card {
  background: #1b2733;
  padding: 20px;
  border-radius: 15px;
  margin: 15px 0;
}
h1 { color: #00d1b2; }
.rpm { font-size: 35px; font-weight: bold; font-variant-numeric: tabular-nums; }
button {
  border: none;
  padding: 15px 25px;
  margin: 8px;
  border-radius: 10px;
  font-size: 18px;
  font-weight: bold;
  cursor: pointer;
}
.start { background: #00c853; color: black; }
.stop  { background: #ff5252; color: white; }
input[type=range] { width: 100%; }
input[type=number] { width: 70px; font-size: 16px; padding: 4px; }
.value { font-size: 24px; color: #00d1b2; font-variant-numeric: tabular-nums; }
.grid { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; }
.small { color: #b0bec5; font-size: 14px; }
p { margin: 6px 0; }
</style>
</head>

<body>
<div class="container">

<h1>SpeedSync</h1>
<p>ESP32 Dual Motor Synchronization</p>

<div class="card">
  <div class="grid">
    <div>
      <p>LEFT MOTOR</p>
      <div class="rpm" id="rpmL">0</div>
      <p class="small">RPM</p>
      <p class="small"><span id="spdL">0</span> cm/s</p>
    </div>
    <div>
      <p>RIGHT MOTOR</p>
      <div class="rpm" id="rpmR">0</div>
      <p class="small">RPM</p>
      <p class="small"><span id="spdR">0</span> cm/s</p>
    </div>
  </div>
</div>

<div class="card">
  <p>RPM DIFFERENCE (L - R)</p>
  <div class="rpm" id="diff">0</div>
  <p>Status</p>
  <h2 id="status">STOPPED</h2>
  <p id="fault" style="color:#ff5252;display:none">
    ENCODER FAULT: one wheel fell 2+ revolutions behind the other.
    Sync switched off for this run. Check that wheel's LM393 sensor.</p>
</div>

<div class="card">
  <p>Base PWM</p>
  <div class="value" id="pwmValue">-</div>
  <input type="range" min="0" max="255" value="150" id="slider"
         oninput="changePWM(this.value)">
  <p class="small">0 to 255</p>
  <button class="start" onclick="go('/forward')">&#9650; FORWARD</button>
  <button class="start" onclick="go('/backward')">&#9660; BACKWARD</button>
  <br>
  <button class="stop" onclick="go('/stop')">STOP</button>
  <p class="small">Direction: <span id="dir">-</span></p>
  <label><input type="checkbox" id="sync" checked onchange="setSync(this.checked)">
    Speed sync (uncheck to give both motors the same PWM)</label>
</div>

<div class="card">
  <p>Motor test (one motor only, 3 seconds, sync off)</p>
  <button class="start" onclick="go('/test?motor=left')">TEST LEFT</button>
  <button class="start" onclick="go('/test?motor=right')">TEST RIGHT</button>
  <p class="small">Pulses since start: L <span id="sinceL">0</span> / R <span id="sinceR">0</span></p>
  <p class="small">TEST LEFT should spin the LEFT wheel and raise only L.
    TEST RIGHT should spin the RIGHT wheel and raise only R.</p>
</div>

<div class="card">
  <div class="grid">
    <div>
      <p>LEFT PWM</p>
      <div class="value" id="outL">0</div>
    </div>
    <div>
      <p>RIGHT PWM</p>
      <div class="value" id="outR">0</div>
    </div>
  </div>
  <p>Correction</p>
  <div class="value" id="correction">0</div>
  <p class="small">Heading error (pulses, + = left ahead): <span id="posErr">0</span></p>
  <button onclick="go('/resetheading')">RESET HEADING</button>
  <p class="small">Press after placing the car somewhere new.</p>
</div>

<div class="card">
  <p>Encoder totals (since boot)</p>
  <div class="grid">
    <div><p class="small">LEFT</p><div class="value" id="cntL">0</div></div>
    <div><p class="small">RIGHT</p><div class="value" id="cntR">0</div></div>
  </div>
  <p class="small">Check: turn a wheel exactly 1 revolution by hand, its count must rise by 20.</p>
</div>

<div class="card">
  <p>Tuning</p>
  Kp <input type="number" step="0.5" id="kp">
  Ki <input type="number" step="0.5" id="ki">
  Kd <input type="number" step="0.1" id="kd">
  <button onclick="tune()">SET</button>
</div>

</div>

<script>
let sliderInit = false;

function go(url) { fetch(url); }
function setSync(on) { fetch('/sync?on=' + (on ? 1 : 0)); }

function changePWM(value) {
  document.getElementById('pwmValue').innerText = value;
  fetch('/pwm?value=' + value);
}

function tune() {
  const kp = document.getElementById('kp').value;
  const ki = document.getElementById('ki').value;
  const kd = document.getElementById('kd').value;
  fetch('/tune?kp=' + kp + '&ki=' + ki + '&kd=' + kd);
}

function set(id, v) { document.getElementById(id).innerText = v; }

function updateData() {
  fetch('/data')
  .then(r => r.json())
  .then(d => {
    set('rpmL', d.rpmL.toFixed(1));
    set('rpmR', d.rpmR.toFixed(1));
    set('spdL', d.spdL.toFixed(1));
    set('spdR', d.spdR.toFixed(1));
    set('diff', d.diff.toFixed(1));
    set('outL', d.outL);
    set('outR', d.outR);
    set('correction', d.correction);
    set('posErr', d.posErr);
    set('cntL', d.cntL);
    set('cntR', d.cntR);
    set('sinceL', d.sinceL);
    set('sinceR', d.sinceR);
    set('dir', d.fwd ? 'FORWARD' : 'BACKWARD');
    set('status', d.braking ? 'BRAKING'
                : !d.running ? 'STOPPED'
                : d.test ? 'TESTING ' + d.test.toUpperCase()
                : 'RUNNING');
    document.getElementById('sync').checked = d.sync;
    document.getElementById('fault').style.display = d.fault ? 'block' : 'none';

    if (!sliderInit) {
      document.getElementById('slider').value = d.base;
      set('pwmValue', d.base);
      document.getElementById('kp').value = d.kp;
      document.getElementById('ki').value = d.ki;
      document.getElementById('kd').value = d.kd;
      sliderInit = true;
    }
  })
  .catch(e => console.log(e));
}

updateData();
setInterval(updateData, 500);
</script>

</body>
</html>
)rawliteral";

// =====================================================
// WEB SERVER HANDLERS
// =====================================================
void handleRoot() {
  server.send_P(200, "text/html", webpage);
}

void handleForward() {
  startMotors(true);
  server.send(200, "text/plain", "Forward");
}

void handleBackward() {
  startMotors(false);
  server.send(200, "text/plain", "Backward");
}

void handleTest() {
  String m = server.arg("motor");
  if (m == "left")       startMotors(true, TEST_LEFT);
  else if (m == "right") startMotors(true, TEST_RIGHT);
  server.send(200, "text/plain", "Test " + m);
}

void handleResetHeading() {
  odoLeft = 0;
  odoRight = 0;
  posError = 0;
  server.send(200, "text/plain", "Heading reset");
}

void handleSync() {
  if (server.hasArg("on")) syncEnabled = server.arg("on") != "0";
  server.send(200, "text/plain", syncEnabled ? "Sync on" : "Sync off");
}

void handleStop() {
  stopMotors();
  server.send(200, "text/plain", "Motor stopped");
}

void handlePWM() {
  if (server.hasArg("value")) {
    basePwm = constrain(server.arg("value").toInt(), 0, 255);
  }
  server.send(200, "text/plain", "PWM updated");
}

void handleTune() {
  if (server.hasArg("kp")) KP = max(0.0f, server.arg("kp").toFloat());
  if (server.hasArg("ki")) KI = max(0.0f, server.arg("ki").toFloat());
  if (server.hasArg("kd")) KD = max(0.0f, server.arg("kd").toFloat());
  server.send(200, "text/plain", "Tuning updated");
}

void handleData() {

  uint32_t cL, cR, tL, tR;
  readEncoders(cL, cR, tL, tR);

  float difference = filteredRpmLeft - filteredRpmRight;
  float spdL = filteredRpmLeft  * WHEEL_CIRC_CM / 60.0;
  float spdR = filteredRpmRight * WHEEL_CIRC_CM / 60.0;

  String json = "{";
  json += "\"rpmL\":" + String(filteredRpmLeft, 1) + ",";
  json += "\"rpmR\":" + String(filteredRpmRight, 1) + ",";
  json += "\"spdL\":" + String(spdL, 1) + ",";
  json += "\"spdR\":" + String(spdR, 1) + ",";
  json += "\"diff\":" + String(difference, 1) + ",";
  json += "\"outL\":" + String(outputLeft) + ",";
  json += "\"outR\":" + String(outputRight) + ",";
  json += "\"correction\":" + String(correction) + ",";
  json += "\"posErr\":" + String(posError) + ",";
  json += "\"cntL\":" + String(cL) + ",";
  json += "\"cntR\":" + String(cR) + ",";
  json += "\"base\":" + String(basePwm) + ",";
  json += "\"kp\":" + String(KP, 2) + ",";
  json += "\"ki\":" + String(KI, 2) + ",";
  json += "\"kd\":" + String(KD, 2) + ",";
  json += "\"sinceL\":" + String((long)(cL - startCountLeft)) + ",";
  json += "\"sinceR\":" + String((long)(cR - startCountRight)) + ",";
  json += "\"fwd\":" + String(driveForward ? "true" : "false") + ",";
  json += "\"sync\":" + String(syncEnabled ? "true" : "false") + ",";
  json += "\"test\":\"" + String(testMode == TEST_LEFT ? "left"
                               : testMode == TEST_RIGHT ? "right" : "") + "\",";
  json += "\"fault\":" + String(sensorFault ? "true" : "false") + ",";
  json += "\"braking\":" + String(braking ? "true" : "false") + ",";
  json += "\"running\":" + String(motorRunning ? "true" : "false");
  json += "}";

  server.send(200, "application/json", json);
}

// =====================================================
// SETUP
// =====================================================
void setup() {

  Serial.begin(115200);

  // Motor pins
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  // Sensor pins
  pinMode(SENSOR_LEFT, INPUT_PULLUP);
  pinMode(SENSOR_RIGHT, INPUT_PULLUP);

  // PWM
  setupPWM();

  stopMotors();

  // Interrupts
  attachInterrupt(digitalPinToInterrupt(SENSOR_LEFT), countLeftPulse, CHANGE);
  attachInterrupt(digitalPinToInterrupt(SENSOR_RIGHT), countRightPulse, CHANGE);

  // WiFi AP
  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssid, password);

  Serial.println();
  Serial.println("==============================");
  Serial.println("SpeedSync Started");
  Serial.println("==============================");

  Serial.print("WiFi SSID: ");
  Serial.println(ssid);

  Serial.print("IP Address: ");
  Serial.println(WiFi.softAPIP());

  // Web server routes
  server.on("/", handleRoot);
  server.on("/start", handleForward);     // old URL, kept for compatibility
  server.on("/forward", handleForward);
  server.on("/backward", handleBackward);
  server.on("/test", handleTest);
  server.on("/sync", handleSync);
  server.on("/resetheading", handleResetHeading);
  server.on("/stop", handleStop);
  server.on("/pwm", handlePWM);
  server.on("/tune", handleTune);
  server.on("/data", handleData);

  server.begin();

  Serial.println("Web server started");
}

// =====================================================
// MAIN LOOP
// =====================================================
void loop() {

  server.handleClient();

  calculateRPM();

  static unsigned long previousSync = 0;

  if (millis() - previousSync >= CONTROL_INTERVAL_MS) {
    previousSync = millis();
    synchronizeMotors();
  }

  // Debug log over USB serial while stopped: print encoder totals when
  // they change (for the "turn the wheel 1 revolution by hand" check)
  static uint32_t loggedL = 0, loggedR = 0;
  static unsigned long previousIdleLog = 0;

  if (!motorRunning && !braking && millis() - previousIdleLog >= 300) {
    previousIdleLog = millis();

    uint32_t cL, cR, tL, tR;
    readEncoders(cL, cR, tL, tR);

    static uint32_t loggedRawL = 0, loggedRawR = 0;
    uint32_t rawL = rawEdgesLeft, rawR = rawEdgesRight;

    if (cL != loggedL || cR != loggedR || rawL != loggedRawL || rawR != loggedRawR) {
      Serial.printf("IDLE totalL=%lu totalR=%lu  rawEdgesL=%lu rawEdgesR=%lu  pinL=%d pinR=%d\n",
                    (unsigned long)cL, (unsigned long)cR,
                    (unsigned long)rawL, (unsigned long)rawR,
                    digitalRead(SENSOR_LEFT), digitalRead(SENSOR_RIGHT));
      loggedL = cL;
      loggedR = cR;
      loggedRawL = rawL;
      loggedRawR = rawR;
    }
  }

  // Debug log over USB serial while running
  static unsigned long previousLog = 0;

  if ((motorRunning || braking) && millis() - previousLog >= (braking ? 100UL : 500UL)) {
    previousLog = millis();

    uint32_t cL, cR, tL, tR;
    readEncoders(cL, cR, tL, tR);

    Serial.printf("trimF=%5.1f trimB=%5.1f  %s%s%s pwmL=%3d pwmR=%3d  pulsesL=%4ld pulsesR=%4ld  err=%4ld corr=%3d  rpmL=%5.1f rpmR=%5.1f\n",
                  learnedTrim[0], learnedTrim[1],
                  braking ? "BRK" : driveForward ? "FWD" : "BWD",
                  testMode == TEST_LEFT ? " TEST-L" : testMode == TEST_RIGHT ? " TEST-R" : "",
                  sensorFault ? " FAULT" : "",
                  outputLeft, outputRight,
                  (long)(cL - startCountLeft), (long)(cR - startCountRight),
                  posError, correction, filteredRpmLeft, filteredRpmRight);
  }
}
