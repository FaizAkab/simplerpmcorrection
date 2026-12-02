
#include <WiFi.h>
#include <WebServer.h>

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
// =====================================================
const int SENSOR_LEFT  = 19;
const int SENSOR_RIGHT = 13;

// =====================================================
// SENSOR CONFIGURATION
// =====================================================
const int PPR = 20;

// Interval pengukuran RPM
const unsigned long INTERVAL_MS = 300;

// Debounce sensor
const unsigned long DEBOUNCE_US = 500;

// =====================================================
// MOTOR CONFIGURATION
// =====================================================
int basePwm = 150;

const int MIN_PWM = 0;
const int MAX_PWM = 255;

// Kecepatan perubahan PWM awal
const int RAMP_STEP = 5;

// =====================================================
// SPEED SYNCHRONIZATION
// =====================================================
const float RPM_TOLERANCE = 8.0;

// Seberapa besar koreksi PWM terhadap selisih RPM
const float CORRECTION_GAIN = 0.8;

// Batas koreksi PWM
const int MAX_CORRECTION = 35;

// Perubahan koreksi maksimal setiap interval
const int CORRECTION_STEP = 3;

// =====================================================
// MOTOR DIRECTION
// =====================================================
bool INVERT_LEFT = false;
bool INVERT_RIGHT = false;

// =====================================================
// PWM CONFIGURATION
// =====================================================
const int PWM_FREQ = 20000;
const int PWM_RESOLUTION = 8;

#if ESP_ARDUINO_VERSION_MAJOR < 3
const int PWM_CHANNEL_LEFT = 0;
const int PWM_CHANNEL_RIGHT = 1;
#endif

// =====================================================
// RPM VARIABLES
// =====================================================
volatile unsigned long pulseLeft = 0;
volatile unsigned long pulseRight = 0;

volatile unsigned long lastPulseLeft = 0;
volatile unsigned long lastPulseRight = 0;

float rpmLeft = 0;
float rpmRight = 0;

float filteredRpmLeft = 0;
float filteredRpmRight = 0;

const float FILTER_ALPHA = 0.4;

// =====================================================
// MOTOR CONTROL VARIABLES
// =====================================================
bool motorRunning = false;

int currentPwm = 0;

int correction = 0;

int outputLeft = 0;
int outputRight = 0;

// =====================================================
// SENSOR INTERRUPTS
// =====================================================
void IRAM_ATTR countLeftPulse() {
  unsigned long now = micros();

  if (now - lastPulseLeft >= DEBOUNCE_US) {
    pulseLeft++;
    lastPulseLeft = now;
  }
}

void IRAM_ATTR countRightPulse() {
  unsigned long now = micros();

  if (now - lastPulseRight >= DEBOUNCE_US) {
    pulseRight++;
    lastPulseRight = now;
  }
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

  if (INVERT_LEFT) {
    forward = !forward;
  }

  digitalWrite(IN1, forward ? HIGH : LOW);
  digitalWrite(IN2, forward ? LOW : HIGH);
}

void setMotorDirectionRight(bool forward) {

  if (INVERT_RIGHT) {
    forward = !forward;
  }

  digitalWrite(IN3, forward ? HIGH : LOW);
  digitalWrite(IN4, forward ? LOW : HIGH);
}

// =====================================================
// MOTOR OUTPUT
// =====================================================
void setMotor(int leftPWM, int rightPWM) {

  leftPWM = constrain(leftPWM, 0, 255);
  rightPWM = constrain(rightPWM, 0, 255);

  setMotorDirectionLeft(true);
  setMotorDirectionRight(true);

  writePWMLeft(leftPWM);
  writePWMRight(rightPWM);

  outputLeft = leftPWM;
  outputRight = rightPWM;
}

// =====================================================
// STOP MOTOR
// =====================================================
void stopMotors() {

  motorRunning = false;

  currentPwm = 0;
  correction = 0;

  outputLeft = 0;
  outputRight = 0;

  writePWMLeft(0);
  writePWMRight(0);
}

// =====================================================
// START MOTOR
// =====================================================
void startMotors() {

  motorRunning = true;

  currentPwm = 0;
  correction = 0;

  filteredRpmLeft = 0;
  filteredRpmRight = 0;

  pulseLeft = 0;
  pulseRight = 0;

  setMotor(0, 0);
}

// =====================================================
// RPM CALCULATION
// =====================================================
void calculateRPM() {

  static unsigned long previousMillis = 0;

  unsigned long now = millis();

  if (now - previousMillis < INTERVAL_MS) {
    return;
  }

  unsigned long elapsed = now - previousMillis;
  previousMillis = now;

  unsigned long leftCount;
  unsigned long rightCount;

  noInterrupts();

  leftCount = pulseLeft;
  rightCount = pulseRight;

  pulseLeft = 0;
  pulseRight = 0;

  interrupts();

  rpmLeft = (leftCount * 60000.0) / (PPR * elapsed);
  rpmRight = (rightCount * 60000.0) / (PPR * elapsed);

  // Exponential Moving Average
  filteredRpmLeft =
    FILTER_ALPHA * rpmLeft +
    (1.0 - FILTER_ALPHA) * filteredRpmLeft;

  filteredRpmRight =
    FILTER_ALPHA * rpmRight +
    (1.0 - FILTER_ALPHA) * filteredRpmRight;

  if (!motorRunning) {
    filteredRpmLeft = 0;
    filteredRpmRight = 0;
  }
}

// =====================================================
// SPEED SYNCHRONIZATION
// =====================================================
void synchronizeMotors() {

  if (!motorRunning) {
    stopMotors();
    return;
  }

  // Ramp-up PWM
  if (currentPwm < basePwm) {
    currentPwm += RAMP_STEP;

    if (currentPwm > basePwm) {
      currentPwm = basePwm;
    }
  }

  float error = filteredRpmLeft - filteredRpmRight;

  int targetCorrection = 0;

  // Left motor faster
  if (error > RPM_TOLERANCE) {

    targetCorrection = (int)(error * CORRECTION_GAIN);

  }

  // Right motor faster
  else if (error < -RPM_TOLERANCE) {

    targetCorrection = (int)(error * CORRECTION_GAIN);

  }

  targetCorrection = constrain(
    targetCorrection,
    -MAX_CORRECTION,
    MAX_CORRECTION
  );

  // Gradual correction
  if (correction < targetCorrection) {

    correction += CORRECTION_STEP;

    if (correction > targetCorrection) {
      correction = targetCorrection;
    }

  }
  else if (correction > targetCorrection) {

    correction -= CORRECTION_STEP;

    if (correction < targetCorrection) {
      correction = targetCorrection;
    }

  }

  // Left faster: reduce left PWM, increase right PWM
  int leftPWM = currentPwm - correction;
  int rightPWM = currentPwm + correction;

  leftPWM = constrain(leftPWM, MIN_PWM, MAX_PWM);
  rightPWM = constrain(rightPWM, MIN_PWM, MAX_PWM);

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

.container {
  max-width: 450px;
  margin: auto;
}

.card {
  background: #1b2733;
  padding: 20px;
  border-radius: 15px;
  margin: 15px 0;
}

h1 {
  color: #00d1b2;
}

.rpm {
  font-size: 35px;
  font-weight: bold;
}

button {
  border: none;
  padding: 15px 25px;
  margin: 8px;
  border-radius: 10px;
  font-size: 18px;
  font-weight: bold;
  cursor: pointer;
}

.start {
  background: #00c853;
  color: black;
}

.stop {
  background: #ff5252;
  color: white;
}

input[type=range] {
  width: 100%;
}

.value {
  font-size: 24px;
  color: #00d1b2;
}

.grid {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 10px;
}

.small {
  color: #b0bec5;
  font-size: 14px;
}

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
</div>

<div>
<p>RIGHT MOTOR</p>
<div class="rpm" id="rpmR">0</div>
<p class="small">RPM</p>
</div>

</div>

<div class="card">

<p>RPM DIFFERENCE</p>
<div class="rpm" id="diff">0</div>

<p>Status</p>
<h2 id="status">STOPPED</h2>

</div>

<div class="card">

<p>Base PWM</p>
<div class="value" id="pwmValue">150</div>

<input
type="range"
min="0"
max="255"
value="150"
id="slider"
oninput="changePWM(this.value)"
>

<p class="small">0 to 255</p>

<button class="start" onclick="startMotor()">START</button>
<button class="stop" onclick="stopMotor()">STOP</button>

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

<div class="card">

<p>Correction</p>
<div class="value" id="correction">0</div>

</div>

</div>

<script>

function startMotor() {
  fetch('/start');
}

function stopMotor() {
  fetch('/stop');
}

function changePWM(value) {
  document.getElementById('pwmValue').innerText = value;
  fetch('/pwm?value=' + value);
}

function updateData() {

  fetch('/data')
  .then(response => response.json())
  .then(data => {

    document.getElementById('rpmL').innerText =
      data.rpmL.toFixed(1);

    document.getElementById('rpmR').innerText =
      data.rpmR.toFixed(1);

    document.getElementById('diff').innerText =
      data.diff.toFixed(1);

    document.getElementById('outL').innerText =
      data.outL;

    document.getElementById('outR').innerText =
      data.outR;

    document.getElementById('correction').innerText =
      data.correction;

    document.getElementById('status').innerText =
      data.running ? 'RUNNING' : 'STOPPED';

  })
  .catch(error => console.log(error));

}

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

void handleStart() {
  startMotors();

  server.send(200, "text/plain", "Motor started");
}

void handleStop() {
  stopMotors();

  server.send(200, "text/plain", "Motor stopped");
}

void handlePWM() {

  if (server.hasArg("value")) {

    basePwm = server.arg("value").toInt();
    basePwm = constrain(basePwm, 0, 255);

  }

  server.send(200, "text/plain", "PWM updated");
}

void handleData() {

  float difference = filteredRpmLeft - filteredRpmRight;

  String json = "{";

  json += "\"rpmL\":" + String(filteredRpmLeft, 1) + ",";
  json += "\"rpmR\":" + String(filteredRpmRight, 1) + ",";
  json += "\"diff\":" + String(difference, 1) + ",";
  json += "\"outL\":" + String(outputLeft) + ",";
  json += "\"outR\":" + String(outputRight) + ",";
  json += "\"correction\":" + String(correction) + ",";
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
  attachInterrupt(
    digitalPinToInterrupt(SENSOR_LEFT),
    countLeftPulse,
    RISING
  );

  attachInterrupt(
    digitalPinToInterrupt(SENSOR_RIGHT),
    countRightPulse,
    RISING
  );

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
  server.on("/start", handleStart);
  server.on("/stop", handleStop);
  server.on("/pwm", handlePWM);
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

  if (millis() - previousSync >= INTERVAL_MS) {

    previousSync = millis();

    synchronizeMotors();

  }

}
