/*
  ESP32 controller for the QR-cube picking robot.

  Hardware
    - 6 servos (arm) via PCA9685 (I2C SDA=21, SCL=22): base, shoulder, elbow, wrist pitch, wrist roll, gripper
    - 1 HC-SR04 ultrasonic sensor (front)
    - 2 DC drive motors through an L298N / TB6612 style driver (EN + IN1/IN2 per side)

  Protocol (USB Serial 115200 baud OR Wi-Fi TCP port 8888, one command per line, '\n' terminated)
    PC -> ESP32
      PING                    -> PONG
      DRIVE <left> <right>    wheel speeds -255..255. Watchdog: wheels stop if no
                              DRIVE arrives for DRIVE_WATCHDOG_MS.
      STOP                    -> OK STOP
      ARM <s0> ... <s5>       servo angles (deg): base shoulder elbow wrist_pitch
                              wrist_roll gripper -> OK ARM, then DONE ARM when reached
      HOME                    -> OK HOME, then DONE ARM
    ESP32 -> PC
      READY                   after boot
      SENS <f> -1 -1 -1       front distance in cm every SENS_PERIOD_MS, -1 = no echo
      EVT BLOCKED_FRONT       local safety stop of the wheels
      ERR <text>

  SAFETY
    - Pins, angles and limits below are starting values. Calibrate them first
      with the arm DISCONNECTED from the servos' mechanical load.
    - Power servos and motors from separate regulated supplies (common GND with
      the ESP32). Never from the ESP32 5V/3V3 pin.
    - HC-SR04 ECHO is 5 V: use a voltage divider (e.g. 1k / 2k) into the ESP32.
    - Fit a physical motor-power cutoff switch. STOP is not an emergency stop.

  Libraries:
    - "ESP32Servo" by Kevin Harrington (Arduino Library Manager) - used for motor PWM.
    - "Adafruit PWM Servo Driver Library" by Adafruit (Arduino Library Manager) - PCA9685.
*/

#include <WiFi.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <ESP32Servo.h>

// ---------------------------------------------------------------- Wi-Fi
// STA mode (WIFI_AP_MODE = false, recommended): ESP32 joins your router or phone
// hotspot so Windows stays connected even if the ESP32 reboots. Check Serial Monitor
// (115200 baud) for the ESP32's IP, then run: python main.py --mode full --host <IP>
// Set WIFI_AP_MODE = true to have the ESP32 create its own Wi-Fi AP (192.168.4.1).
const bool WIFI_AP_MODE = false;
const char *WIFI_SSID = "YOUR_WIFI_NAME";
const char *WIFI_PASS = "YOUR_WIFI_PASSWORD";
const uint16_t TCP_PORT = 8888;

// ---------------------------------------------------------------- pins
// PCA9685 I2C pins & address (channels match SERVO_CONFIG in config/settings.py)
const int PCA_SDA = 21;
const int PCA_SCL = 22;
const uint8_t PCA_ADDR = 0x40;
const int SERVO_CHANNELS[6] = {0, 1, 2, 3, 4, 5};

// Ultrasonic (front only). GPIO 35 is input-only: fine for ECHO.
const int US_TRIG_FRONT = 32;
const int US_ECHO_FRONT = 35;

// Motor driver (L298N: ENA/IN1/IN2 = left, ENB/IN3/IN4 = right)
const int PIN_ENA = 18, PIN_IN1 = 33, PIN_IN2 = 25;
const int PIN_ENB = 23, PIN_IN3 = 26, PIN_IN4 = 27;
const bool INVERT_LEFT = false;   // flip if a wheel turns the wrong way
const bool INVERT_RIGHT = false;

// ---------------------------------------------------------------- tuning
// Servo safety limits (deg) - keep in step with SERVO_CONFIG min/max in settings.py
const int SERVO_MIN[6] = {0, 10, 0, 0, 0, 10};
const int SERVO_MAX[6] = {180, 170, 180, 180, 180, 100};
// Firmware home pose, keep in step with POSE_HOME in settings.py
const int HOME_POSE[6] = {90, 120, 30, 60, 90, 90};

const float SERVO_SPEED_DEG_S = 60.0;     // smooth motion speed
const float MOTOR_RAMP_RATE = 450.0;      // PWM units/sec soft-start (cuts motor startup spike)
const unsigned long DRIVE_WATCHDOG_MS = 1500;
const unsigned long SENS_PERIOD_MS = 100;
const unsigned long US_GAP_MS = 30;       // between pings (avoids echo crosstalk)
const unsigned long US_TIMEOUT_US = 25000; // ~4.3 m max range
const float SAFETY_STOP_CM = 12.0;        // local reflex, independent of the PC

// ---------------------------------------------------------------- state
Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(PCA_ADDR);
float servoPos[6];
int servoTarget[6];
bool armMoving = false;
unsigned long lastServoUpdate = 0;

ESP32PWM pwmLeft, pwmRight;
int driveLeft = 0, driveRight = 0;        // target wheel speeds (-255..255)
float curLeft = 0, curRight = 0;          // ramped wheel speeds applied to PWM
unsigned long lastDriveCmd = 0;
unsigned long lastMotorUpdate = 0;
unsigned long lastWifiCheck = 0;

float frontCm = -1;
unsigned long lastPing = 0, lastSens = 0;

WiFiServer tcpServer(TCP_PORT);
WiFiClient tcpClient;
bool hadTcpClient = false;

char serialBuf[96];
int serialLen = 0;
char tcpBuf[96];
int tcpLen = 0;

void sendLine(const char *msg) {
  Serial.println(msg);
  if (tcpClient && tcpClient.connected()) {
    tcpClient.println(msg);
  }
}

// ---------------------------------------------------------------- motors
void setMotor(ESP32PWM &pwm, int en, int in1, int in2, int speed, bool invert) {
  if (invert) speed = -speed;
  speed = constrain(speed, -255, 255);
  digitalWrite(in1, speed > 0 ? HIGH : LOW);
  digitalWrite(in2, speed < 0 ? HIGH : LOW);
  pwm.write(abs(speed));
}

void applyDrive(int left, int right) {
  driveLeft = constrain(left, -255, 255);
  driveRight = constrain(right, -255, 255);
}

void updateMotors() {
  unsigned long now = millis();
  float dt = (now - lastMotorUpdate) / 1000.0f;
  if (dt < 0.015f) return;
  lastMotorUpdate = now;

  float maxStep = MOTOR_RAMP_RATE * dt;
  float diffL = driveLeft - curLeft;
  float diffR = driveRight - curRight;
  if (fabs(diffL) > 0.5f || fabs(diffR) > 0.5f) {
    curLeft += constrain(diffL, -maxStep, maxStep);
    curRight += constrain(diffR, -maxStep, maxStep);
    setMotor(pwmLeft, PIN_ENA, PIN_IN1, PIN_IN2, (int)round(curLeft), INVERT_LEFT);
    setMotor(pwmRight, PIN_ENB, PIN_IN3, PIN_IN4, (int)round(curRight), INVERT_RIGHT);
  }
}

void stopDrive() {
  driveLeft = 0;
  driveRight = 0;
  curLeft = 0;
  curRight = 0;
  setMotor(pwmLeft, PIN_ENA, PIN_IN1, PIN_IN2, 0, INVERT_LEFT);
  setMotor(pwmRight, PIN_ENB, PIN_IN3, PIN_IN4, 0, INVERT_RIGHT);
}

// ---------------------------------------------------------------- servos
void writeServoDeg(int idx, float deg) {
  deg = constrain(deg, 0.0f, 180.0f);
  int us = (int)round(500.0f + (deg / 180.0f) * (2400.0f - 500.0f));
  pca.writeMicroseconds(SERVO_CHANNELS[idx], us);
}

void setArmTarget(const int angles[6]) {
  for (int i = 0; i < 6; i++) {
    servoTarget[i] = constrain(angles[i], SERVO_MIN[i], SERVO_MAX[i]);
  }
  armMoving = true;
}

void updateServos() {
  unsigned long now = millis();
  float dt = (now - lastServoUpdate) / 1000.0;
  if (dt < 0.015) return;
  lastServoUpdate = now;

  float maxStep = SERVO_SPEED_DEG_S * dt;
  bool allThere = true;
  for (int i = 0; i < 6; i++) {
    float diff = servoTarget[i] - servoPos[i];
    if (fabs(diff) > 0.01) {
      servoPos[i] += constrain(diff, -maxStep, maxStep);
      writeServoDeg(i, servoPos[i]);
      if (fabs(servoTarget[i] - servoPos[i]) > 0.01) allThere = false;
    }
  }
  if (armMoving && allThere) {
    armMoving = false;
    sendLine("DONE ARM");
  }
}

// ---------------------------------------------------------------- ultrasonic
float readFrontUltrasonic() {
  digitalWrite(US_TRIG_FRONT, LOW);
  delayMicroseconds(2);
  digitalWrite(US_TRIG_FRONT, HIGH);
  delayMicroseconds(10);
  digitalWrite(US_TRIG_FRONT, LOW);
  unsigned long us = pulseIn(US_ECHO_FRONT, HIGH, US_TIMEOUT_US);
  if (us == 0) return -1;
  return us / 58.0;  // round trip at ~343 m/s
}

void updateUltrasonic() {
  unsigned long now = millis();
  if (now - lastPing >= US_GAP_MS) {
    lastPing = now;
    frontCm = readFrontUltrasonic();
  }
  if (now - lastSens >= SENS_PERIOD_MS) {
    lastSens = now;
    char msg[40];
    snprintf(msg, sizeof(msg), "SENS %.0f -1 -1 -1", frontCm);
    sendLine(msg);
  }
}

// ---------------------------------------------------------------- safety
void safetyChecks() {
  // Watchdog: the PC must keep sending DRIVE while the wheels move.
  if ((driveLeft != 0 || driveRight != 0) && millis() - lastDriveCmd > DRIVE_WATCHDOG_MS) {
    stopDrive();
    sendLine("EVT WATCHDOG_STOP");
  }
  bool forward = driveLeft > 0 && driveRight > 0;
  if (forward && frontCm > 0 && frontCm < SAFETY_STOP_CM) {
    stopDrive();
    sendLine("EVT BLOCKED_FRONT");
  }
}

// ---------------------------------------------------------------- commands
void handleLine(char *line) {
  int a[6], l, r;
  if (strcmp(line, "PING") == 0) {
    sendLine("PONG");
  } else if (sscanf(line, "DRIVE %d %d", &l, &r) == 2) {
    lastDriveCmd = millis();
    if (armMoving) { stopDrive(); return; }   // never drive while the arm moves
    applyDrive(l, r);
  } else if (strcmp(line, "STOP") == 0) {
    stopDrive();
    sendLine("OK STOP");
  } else if (sscanf(line, "ARM %d %d %d %d %d %d", &a[0], &a[1], &a[2], &a[3], &a[4], &a[5]) == 6) {
    stopDrive();
    setArmTarget(a);
    sendLine("OK ARM");
  } else if (strcmp(line, "HOME") == 0) {
    stopDrive();
    setArmTarget(HOME_POSE);
    sendLine("OK HOME");
  } else if (line[0] != '\0') {
    char msg[128];
    snprintf(msg, sizeof(msg), "ERR UNKNOWN_COMMAND %s", line);
    sendLine(msg);
  }
}

void readStream(Stream &stream, char *buf, int &len) {
  while (stream.available()) {
    char c = (char)stream.read();
    if (c == '\n') {
      buf[len] = '\0';
      handleLine(buf);
      len = 0;
    } else if (c != '\r') {
      if (len < 95) {
        buf[len++] = c;
      } else {
        len = 0;
        sendLine("ERR LINE_TOO_LONG");
      }
    }
  }
}

void updateWifiClient() {
  if (!WIFI_AP_MODE && WiFi.status() != WL_CONNECTED) {
    unsigned long now = millis();
    if (now - lastWifiCheck >= 5000) {
      lastWifiCheck = now;
      Serial.println("EVT WIFI_RECONNECTING");
      WiFi.reconnect();
    }
  }
  if (tcpServer.hasClient()) {
    WiFiClient incoming = tcpServer.available();
    if (incoming) {
      if (tcpClient && tcpClient.connected()) tcpClient.stop();
      tcpClient = incoming;
      tcpClient.setNoDelay(true);
      tcpLen = 0;
      hadTcpClient = true;
      Serial.println("EVT WIFI_CLIENT_CONNECTED");
      tcpClient.println("READY");
    }
  }
  if (hadTcpClient && (!tcpClient || !tcpClient.connected())) {
    hadTcpClient = false;
    stopDrive();
    Serial.println("EVT WIFI_CLIENT_DISCONNECTED");
  }
  if (tcpClient && tcpClient.connected()) {
    readStream(tcpClient, tcpBuf, tcpLen);
  }
}

// ---------------------------------------------------------------- setup / loop
void setup() {
  Serial.begin(115200);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  Wire.begin(PCA_SDA, PCA_SCL);
  pca.begin();
  pca.setOscillatorFrequency(27000000);
  pca.setPWMFreq(50);

  for (int i = 0; i < 6; i++) {
    servoPos[i] = HOME_POSE[i];
    servoTarget[i] = HOME_POSE[i];
    writeServoDeg(i, HOME_POSE[i]);
  }

  int dirPins[4] = {PIN_IN1, PIN_IN2, PIN_IN3, PIN_IN4};
  for (int p : dirPins) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  pwmLeft.attachPin(PIN_ENA, 20000, 8);
  pwmRight.attachPin(PIN_ENB, 20000, 8);
  stopDrive();

  pinMode(US_TRIG_FRONT, OUTPUT);
  digitalWrite(US_TRIG_FRONT, LOW);
  pinMode(US_ECHO_FRONT, INPUT);

  WiFi.persistent(false);
  WiFi.setSleep(false);
  if (WIFI_AP_MODE) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(WIFI_SSID, WIFI_PASS);
    Serial.printf("WIFI AP '%s' IP %s:%u\n", WIFI_SSID, WiFi.softAPIP().toString().c_str(), TCP_PORT);
  } else {
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    unsigned long t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
      delay(250);
    }
    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("WIFI STA IP %s:%u\n", WiFi.localIP().toString().c_str(), TCP_PORT);
    } else {
      Serial.println("WIFI STA connecting in background...");
    }
  }
  tcpServer.begin();
  tcpServer.setNoDelay(true);

  lastMotorUpdate = millis();
  lastServoUpdate = millis();
  Serial.println("READY");
}

void loop() {
  readStream(Serial, serialBuf, serialLen);
  updateWifiClient();
  updateUltrasonic();
  safetyChecks();
  updateMotors();
  updateServos();
}
