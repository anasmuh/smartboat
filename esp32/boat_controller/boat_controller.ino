/*
  SmartBoat - ESP32 controller (low-level "spinal cord")
  -------------------------------------------------------
  The Raspberry Pi does the thinking (camera AI, GPS, dashboard) and
  talks to this board over the USB cable (Serial, 115200 baud).

  Commands received from the Pi (one per line, e.g. "F\n"):
    F  forward        B  backward
    L  pivot left     R  pivot right
    S  stop
    V<0-255>   set speed, e.g. V200
    C1 / C0    collector motor on / off

  Sent to the Pi twice a second:
    T,<bin_percent>      e.g. "T,73"   (-1 = sensor not reading)

  SAFETY: if no command arrives for 1 second (Pi crashed, cable
  unplugged, WiFi dropped) everything stops automatically.

  Board: ESP32 Dev Module. Works with ESP32 Arduino core 2.x and 3.x.
*/

#include <Arduino.h>

// ---------- L298N pins (avoid ESP32 boot-strapping pins) ----------
const int ENA = 25;   // left thruster speed (PWM)
const int IN1 = 26;
const int IN2 = 27;
const int ENB = 32;   // right thruster speed (PWM)
const int IN3 = 33;
const int IN4 = 14;

// ---------- Trash-bin level sensor (HC-SR04 pointing down from the lid) ----------
const int TRIG_PIN = 18;
const int ECHO_PIN = 19;  // ECHO is 5V: use a 1k/2k divider before this pin!
const float BIN_EMPTY_CM = 10.0;   // sensor to empty bin floor
const float BIN_FULL_CM  = 4.0;    // sensor to trash when full

// ---------- Collector motor (logic-level MOSFET gate, flyback diode on motor) ----------
const int COLLECTOR_PIN = 23;

// ---------- Timing ----------
const unsigned long FAILSAFE_MS  = 1000;
const unsigned long TELEMETRY_MS = 500;
const int PWM_FREQ = 1000;
const int PWM_BITS = 8;

int speedVal = 200;
unsigned long lastCmdMs = 0;
unsigned long lastTelemMs = 0;
String lineBuf;

// ---------- PWM helpers (work on both core 2.x and 3.x) ----------
void pwmInit() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(ENA, PWM_FREQ, PWM_BITS);
  ledcAttach(ENB, PWM_FREQ, PWM_BITS);
#else
  ledcSetup(0, PWM_FREQ, PWM_BITS); ledcAttachPin(ENA, 0);
  ledcSetup(1, PWM_FREQ, PWM_BITS); ledcAttachPin(ENB, 1);
#endif
}

void pwmWrite(int pin, int duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  ledcWrite(pin == ENA ? 0 : 1, duty);
#endif
}

// ---------- Motors ----------
void setRight(bool fwd, int pwm) {
  digitalWrite(IN1, fwd ? HIGH : LOW);
  digitalWrite(IN2, fwd ? LOW : HIGH);
  pwmWrite(ENA, pwm);
}

void setLeft(bool fwd, int pwm) {
  digitalWrite(IN3, fwd ? HIGH : LOW);
  digitalWrite(IN4, fwd ? LOW : HIGH);
  pwmWrite(ENB, pwm);
}

void stopMotors() {
  pwmWrite(ENA, 0);
  pwmWrite(ENB, 0);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
}

// ---------- Bin level ----------
float readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long dur = pulseIn(ECHO_PIN, HIGH, 30000UL);  // 30 ms timeout
  if (dur == 0) return -1;
  return dur * 0.0343f / 2.0f;
}

int readBinPercent() {
  float sum = 0;
  int n = 0;
  for (int i = 0; i < 5; i++) {         // average 5 readings: water/trash sloshes
    float d = readDistanceCm();
    if (d > 0) { sum += d; n++; }
    delay(8);
  }
  if (n == 0) return -1;
  float d = sum / n;
  float pct = (BIN_EMPTY_CM - d) / (BIN_EMPTY_CM - BIN_FULL_CM) * 100.0f;
  return (int)constrain(pct, 0, 100);
}

// ---------- Command parser ----------
void handleLine(String s) {
  s.trim();
  if (s.length() == 0) return;
  lastCmdMs = millis();

  switch (s[0]) {
    case 'F': setLeft(true,  speedVal); setRight(true,  speedVal); break;
    case 'B': setLeft(false, speedVal); setRight(false, speedVal); break;
    case 'L': setLeft(false, speedVal); setRight(true,  speedVal); break;
    case 'R': setLeft(true,  speedVal); setRight(false, speedVal); break;
    case 'S': stopMotors(); break;
    case 'V': speedVal = constrain(s.substring(1).toInt(), 0, 255); break;
    case 'C': digitalWrite(COLLECTOR_PIN, (s.length() > 1 && s[1] == '1') ? HIGH : LOW); break;
    default: break;
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(COLLECTOR_PIN, OUTPUT);
  digitalWrite(COLLECTOR_PIN, LOW);

  pwmInit();
  stopMotors();
  lastCmdMs = millis();
}

void loop() {
  // 1) read commands from the Pi
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n') {
      handleLine(lineBuf);
      lineBuf = "";
    } else if (ch != '\r' && lineBuf.length() < 16) {
      lineBuf += ch;
    }
  }

  // 2) failsafe: no heartbeat from the Pi -> stop everything
  if (millis() - lastCmdMs > FAILSAFE_MS) {
    stopMotors();
    digitalWrite(COLLECTOR_PIN, LOW);
  }

  // 3) report bin level
  if (millis() - lastTelemMs >= TELEMETRY_MS) {
    lastTelemMs = millis();
    Serial.print("T,");
    Serial.println(readBinPercent());
  }
}
