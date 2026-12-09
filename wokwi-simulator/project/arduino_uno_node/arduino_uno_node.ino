/*
 * Project 4: Water Tank Level and Pump Control Digital Twin
 * Alternative Edge Firmware: Arduino Uno + ESP-01 (AT/Serial JSON Bridge)
 *
 * Pins (Arduino Uno):
 *   - JSN-SR04T Ultrasonic: TRIG = D8, ECHO = D7
 *   - YF-S201 Flow Sensor:  D2 (INT0 hardware interrupt)
 *   - Float Switch Safety:  D4 (Active-HIGH overflow cutoff)
 *   - 12V Pump MOSFET PWM:  D9 (Timer1 PWM 0..255)
 *   - Solenoid Drain Valve: D6
 *   - Safety Alarm LED:     D13
 *   - ESP-01 Wi-Fi Serial:  Hardware UART (115200 baud JSON bridge to ESP-01 MQTT)
 */

#include <Arduino.h>

#define PIN_FLOW_IRQ   2
#define PIN_FLOAT_SW   4
#define PIN_VALVE      6
#define PIN_ECHO       7
#define PIN_TRIG       8
#define PIN_PUMP_PWM   9
#define PIN_ALARM      13

const float SENSOR_MOUNT_CM = 105.0f;
const float SAFETY_MAX_CM   = 92.0f;

volatile unsigned long flowPulses = 0;
void onFlowIrq() { flowPulses++; }

// Control mode: 0 = PID, 1 = ON/OFF
int   mode = 0;
float setpointCm = 60.0f;
float levelFiltCm = 25.0f;
bool  initFilter = false;
float pumpPct = 0.0f;
bool  valveOpen = true;
bool  onOffState = false;

float Kp = 6.5f, Ki = 0.70f, Kd = 2.00f;
float integ = 0.0f, prevErr = 0.0f;
unsigned long lastMs = 0;

float readUltrasonicCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  long dur = pulseIn(PIN_ECHO, HIGH, 25000);
  if (dur <= 0) return levelFiltCm;
  float h = SENSOR_MOUNT_CM - (dur * 0.0343f * 0.5f);
  return constrain(h, 0.0f, 100.0f);
}

void setup() {
  Serial.begin(115200); // Connected to ESP-01 Wi-Fi/MQTT bridge
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_FLOW_IRQ, INPUT_PULLUP);
  pinMode(PIN_FLOAT_SW, INPUT);
  pinMode(PIN_PUMP_PWM, OUTPUT);
  pinMode(PIN_VALVE, OUTPUT);
  pinMode(PIN_ALARM, OUTPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_FLOW_IRQ), onFlowIrq, FALLING);
}

void loop() {
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd == "MODE:PID") { mode = 0; integ = 0; }
    else if (cmd == "MODE:ONOFF") { mode = 1; }
    else if (cmd.startsWith("SP:")) { setpointCm = constrain(cmd.substring(3).toFloat(), 10.0f, 88.0f); }
    else if (cmd.startsWith("VALVE:")) { valveOpen = (cmd.substring(6).toInt() != 0); }
  }

  unsigned long now = millis();
  if (now - lastMs >= 250) {
    float dt = (now - lastMs) / 1000.0f;
    lastMs = now;

    float raw = readUltrasonicCm();
    levelFiltCm = initFilter ? (0.45f * raw + 0.55f * levelFiltCm) : raw;
    initFilter = true;

    bool safety = (digitalRead(PIN_FLOAT_SW) == HIGH) || (levelFiltCm >= SAFETY_MAX_CM);
    float err = setpointCm - levelFiltCm;

    if (safety) {
      pumpPct = 0.0f;
      onOffState = false;
      integ = 0.0f;
    } else if (mode == 0) { // Anti-windup PID
      float deriv = (err - prevErr) / dt;
      float uPre = Kp * err + Ki * integ + Kd * deriv;
      if ((uPre > 0.0f && uPre < 100.0f) || (uPre >= 100.0f && err < 0) || (uPre <= 0.0f && err > 0)) {
        integ = constrain(integ + err * dt, -140.0f, 140.0f);
      }
      pumpPct = constrain(Kp * err + Ki * integ + Kd * deriv, 0.0f, 100.0f);
    } else { // On/Off Hysteresis (+/- 3 cm)
      if (levelFiltCm < setpointCm - 3.0f) onOffState = true;
      else if (levelFiltCm > setpointCm + 3.0f) onOffState = false;
      pumpPct = onOffState ? 100.0f : 0.0f;
    }
    prevErr = err;

    noInterrupts();
    unsigned long p = flowPulses;
    flowPulses = 0;
    interrupts();
    float flowLpm = (p / dt) / 7.5f;

    analogWrite(PIN_PUMP_PWM, (int)(pumpPct * 2.55f));
    digitalWrite(PIN_VALVE, valveOpen ? HIGH : LOW);
    digitalWrite(PIN_ALARM, safety ? HIGH : LOW);

    Serial.print("{\"level_cm\":"); Serial.print(levelFiltCm, 2);
    Serial.print(",\"sp_cm\":"); Serial.print(setpointCm, 1);
    Serial.print(",\"pump_pct\":"); Serial.print(pumpPct, 1);
    Serial.print(",\"flow_lpm\":"); Serial.print(flowLpm, 2);
    Serial.print(",\"safety\":"); Serial.print(safety ? 1 : 0);
    Serial.println("}");
  }
}
