/*
 * Project 4: Water Tank Level and Pump Control Digital Twin
 * Edge Node Firmware (ESP32)
 *
 * Sensors:
 *   - JSN-SR04T / HC-SR04 Ultrasonic Sensor (TRIG: GPIO 5, ECHO: GPIO 18)
 *   - YF-S201 Flow Sensor Pulse Interrupt (GPIO 19) + Analog Trim/Sim (GPIO 34)
 *   - High-Level Float Switch Safety Interlock (GPIO 23)
 * Actuators & Display:
 *   - 12V Submersible Pump via MOSFET/L298N PWM (GPIO 25)
 *   - Solenoid Outflow Valve (GPIO 26)
 *   - Safety Cutoff Alarm Indicator (GPIO 27)
 *   - SSD1306 128x64 I2C OLED Local Display (SDA: GPIO 21, SCL: GPIO 22)
 * Communication:
 *   - Wi-Fi ("Wokwi-GUEST") + MQTT (PubSubClient) + JSON Serial Telemetry
 */

#include <WiFi.h>
#include <PubSubClient.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ---------------- Pin Definitions ----------------
#define PIN_TRIG         5
#define PIN_ECHO         18
#define PIN_FLOW_PULSE   19
#define PIN_FLOW_ANALOG  34
#define PIN_FLOAT_SW     23
#define PIN_PUMP_PWM     25
#define PIN_VALVE        26
#define PIN_ALARM        27

// ---------------- Tank Geometry ------------------
const float SENSOR_MOUNT_CM = 105.0f; // Sensor mounted 5 cm above 100 cm max water mark
const float TANK_MAX_CM     = 100.0f;
const float SAFETY_MAX_CM   = 92.0f;  // Local overflow safety cutoff

// ---------------- Network & MQTT -----------------
const char* WIFI_SSID       = "Wokwi-GUEST";
const char* WIFI_PASS       = "";
const char* MQTT_BROKER     = "broker.emqx.io";
const int   MQTT_PORT       = 1883;
const char* TOPIC_TELEMETRY = "dt_watertank_p4_33b7/edge/telemetry";
const char* TOPIC_CMD       = "dt_watertank_p4_33b7/edge/cmd";

// ---------------- Control State ------------------
enum ControlMode { MODE_PID = 0, MODE_ONOFF = 1, MODE_MANUAL = 2 };
ControlMode ctrlMode = MODE_PID;

float setpointCm   = 60.0f;
float levelRawCm   = 30.0f;
float levelFiltCm  = 30.0f;
bool  filterInit   = false;
float pumpDutyPct  = 0.0f;   // 0..100 %
bool  valveOpen    = true;
bool  safetyTripped = false;
float flowLpm      = 0.0f;

// PID parameters
float Kp = 5.5f;
float Ki = 1.10f;
float Kd = 0.90f;
float integralErr = 0.0f;
float prevErr     = 0.0f;

// On/Off hysteresis band (+/- cm)
float hystBandCm  = 3.0f;
bool  onOffState  = false;

// YF-S201 pulse counter (F = 7.5 * Q_L/min)
volatile unsigned long flowPulseCount = 0;

void IRAM_ATTR onFlowPulse() {
  flowPulseCount++;
}

// Peripherals
Adafruit_SSD1306 display(128, 64, &Wire, -1);
bool oledReady = false;
WiFiClient espClient;
PubSubClient mqtt(espClient);

unsigned long lastSampleMs = 0;
unsigned long lastMqttTryMs = 0;

// ---------------- Sensor Reading -----------------
float readUltrasonicLevelCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);

  long durationUs = pulseIn(PIN_ECHO, HIGH, 25000);
  if (durationUs <= 0) {
    return levelFiltCm; // fallback on timeout
  }
  float distanceCm = (durationUs * 0.0343f) * 0.5f;
  float h = SENSOR_MOUNT_CM - distanceCm;
  if (h < 0.0f) h = 0.0f;
  if (h > TANK_MAX_CM) h = TANK_MAX_CM;
  return h;
}

// ---------------- Command Parser -----------------
void applyCommand(const String& cmd) {
  if (cmd.startsWith("MODE:")) {
    String m = cmd.substring(5);
    m.trim();
    if (m.equalsIgnoreCase("PID")) { ctrlMode = MODE_PID; integralErr = 0; }
    else if (m.equalsIgnoreCase("ONOFF")) { ctrlMode = MODE_ONOFF; }
    else if (m.equalsIgnoreCase("MANUAL")) { ctrlMode = MODE_MANUAL; }
  } else if (cmd.startsWith("SP:")) {
    setpointCm = constrain(cmd.substring(3).toFloat(), 5.0f, 90.0f);
  } else if (cmd.startsWith("PWM:")) {
    ctrlMode = MODE_MANUAL;
    pumpDutyPct = constrain(cmd.substring(4).toFloat(), 0.0f, 100.0f);
  } else if (cmd.startsWith("VALVE:")) {
    valveOpen = (cmd.substring(6).toInt() != 0);
  }
}

void onMqttMessage(char* topic, byte* payload, unsigned int length) {
  String msg;
  msg.reserve(length);
  for (unsigned int i = 0; i < length; i++) {
    msg += (char)payload[i];
  }
  applyCommand(msg);
}

// ---------------- OLED Display -------------------
void updateOled() {
  if (!oledReady) return;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  display.setCursor(0, 0);
  display.print("WATER TANK TWIN EDGE");

  display.setCursor(0, 13);
  display.print("Lvl: ");
  display.print(levelFiltCm, 1);
  display.print("/");
  display.print(setpointCm, 0);
  display.print(" cm");

  display.setCursor(0, 25);
  display.print("Mode: ");
  if (ctrlMode == MODE_PID) display.print("PID");
  else if (ctrlMode == MODE_ONOFF) display.print("ON/OFF");
  else display.print("MANUAL");
  display.print(" Vlv:");
  display.print(valveOpen ? "OPEN" : "SHUT");

  display.setCursor(0, 37);
  display.print("Pump: ");
  display.print(pumpDutyPct, 0);
  display.print("% Q:");
  display.print(flowLpm, 1);
  display.print("L/m");

  // Tank level bar + Safety banner
  display.setCursor(0, 51);
  if (safetyTripped) {
    display.print("!! FLOAT CUTOFF !!");
  } else {
    display.drawRect(0, 52, 102, 10, SSD1306_WHITE);
    int barW = (int)constrain(levelFiltCm, 0.0f, 100.0f);
    display.fillRect(1, 53, barW, 8, SSD1306_WHITE);
    display.setCursor(106, 53);
    display.print(WiFi.status() == WL_CONNECTED ? "WF" : "--");
  }
  display.display();
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_FLOW_PULSE, INPUT_PULLUP);
  pinMode(PIN_FLOAT_SW, INPUT_PULLDOWN);
  pinMode(PIN_PUMP_PWM, OUTPUT);
  pinMode(PIN_VALVE, OUTPUT);
  pinMode(PIN_ALARM, OUTPUT);

  attachInterrupt(digitalPinToInterrupt(PIN_FLOW_PULSE), onFlowPulse, FALLING);

  Wire.begin(21, 22);
  if (display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    oledReady = true;
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println("Booting Tank Node...");
    display.display();
  }

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - t0) < 4000) {
    delay(200);
  }

  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setCallback(onMqttMessage);

  Serial.println("{\"event\":\"boot\",\"node\":\"esp32-water-tank-edge\"}");
}

void loop() {
  // Handle incoming Serial commands (for HIL / Wokwi MCP testing)
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.length() > 0) applyCommand(line);
  }

  // Non-blocking MQTT reconnect
  if (WiFi.status() == WL_CONNECTED) {
    if (!mqtt.connected() && (millis() - lastMqttTryMs > 3000)) {
      lastMqttTryMs = millis();
      String cid = "esp32-tank-" + String(random(0xffff), HEX);
      if (mqtt.connect(cid.c_str())) {
        mqtt.subscribe(TOPIC_CMD);
      }
    }
    if (mqtt.connected()) {
      mqtt.loop();
    }
  }

  unsigned long now = millis();
  if (now - lastSampleMs >= 250) { // 4 Hz sampling & control loop
    float dt = (now - lastSampleMs) / 1000.0f;
    if (dt <= 0.0f || dt > 2.0f) dt = 0.25f;
    lastSampleMs = now;

    // 1. Sample & exponential moving-average filter ultrasonic sensor
    levelRawCm = readUltrasonicLevelCm();
    if (!filterInit) {
      levelFiltCm = levelRawCm;
      filterInit = true;
    } else {
      levelFiltCm = 0.45f * levelRawCm + 0.55f * levelFiltCm;
    }

    // 2. Sample float switch & local overflow safety logic
    bool floatHigh = (digitalRead(PIN_FLOAT_SW) == HIGH);
    safetyTripped = floatHigh || (levelFiltCm >= SAFETY_MAX_CM);

    // 3. Control computation
    float err = setpointCm - levelFiltCm;
    if (safetyTripped) {
      pumpDutyPct = 0.0f;
      onOffState = false;
      integralErr = 0.0f;
    } else if (ctrlMode == MODE_PID) {
      float maxInt = 100.0f / (Ki > 0.05f ? Ki : 0.05f);
      integralErr = constrain(integralErr + err * dt, -maxInt, maxInt);
      float deriv = (err - prevErr) / dt;
      float u = Kp * err + Ki * integralErr + Kd * deriv;
      pumpDutyPct = constrain(u, 0.0f, 100.0f);
    } else if (ctrlMode == MODE_ONOFF) {
      if (levelFiltCm < (setpointCm - hystBandCm)) onOffState = true;
      else if (levelFiltCm > (setpointCm + hystBandCm)) onOffState = false;
      pumpDutyPct = onOffState ? 100.0f : 0.0f;
    }
    prevErr = err;

    // 4. Flow rate measurement (YF-S201 pulses + analog pot scaling for bench simulation)
    noInterrupts();
    unsigned long pulses = flowPulseCount;
    flowPulseCount = 0;
    interrupts();
    if (pulses > 0) {
      flowLpm = (pulses / dt) / 7.5f;
    } else {
      float potScale = analogRead(PIN_FLOW_ANALOG) / 4095.0f; // 0..1 trim
      flowLpm = (pumpDutyPct / 100.0f) * 15.0f * (0.85f + 0.30f * potScale);
    }

    // 5. Drive actuators
    int pwmVal = (int)((pumpDutyPct / 100.0f) * 255.0f);
    analogWrite(PIN_PUMP_PWM, pwmVal);
    digitalWrite(PIN_VALVE, valveOpen ? HIGH : LOW);
    digitalWrite(PIN_ALARM, safetyTripped ? HIGH : LOW);

    // 6. Update local OLED & publish telemetry
    updateOled();

    char payload[256];
    snprintf(payload, sizeof(payload),
      "{\"level_cm\":%.2f,\"raw_cm\":%.2f,\"sp_cm\":%.1f,\"mode\":\"%s\",\"pump_pct\":%.1f,\"flow_lpm\":%.2f,\"valve\":%d,\"safety\":%d}",
      levelFiltCm, levelRawCm, setpointCm,
      (ctrlMode == MODE_PID ? "PID" : (ctrlMode == MODE_ONOFF ? "ONOFF" : "MANUAL")),
      pumpDutyPct, flowLpm, valveOpen ? 1 : 0, safetyTripped ? 1 : 0
    );

    Serial.println(payload);
    if (mqtt.connected()) {
      mqtt.publish(TOPIC_TELEMETRY, payload);
    }
  }
}
