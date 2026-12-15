// Project 4: Water Tank Digital Twin - Simple ESP32 Edge Firmware
// Only 1 library needed in Wokwi Library Manager: PubSubClient

#include <WiFi.h>
#include <PubSubClient.h>

// 1. Pin Connections
const int TRIG_PIN  = 5;   // Ultrasonic Trigger
const int ECHO_PIN  = 18;  // Ultrasonic Echo
const int FLOAT_PIN = 23;  // Float Switch (Safety)
const int FLOW_PIN  = 34;  // Flow Sensor (Potentiometer)
const int PUMP_PIN  = 25;  // 12V Pump MOSFET (PWM Green LED)
const int VALVE_PIN = 26;  // Solenoid Drain Valve (Blue LED)
const int ALARM_PIN = 27;  // High-Level Safety Alarm (Red LED)

// 2. Wi-Fi & MQTT Settings (Connects Wokwi directly to Python & Node-RED)
const char* MQTT_BROKER = "broker.emqx.io";
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

// 3. System Variables
float filteredLevel = 30.0; // Smoothed water level (0 to 100 cm)
int   pumpSpeedPct  = 0;    // Command from Python/Dashboard (0 to 100%)
int   valveOpen     = 1;    // Command from Python/Dashboard (1=Open, 0=Shut)

// 4. Receive Pump & Valve Commands from Python / Dashboard
void onMqttCommand(char* topic, byte* payload, unsigned int length) {
  String msg = "";
  for (unsigned int i = 0; i < length; i++) msg += (char)payload[i];

  String t = String(topic);
  if (t.endsWith("/pump"))  pumpSpeedPct = constrain(msg.toInt(), 0, 100);
  if (t.endsWith("/valve")) valveOpen    = (msg.toInt() == 1) ? 1 : 0;
}

// 5. Measure Water Height with Ultrasonic Sensor
float readWaterLevelCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 30000);
  float distanceCm = duration * 0.034 / 2.0;
  // Sensor is at top (105 cm); smaller distance = higher water level
  return constrain(105.0 - distanceCm, 0.0, 100.0);
}

void setup() {
  Serial.begin(115200);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(FLOAT_PIN, INPUT_PULLDOWN);
  pinMode(PUMP_PIN, OUTPUT);
  pinMode(VALVE_PIN, OUTPUT);
  pinMode(ALARM_PIN, OUTPUT);

  WiFi.begin("Wokwi-GUEST", "");
  while (WiFi.status() != WL_CONNECTED) delay(300);

  mqtt.setServer(MQTT_BROKER, 1883);
  mqtt.setCallback(onMqttCommand);
  Serial.println("ESP32 Ready & Wi-Fi Connected!");
}

void loop() {
  if (!mqtt.connected()) {
    String id = "esp32-tank-" + String(random(1000, 9999));
    if (mqtt.connect(id.c_str())) {
      mqtt.subscribe("watertank_p4_twin/cmd/pump");
      mqtt.subscribe("watertank_p4_twin/cmd/valve");
    }
  }
  mqtt.loop();

  // Sample & Filter Sensors
  float rawLevel = readWaterLevelCm();
  filteredLevel  = 0.5 * rawLevel + 0.5 * filteredLevel;
  float flowLpm  = (analogRead(FLOW_PIN) / 4095.0) * 15.0;

  // Local Safety Interlock: Cut pump OFF if float switch trips or level >= 92 cm
  bool safetyStop = (digitalRead(FLOAT_PIN) == HIGH) || (filteredLevel >= 92.0);
  int actualPump  = safetyStop ? 0 : pumpSpeedPct;

  // Drive Physical Actuators
  analogWrite(PUMP_PIN, map(actualPump, 0, 100, 0, 255));
  digitalWrite(VALVE_PIN, valveOpen ? HIGH : LOW);
  digitalWrite(ALARM_PIN, safetyStop ? HIGH : LOW);

  // Send Live Hardware Telemetry to Python Digital Twin & Dashboard
  String json = "{\"level\":" + String(filteredLevel, 1) +
                ",\"raw\":" + String(rawLevel, 1) +
                ",\"flow\":" + String(flowLpm, 1) +
                ",\"pump\":" + String(actualPump) +
                ",\"valve\":" + String(valveOpen) +
                ",\"safety\":" + String(safetyStop ? 1 : 0) + "}";
  mqtt.publish("watertank_p4_twin/esp32/sensors", json.c_str());
  Serial.println(json);
  delay(300);
}
