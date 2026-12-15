// Alternative Edge Node: Arduino Uno + ESP-01 Serial Bridge (Simple Version)
const int TRIG_PIN  = 8;
const int ECHO_PIN  = 7;
const int FLOAT_PIN = 4;
const int FLOW_PIN  = A0;
const int PUMP_PIN  = 9;
const int VALVE_PIN = 6;
const int ALARM_PIN = 13;

float filteredLevel = 30.0;
int   pumpSpeedPct  = 0;
int   valveOpen     = 1;

void setup() {
  Serial.begin(115200); // Talks JSON to ESP-01 Wi-Fi module
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(FLOAT_PIN, INPUT);
  pinMode(PUMP_PIN, OUTPUT);
  pinMode(VALVE_PIN, OUTPUT);
  pinMode(ALARM_PIN, OUTPUT);
}

void loop() {
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    if (cmd.startsWith("PUMP:"))  pumpSpeedPct = constrain(cmd.substring(5).toInt(), 0, 100);
    if (cmd.startsWith("VALVE:")) valveOpen    = cmd.substring(6).toInt();
  }

  digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  float distCm = pulseIn(ECHO_PIN, HIGH, 30000) * 0.034 / 2.0;
  float rawLvl = constrain(105.0 - distCm, 0.0, 100.0);
  filteredLevel = 0.5 * rawLvl + 0.5 * filteredLevel;
  float flowLpm = (analogRead(FLOW_PIN) / 1023.0) * 15.0;

  bool safetyStop = (digitalRead(FLOAT_PIN) == HIGH) || (filteredLevel >= 92.0);
  int actualPump  = safetyStop ? 0 : pumpSpeedPct;

  analogWrite(PUMP_PIN, map(actualPump, 0, 100, 0, 255));
  digitalWrite(VALVE_PIN, valveOpen ? HIGH : LOW);
  digitalWrite(ALARM_PIN, safetyStop ? HIGH : LOW);

  Serial.print("{\"level\":"); Serial.print(filteredLevel, 1);
  Serial.print(",\"flow\":");  Serial.print(flowLpm, 1);
  Serial.print(",\"pump\":");  Serial.print(actualPump);
  Serial.print(",\"safety\":");Serial.print(safetyStop ? 1 : 0);
  Serial.println("}");
  delay(300);
}
