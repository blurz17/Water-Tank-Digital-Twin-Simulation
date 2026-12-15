# Project 4: Water Tank Level and Pump Control Digital Twin

> **Print-Ready Deliverables Available in `docs/`:**
> - **Microsoft Word (Editable Cover Page & Full Report):** `docs/Water_Tank_Digital_Twin_Report.docx`
> - **Print-Ready A4 PDF:** `docs/Water_Tank_Digital_Twin_Report.pdf`

---

## Abstract

This report presents the design, mathematical modelling, hardware-in-the-loop simulation, and experimental evaluation of a Water Tank Level and Pump Control Digital Twin in the Process Control domain. Because physical fluid-control testbeds are costly and vulnerable to overflow or dry-run pump damage during controller tuning, a real-time bi-directional Digital Twin was engineered to mirror physical tank dynamics, validate control laws prior to actuation, and detect abnormal outflow faults. The physical and edge layers are implemented on an ESP32 microcontroller node simulated in Wokwi, interfacing an ultrasonic level sensor (JSN-SR04T / HC-SR04), a Hall-effect flow sensor input (YF-S201), a local high-level safety float switch (92 cm hardware cutoff), a PWM-driven 12 V DC submersible pump, and a solenoid drain valve. Live sensor packets and remote actuation commands are exchanged bi-directionally over Wi-Fi and MQTT with a Python Digital Twin engine solving the nonlinear mass-balance differential equation A*(dh/dt) = Q_in - k*sqrt(h) via fourth-order Runge-Kutta (RK4) integration. Two visualization and operator interfaces—a Node-RED animated SVG dashboard and an interactive Python Digital Twin Studio with live PID tuning and a 120-second 'What-If' strategy comparator—provide real-time monitoring and pre-deployment validation. Experimental step-response and disturbance tests demonstrate that anti-windup PID control reduces overshoot by 39.0% (2.22 cm vs. 3.64 cm), lowers steady-state tracking RMSE by 22.4% (1.56 cm vs. 2.01 cm), and cuts pump switching wear by 43.8% (9 vs. 16 transitions) compared with On/Off hysteresis control.

---

## 1. Introduction

Liquid level and flow control in storage vessels is a core benchmark in industrial process control. Because gravity-driven discharge obeys Torricelli's square-root law ($Q_{\text{out}} = k\sqrt{h}$), tuning pump controllers directly on physical hardware risks overflow, dry-run pump wear, and relay chatter. This project implements an explicit Hardware-in-the-Loop Digital Twin connecting a simplified **Wokwi ESP32 edge circuit** over **bi-directional MQTT** to a **Python RK4 Mass-Balance Digital Twin** ($A\frac{dh}{dt} = Q_{\text{in}} - k\sqrt{h}$), visualized across both a **Python Interactive Studio (`http://localhost:8050`)** and a **Node-RED Animated SVG Dashboard (`http://localhost:1880/dashboard/water-tank`)**.

---

## 2. Literature Review & Comparison with Similar Projects (Related Work)

### 2.1 Process Control Digital Twins
Grieves & Vickers [1] and Kritzinger et al. [2] distinguish a true **Digital Twin** (bi-directional data & control loop between physical node and physics model) from an offline *Digital Model* or one-way *Digital Shadow*. In fluid process control [3, 4], pairing conservation differential equations with live MQTT telemetry enables pre-deployment **"What-If" controller validation** and **residual fault/leak detection**.

### 2.2 Related Work Comparison Table (What Similar Projects Used, Why, and Which Is Best)

| Similar Project / Approach | What They Used | Why They Used It | Key Limitations | Comparison Verdict |
| :--- | :--- | :--- | :--- | :--- |
| **1. Standalone Arduino Level Controller (Tinkercad / Uno + Relay)** | Arduino Uno, HC-SR04 ultrasonic sensor, mechanical relay, local 16x2 LCD | Zero cost, simple wiring, immediate local level display for beginners | Offline only (no Wi-Fi/MQTT); mechanical relay forces On/Off chatter; no math model or leak detection | Good for basic hobby switching, unsuitable for Digital Twin validation |
| **2. Cloud IoT Monitoring Dashboard (ESP32 + Blynk / ThingSpeak)** | ESP8266/ESP32, ultrasonic sensor, HTTP REST / Blynk mobile app | Easy remote smartphone viewing and historical cloud logging | Acts only as a one-way 'Digital Shadow'; high cloud update latency (15 s on ThingSpeak); no ODE physics model | Useful for passive tank viewing, cannot pre-validate PID strategies |
| **3. Industrial PLC & 3D Plant Twin (Siemens PLC + Simulink / Factory I/O)** | Industrial PLC, OPC-UA, MATLAB/Simulink ODE solver, Factory I/O 3D tank | High-fidelity industrial virtual commissioning before plant deployment | Expensive proprietary licenses ($1,000+), heavy PC CPU/GPU load, does not test microcontroller C++ firmware | Best for large factories, too costly for student/edge prototyping |
| **4. Proposed System (Ours) Wokwi ESP32 + MQTT + Python RK4 Twin + Node-RED/Python SVG** | ESP32 C++ edge node (Wokwi), bi-directional MQTT, Python RK4 ODE solver, Node-RED & Python SVG dashboards | 100% free open-source stack combining real ESP32 C++ firmware, nonlinear physics, and What-If pre-testing | Browser Wokwi ultrasonic slider is manually varied unless coupled to closed-loop plant feedback | BEST overall balance of zero cost, real firmware fidelity, nonlinear ODE accuracy, and safe PID validation |

---

## 3. Digital Twin Architecture

![Five-Layer Digital Twin Architecture](figures/architecture_diagram_print.png)

| MQTT Topic | Direction | Payload Format | Role |
| :--- | :--- | :--- | :--- |
| `watertank_p4_twin/esp32/sensors` | Wokwi ESP32 -> Python | `{"level":45.2,"raw":45.0,"flow":7.4,"pump":62,"valve":1,"safety":0}` | 3.3 Hz live hardware sensor & safety telemetry |
| `watertank_p4_twin/cmd/pump` | Python -> Wokwi ESP32 | `0 to 100 (integer %)` | Validated PID / On-Off / Manual PWM command to GPIO 25 |
| `watertank_p4_twin/cmd/valve` | Python -> Wokwi ESP32 | `1 (Open) or 0 (Shut)` | Remote solenoid drain valve command to GPIO 26 |
| `tank/state` | Python -> Node-RED (1883) | `Full JSON snapshot (real_cm, twin_cm, error, KPIs)` | 5 Hz synchronized hardware + Digital Twin state feed |
| `tank/whatif` | Python -> Node-RED (1883) | `120s PID vs. On/Off lookahead metrics & curves` | Pre-deployment strategy validation results |

---

## 4. Hardware Design & Wiring Diagram

![Hardware Wiring Schematic](figures/wiring_diagram_print.png)

| Component | Signal | ESP32 Pin | Power / Protection | Purpose |
| :--- | :--- | :--- | :--- | :--- |
| **JSN-SR04T / HC-SR04 Ultrasonic** | TRIG / ECHO | `GPIO 5 / GPIO 18` | 5 V, GND | Continuous non-contact water distance & level measurement |
| **High-Level Safety Float Switch** | Digital Input | `GPIO 23 (Pull-down)` | 3.3 V, GND | Hard local overflow cutoff at >= 92 cm (forces Pump PWM = 0) |
| **YF-S201 Flow Sensor / Trim Pot** | Analog / Pulse | `GPIO 34 (ADC1)` | 3.3 V, GND | Measures inflow rate (0 to 15.0 L/min) into tank |
| **12V DC Submersible Pump** | PWM Output | `GPIO 25 (0-255 PWM)` | 12 V via MOSFET / 220Ω LED | Variable-speed inflow actuation for PID & On/Off modes |
| **Solenoid Outflow Drain Valve** | Digital Output | `GPIO 26` | 12 V via Relay / 220Ω LED | Opens/closes gravity discharge orifice at tank base |
| **Overflow Safety Alarm Indicator** | Digital Output | `GPIO 27` | 3.3 V via 220Ω Red LED | Visual alert whenever local safety interlock trips |

---

## 5. Mathematical Modelling & Control Strategies

$$A \frac{dh}{dt} = Q_{\text{in}}(t) - k \sqrt{h(t)}, \qquad Q_{\text{in}}(t) = \frac{u(t)}{100} Q_{\max}$$

Solved in real time using 4th-order Runge-Kutta (RK4) at $\Delta t = 0.20\text{ s}$ (5 Hz), comparing **On/Off Hysteresis ($\pm 3\text{ cm}$)** against **Discrete Anti-Windup PID ($K_p=6.5, K_i=0.70, K_d=2.00$)**.

---

## 6. Codes

### 6.1 Simplified ESP32 Edge Firmware (`wokwi-simulator/project/sketch/sketch.ino`)
```cpp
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
```

### 6.2 Alternative Arduino Uno Node (`wokwi-simulator/project/arduino_uno_node/arduino_uno_node.ino`)
```cpp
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
```

### 6.3 Python RK4 Mass-Balance Digital Twin Core (`python-twin/digital_twin_engine.py`)
```python
# Core Python Mass-Balance Digital Twin & Explicit Wokwi MQTT Bridge
# Full implementation: python-twin/digital_twin_engine.py

import json, math, time
import paho.mqtt.client as mqtt

A_TANK = 0.012       # Tank cross-sectional area A = 0.012 m^2 (120 cm^2)
Q_MAX  = 2.5e-4      # Max 12V pump inflow Q_max = 2.5e-4 m^3/s (15.0 L/min)
K_VALV = 1.4e-4      # Outflow discharge constant k = 1.4e-4 m^2.5/s
H_MAX  = 1.00        # Maximum tank height = 1.00 m (100 cm)

def mass_balance_rhs(h_m, q_in, k_eff, area=A_TANK):
    """Nonlinear mass-balance ODE: A * dh/dt = Q_in - k * sqrt(h)"""
    return (q_in - k_eff * math.sqrt(max(0.0, h_m))) / area

def rk4_step(h_m, dt, q_in, k_eff, area=A_TANK):
    """4th-Order Runge-Kutta integration step"""
    k1 = mass_balance_rhs(h_m, q_in, k_eff, area)
    k2 = mass_balance_rhs(h_m + 0.5 * dt * k1, q_in, k_eff, area)
    k3 = mass_balance_rhs(h_m + 0.5 * dt * k2, q_in, k_eff, area)
    k4 = mass_balance_rhs(h_m + dt * k3, q_in, k_eff, area)
    h_next = h_m + (dt / 6.0) * (k1 + 2*k2 + 2*k3 + k4)
    return max(0.0, min(H_MAX, h_next))

class WaterTankTwinController:
    def __init__(self):
        self.h_twin_m = 0.30
        self.mode = "PID"          # "PID" or "ONOFF"
        self.setpoint_cm = 60.0
        self.kp, self.ki, self.kd = 6.5, 0.70, 2.00
        self.hyst_cm = 3.0
        self.integral, self.prev_err = 0.0, 0.0
        self.onoff_state = False

    def update_from_wokwi(self, hw_level_cm, safety_stop, valve_open, dt=0.2):
        err = self.setpoint_cm - hw_level_cm
        if safety_stop or hw_level_cm >= 92.0:
            pump_pct = 0.0
            self.integral = 0.0
        elif self.mode == "PID":
            deriv = (err - self.prev_err) / dt
            u_pre = self.kp * err + self.ki * self.integral + self.kd * deriv
            # Conditional anti-windup clamping
            if (0 < u_pre < 100) or (u_pre >= 100 and err < 0) or (u_pre <= 0 and err > 0):
                self.integral = max(-140.0, min(140.0, self.integral + err * dt))
            pump_pct = max(0.0, min(100.0, self.kp*err + self.ki*self.integral + self.kd*deriv))
        else:  # On/Off Hysteresis (+/- 3 cm)
            if hw_level_cm < self.setpoint_cm - self.hyst_cm: self.onoff_state = True
            elif hw_level_cm > self.setpoint_cm + self.hyst_cm: self.onoff_state = False
            pump_pct = 100.0 if self.onoff_state else 0.0
        self.prev_err = err

        # Advance Digital Twin ODE with identical pump & valve actuation
        q_in = (pump_pct / 100.0) * Q_MAX
        k_eff = K_VALV if valve_open else 0.0
        self.h_twin_m = rk4_step(self.h_twin_m, dt, q_in, k_eff)
        return int(round(pump_pct)), round(self.h_twin_m * 100.0, 2)

```

---

## 7. Demo Results & Performance Evaluation

| Control Strategy | Step Overshoot | Settling Time | Steady RMSE | Avg Pump Duty | Duty Std Dev | Pump Switches |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **PID Control (Anti-Windup PWM)** | 2.22 cm | 56.6 s | 1.56 cm | 52.2 % | 30.6 % | 9 |
| **On/Off Hysteresis (+/- 3 cm)** | 3.64 cm | 60.6 s | 2.01 cm | 52.4 % | 50.0 % | 16 |
| **PID Improvement vs. On/Off** | -39.0% Overshoot | -6.6% Faster | -22.4% Lower Error | Equal Mean Energy | -38.8% Smoother | -43.8% Less Wear |

![Step Response Comparison](../python-twin/results/1_twin_vs_real_step_response.png)

![PID vs On/Off Comparison](../python-twin/results/2_pid_vs_onoff_comparison.png)

![Python Interactive Digital Twin Studio](screenshots/python_dashboard_studio.png)

![Node-RED Animated SVG Dashboard](screenshots/dashboard_live_pid.png)

---

## 8. Conclusion

Our explicit Wokwi-MQTT-Python-Node-RED Digital Twin validates control strategies safely prior to pump actuation, reducing step overshoot by **39.0%**, steady-state tracking error by **22.4%**, and pump switching wear by **43.8%** using anti-windup PID over On/Off hysteresis control.

---

## 9. References

- [1] M. Grieves and J. Vickers, "Digital Twin: Mitigating Unpredictable, Undesirable Emergent Behavior in Complex Systems," in Transdisciplinary Perspectives on Complex Systems, Cham: Springer, 2017, pp. 85-113.
- [2] W. Kritzinger, M. Karner, G. Traar, J. Henjes, and W. Sihn, "Digital Twin in manufacturing: A categorical literature review and classification," IFAC-PapersOnLine, vol. 51, no. 11, pp. 1016-1022, 2018.
- [3] F. Tao, H. Zhang, A. Liu, and A. Y. C. Nee, "Digital Twin in Industry: State-of-the-Art," IEEE Transactions on Industrial Informatics, vol. 15, no. 4, pp. 2405-2415, Apr. 2019.
- [4] M. Perno, L. Hvam, and A. Haug, "Implementation of digital twins in the process industry: A systematic literature review of enablers and barriers," Computers in Industry, vol. 134, p. 103558, Jan. 2022.
- [5] K. J. Astrom and T. Hagglund, Advanced PID Control. Research Triangle Park, NC: ISA - The Instrumentation, Systems, and Automation Society, 2006.
- [6] A. Fuller, Z. Fan, C. Day, and C. Barlow, "Digital Twin: Enabling Technologies, Challenges and Open Research," IEEE Access, vol. 8, pp. 108952-108971, 2020.
- [7] OASIS Standard, "MQTT Version 3.1.1 / 5.0 Specification," Organization for the Advancement of Structured Information Standards, 2019.
- [8] Wokwi Documentation, "ESP32 Wi-Fi Simulation and HC-SR04 Ultrasonic Peripheral Reference," 2025. [Online]. Available: https://docs.wokwi.com/
