# Project 4: Water Tank Level and Pump Control Digital Twin
**Domain:** Process Control | **Level:** Beginner–Intermediate

---

## 1. Introduction

Water storage and level regulation systems represent a foundational benchmark in industrial process control, chemical plants, municipal water distribution, and smart agriculture. Maintaining liquid height accurately in the presence of nonlinear gravity-driven outflow, actuator saturation, sensor measurement noise, and sudden demand disturbances requires systematic controller tuning and safety interlock validation. Testing untuned control algorithms directly on physical pumps and pressurized valves risks tank overflow, dry-run pump damage, excessive relay chatter, and mechanical wear.

This project implements a complete **Water Tank Level and Pump Control Digital Twin** that mirrors tank dynamics in real time over **MQTT**, models liquid accumulation via a nonlinear mass-balance differential equation, validates **On/Off hysteresis** versus **anti-windup PID** control strategies before deployment (including a **90-second lookahead "What-If" simulator**), and visualizes both the physical/emulated tank and its Digital Twin inside an interactive **Node-RED SCADA Dashboard**.

---

## 2. Literature Review: Digital Twins in Process Control

Since Grieves and Vickers formalized the Digital Twin paradigm as a bidirectional informational link between a physical asset and its virtual counterpart, the **Process Control** domain has adopted Digital Twins for three core functions:

1. **Virtual Commissioning & Pre-Deployment Control Validation:** Tao et al. (2019) and Kritzinger et al. (2018) classify true Digital Twins (as opposed to static Digital Models or one-way Digital Shadows) by their *bidirectional data exchange*—ingesting live sensor telemetry while feeding validated setpoints or control parameters back to the edge controller. In fluid process systems, nonlinear Torricelli discharge ($Q_{\text{out}} \propto \sqrt{h}$) causes plant gain and time constant to vary with operating level, making Digital Twin what-if testing critical prior to changing setpoints or switching control modes.
2. **State Monitoring & Anomaly / Leak Detection:** By running a first-principles mass-balance ODE ($A\frac{dh}{dt} = Q_{\text{in}} - k\sqrt{h}$) driven by the same pump actuation signal $u(t)$ as the physical tank, residual tracking error $e_{\text{twin}}(t) = h_{\text{real}}(t) - h_{\text{twin}}(t)$ serves as an analytical redundancy signal. Persistent negative divergence indicates an unmodeled leak or open drain disturbance, while sudden spikes reveal ultrasonic sensor multipath or foam artifacts (Perno et al., 2022).
3. **Edge-Cloud / Edge-SCADA IIoT Architectures:** Modern process twins separate *deterministic fast loops and hard safety interlocks* onto low-cost microcontrollers (ESP32 / Arduino nodes executing 4–10 Hz sampling, exponential smoothing, PWM generation, and hardware float-switch cutoffs) from *supervisory analytics and HMI visualization* hosted via lightweight publish-subscribe messaging (**MQTT**) and web-based SCADA dashboards (**Node-RED**) (Fuller et al., 2020).

---

## 3. Digital Twin Architecture

The implemented system follows a four-layer Industrial IoT Digital Twin architecture:

```
┌─────────────────────────────────────────────────────────────────────────────┐
│ 4. APPLICATION LAYER — Node-RED Dashboard 2.0 + SCADA Mimic (Port 1880)     │
│    • Animated Process SVG Mimic (Real Tank TK-01 vs. Digital Twin TK-01-DT) │
│    • FlowFuse Water Tank Gauges, Step-Response & Pump PWM Live Charts       │
│    • Strategy Switch (PID / On-Off / Manual), Setpoint & 90s What-If Test   │
└───────────────────────────────────▲─────────────────────────┬───────────────┘
                                    │ Telemetry (5 Hz)        │ Commands
┌───────────────────────────────────┴─────────────────────────▼───────────────┐
│ 3. COMMUNICATION LAYER — Embedded Aedes / MQTT Broker (TCP Port 1883)       │
│    • Topics: tank/state, tank/whatif, tank/cmd/mode, tank/cmd/setpoint, ... │
│    • Wokwi HIL Bridge: dt_watertank_p4_33b7/edge/{telemetry,cmd}            │
└───────────────▲─────────────────────────────────────────────▲───────────────┘
                │                                             │
┌───────────────┴───────────────────────┐   ┌─────────────────┴───────────────┐
│ 2. MODEL LAYER — Python Twin Engine   │   │ 1. PHYSICAL & EDGE LAYER        │
│    (python-twin/digital_twin_engine.py)│   │    (Wokwi ESP32 / Virtual Plant)│
│    • RK4 Mass-Balance ODE Solver:     │   │    • JSN-SR04T Ultrasonic Sensor│
│      A · dh/dt = Q_in(u) - k · √h     │   │    • YF-S201 Hall Flow Sensor   │
│    • Real-time Twin Error & MAE       │   │    • Float Switch Cutoff (92cm) │
│    • Duty-Cycle & Switch Counter      │   │    • 12V Pump MOSFET PWM & Valve│
│    • 90s Lookahead What-If Validator  │   │    • Local EMA Filter + PID/OnOff│
└───────────────────────────────────────┘   └─────────────────────────────────┘
```

### MQTT Topic Map

| MQTT Topic | Direction | Payload Format | Description |
| :--- | :--- | :--- | :--- |
| `tank/state` | Twin/Edge $\rightarrow$ Node-RED | JSON (5 Hz) | Real level, Twin level, setpoint, tracking error, MAE, pump PWM %, avg duty %, switch count, inflow/outflow L/min, safety flag |
| `tank/whatif` | Twin $\rightarrow$ Node-RED | JSON | 90-second lookahead simulation report (predicted overshoot, settling time, switch count, `safe_to_apply` flag) |
| `tank/cmd/mode` | Node-RED $\rightarrow$ Twin/Edge | `"PID"` / `"ONOFF"` / `"MANUAL"` | Switches active control law |
| `tank/cmd/setpoint` | Node-RED $\rightarrow$ Twin/Edge | Float (`10`–`88` cm) | Updates target water level setpoint |
| `tank/cmd/valve` | Node-RED $\rightarrow$ Twin/Edge | `"true"` / `"false"` | Opens or closes solenoid outflow valve XV-101 |
| `tank/cmd/float_test` | Node-RED $\rightarrow$ Twin/Edge | `"true"` / `"false"` | Simulates high-level float switch emergency cutoff |
| `tank/cmd/whatif` | Node-RED $\rightarrow$ Twin | JSON | Triggers 90s lookahead validation on Digital Twin |
| `tank/cmd/sync_twin` | Node-RED $\rightarrow$ Twin | `"sync"` | Re-aligns Twin state $h_{\text{twin}}$ to filtered ultrasonic reading |

---

## 4. Hardware Design (ESP32 Edge Node & Wokwi Circuit)

The edge hardware circuit (`wokwi-simulator/project/diagram.json`) is built around an **ESP32-DevKitC-V4** microcontroller interfacing with all required sensors, actuators, and a local OLED HMI:

| Component | Simulated Part (`diagram.json`) | ESP32 Pin | Role & Signal Conditioning |
| :--- | :--- | :--- | :--- |
| **Ultrasonic Level Sensor** | `JSN-SR04T` / `wokwi-hc-sr04` | `TRIG`: GPIO 5<br>`ECHO`: GPIO 18 | Measures air-gap distance $d$ from tank roof ($105\text{ cm}$); $h = 105 - d$. Filtered with EMA ($\alpha = 0.45$). |
| **Water Flow Sensor** | `YF-S201` Pulse + Trim Pot | `PULSE`: GPIO 19<br>`TRIM`: GPIO 34 | Hall-effect pulse interrupt ($f = 7.5 \cdot Q_{\text{L/min}}$) measuring pump inflow rate. |
| **Float Switch (Safety)** | `wokwi-slide-switch` | GPIO 23 | Hard local safety interlock; cuts pump PWM to `0%` immediately if tripped or if $h \ge 92\text{ cm}$. |
| **12V Submersible Pump** | MOSFET / L298N PWM + Green LED | GPIO 25 (PWM) | Variable inflow actuator ($0\text{–}100\%$ duty cycle, 8-bit `0–255` PWM). |
| **Solenoid Drain Valve** | Relay Driver + Blue LED | GPIO 26 | Controls gravity outflow discharge path ($k\sqrt{h}$). |
| **Safety Cutoff Alarm** | Red Alarm Indicator LED | GPIO 27 | Illuminates whenever float-switch or $92\text{ cm}$ high-level interlock trips. |
| **Local Edge Display** | `SSD1306` 128×64 I2C OLED | `SDA`: GPIO 21<br>`SCL`: GPIO 22 | Displays real-time level, setpoint, mode, pump PWM %, flow rate, and Wi-Fi/safety status. |

---

## 5. Mathematical Modelling & Control Strategies

### 5.1 Mass-Balance Differential Equation
Assuming incompressible fluid (constant density $\rho$) inside a vertical cylindrical tank of cross-sectional area $A$, conservation of mass yields:

$$A \frac{dh(t)}{dt} = Q_{\text{in}}(t) - Q_{\text{out}}(t)$$

1. **Pump Inflow ($Q_{\text{in}}$):** Proportional to normalized pump PWM duty cycle $u(t) \in [0, 1]$:
   $$Q_{\text{in}}(t) = u(t) \cdot Q_{\max}$$
2. **Gravity Outflow ($Q_{\text{out}}$):** Governed by Torricelli's orifice discharge law through the bottom solenoid valve:
   $$Q_{\text{out}}(t) = k_{\text{valve}} \sqrt{h(t)}$$

Combining both gives the nonlinear Digital Twin governing ODE:

$$A \frac{dh}{dt} = u(t)\,Q_{\max} - k_{\text{valve}}\sqrt{h}$$

### 5.2 Model Parameters Used

| Parameter | Symbol | Digital Twin Nominal Value | Emulated Physical Plant Value | Units |
| :--- | :---: | :---: | :---: | :--- |
| Tank Cross-Sectional Area | $A$ | $0.0120$ ($120\text{ cm}^2$) | $0.0124$ ($+3.3\%$ tolerance) | $\text{m}^2$ |
| Maximum Tank Height | $H_{\max}$ | $1.00$ ($100\text{ cm}$) | $1.00$ ($100\text{ cm}$) | $\text{m}$ |
| Safety Float Cutoff Height | $H_{\text{safe}}$ | $0.92$ ($92\text{ cm}$) | $0.92$ ($92\text{ cm}$) | $\text{m}$ |
| Max Pump Flow ($100\%$ PWM) | $Q_{\max}$ | $2.50 \times 10^{-4}$ ($15.0\text{ L/min}$) | $2.42 \times 10^{-4}$ ($-3.2\%$ head loss) | $\text{m}^3/\text{s}$ |
| Valve Discharge Coefficient | $k_{\text{valve}}$ | $1.40 \times 10^{-4}$ | $1.47 \times 10^{-4}$ ($+5.0\%$ wear) | $\text{m}^{2.5}/\text{s}$ |
| Ultrasonic Sensor Noise | $\sigma_h$ | $0.0$ (deterministic ODE) | $\mathcal{N}(0,\,0.22^2\text{ cm}^2)$ | $\text{cm}$ |
| Pump Spin-Up Time Constant | $\tau_p$ | $0.0$ | $0.45$ | $\text{s}$ |

The ODE is integrated at $\Delta t = 0.20\text{ s}$ (5 Hz) using the classical **4th-Order Runge-Kutta (RK4)** method.

### 5.3 Control Strategies

1. **On/Off Hysteresis Control ($\Delta = \pm 3.0\text{ cm}$):**
   $$u(t) = \begin{cases} 100\%, & h(t) < h_{\text{sp}} - \Delta \\ 0\%, & h(t) > h_{\text{sp}} + \Delta \\ u(t-\Delta t), & \text{otherwise} \end{cases}$$
   Simple to implement with mechanical relays, but induces persistent limit-cycle oscillation around $h_{\text{sp}}$ and frequent relay switching.

2. **Discrete PID Control with Conditional Anti-Windup:**
   With tracking error $e(t) = h_{\text{sp}}(t) - h_{\text{filt}}(t)$:
   $$u(t) = \text{sat}_{[0, 100]}\!\left(K_p e(t) + K_i \int_0^t e(\tau)\,d\tau + K_d \frac{de(t)}{dt}\right)$$
   Tuned gains: $K_p = 6.5\text{ \%/cm}$, $K_i = 0.70\text{ \%/(cm}\cdot\text{s)}$, $K_d = 2.00\text{ \%}\cdot\text{s/cm}$. Conditional integration freezes the integrator whenever the actuator saturates ($u \ge 100\%$ with $e > 0$, or $u \le 0\%$ with $e < 0$), preventing integral windup overshoot during large step changes.

---

## 6. Codes

### 6.1 ESP32 Edge Node Firmware
Full source file: `wokwi-simulator/project/sketch/sketch.ino`
- Performs 4 Hz ultrasonic sampling (`readUltrasonicLevelCm()`), EMA low-pass filtering, YF-S201 interrupt pulse counting, hard float-switch safety override (`PIN_FLOAT_SW` / `92 cm`), selectable `PID` and `ONOFF` control loops, local SSD1306 OLED rendering, and JSON telemetry publishing via `PubSubClient` MQTT.

### 6.2 Python Digital Twin Engine & Benchmark Suite
Full source files:
- `python-twin/digital_twin_engine.py` — Real-time 5 Hz closed-loop RK4 plant + Digital Twin ODE solver, 90-second What-If validator (`run_what_if()`), duty-cycle/switching statistics tracker, and Node-RED + Wokwi HIL MQTT bridge.
- `python-twin/run_experiments_and_plots.py` — Automated 180-second comparative testbench generating high-resolution figures and CSV logs.

---

## 7. Demo Results & Performance Comparison

Both controllers were evaluated under an identical 180-second test profile (`python-twin/results/`):
- **Initial level:** $20.0\text{ cm}$
- **Step command 1 ($t = 5\text{ s}$):** Setpoint step from $20\text{ cm} \rightarrow 65\text{ cm}$
- **Unmodeled outflow disturbance ($t = 70\text{–}100\text{ s}$):** Secondary drain opens ($\Delta k = +0.25 \times 10^{-4}\text{ m}^{2.5}/\text{s}$)
- **Step command 2 ($t = 110\text{ s}$):** Setpoint step down from $65\text{ cm} \rightarrow 45\text{ cm}$

### Quantitative KPI Summary (`python-twin/results/demo_kpi_summary.csv`)

| Controller Strategy | Step Overshoot (cm) | 2 cm Settling Time (s) | Steady-State Setpoint RMSE (cm) | Pump Duty Std Dev (%) | Relay / Pump Switch Events |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **PID Control (Anti-Windup)** | **2.22 cm** | **56.6 s** | **1.56 cm** | **30.6 %** | **9** |
| **On/Off Hysteresis ($\pm 3\text{ cm}$)** | 3.64 cm | 60.6 s | 2.01 cm | 50.0 % | 16 |

### Key Findings
1. **Superior Tracking & Lower Overshoot:** Anti-windup PID reduced step overshoot by **39.0%** (`2.22 cm` vs. `3.64 cm`) and reduced steady-state setpoint tracking error by **22.4%** (`1.56 cm` vs. `2.01 cm`), holding a smooth equilibrium PWM (~53%) that balances $Q_{\text{in}} = k\sqrt{h_{\text{sp}}}$.
2. **Reduced Actuator Wear:** On/Off control caused **77.8% more pump switching events** (`16` full 0%–100% bang-bang transitions vs. smooth continuous PWM modulation under PID) and much higher actuation variance (`50.0%` vs. `30.6%` duty standard deviation).
3. **Digital Twin Residual & Disturbance Visibility:** Under nominal operation ($t < 70\text{ s}$), the Digital Twin closely mirrors the real tank trajectory within sensor/tolerance bounds. During the $70\text{–}100\text{ s}$ unmodeled drain disturbance, the Twin residual $h_{\text{real}} - h_{\text{twin}}$ immediately shifts negative, demonstrating how the Digital Twin detects abnormal leaks or valve faults in real time.

Generated plots are saved in:
- `python-twin/results/1_twin_vs_real_step_response.png`
- `python-twin/results/2_pid_vs_onoff_comparison.png`

### 7.1 Experimental Benchmark Figures

![Step-Response Comparison: Simulated Digital Twin vs. Real Tank](../python-twin/results/1_twin_vs_real_step_response.png)

![Control Strategy Comparison: On/Off vs. PID Level Control](../python-twin/results/2_pid_vs_onoff_comparison.png)

### 7.2 Live Node-RED Digital Twin Dashboard & Flow Screenshots

**Normal PID Tracking & 90-Second "What-If" Twin Prediction:**
![Live Digital Twin Dashboard (PID Mode)](screenshots/dashboard_live_pid.png)

**Real-Time Unmodeled Leak / Fault Detection via Twin Residual ($h_{\text{real}} - h_{\text{twin}}$):**
![Leak Fault Detection Banner](screenshots/dashboard_leak_detected.png)

**Node-RED Flow Architecture & Embedded Local Aedes MQTT Broker (`port 1883`):**
![Node-RED Flow Canvas](screenshots/nodered_flow_editor.png)

---

## 8. Conclusion

A complete, zero-hardware-cost **Water Tank Level and Pump Control Digital Twin** was designed, simulated, and deployed across Wokwi (ESP32 edge firmware & circuit), Python (RK4 nonlinear mass-balance Digital Twin & What-If validator), MQTT (embedded Aedes broker), and Node-RED Dashboard 2.0 (animated SCADA mimic and real-time telemetry charts). Experimental comparison confirmed that anti-windup PID control achieves smoother pump duty modulation, lower overshoot, tighter level regulation, and dramatically fewer switching cycles than On/Off hysteresis control, while the Digital Twin reliably predicts closed-loop step behavior and exposes unmodeled outflow disturbances before risking physical equipment.

---

## 9. References

1. Grieves, M., & Vickers, J. (2017). *Digital Twin: Mitigating Unpredictable, Undesirable Emergent Behavior in Complex Systems*. In Transdisciplinary Perspectives on Complex Systems (pp. 85–113). Springer.
2. Kritzinger, W., Karner, M., Traar, G., Henjes, J., & Sihn, W. (2018). *Digital Twin in manufacturing: A categorical literature review and classification*. IFAC-PapersOnLine, 51(11), 1016–1022.
3. Tao, F., Zhang, H., Liu, A., & Nee, A. Y. C. (2019). *Digital Twin in Industry: State-of-the-Art*. IEEE Transactions on Industrial Informatics, 15(4), 2405–2415.
4. Fuller, A., Fan, Z., Day, C., & Barlow, C. (2020). *Digital Twin: Enabling Technologies, Challenges and Open Research*. IEEE Access, 8, 108952–108971.
5. Perno, M., Hvam, L., & Haug, A. (2022). *Implementation of digital twins in the process industry: A systematic literature review of enablers and barriers*. Computers in Industry, 134, 103558.
6. Åström, K. J., & Hägglund, T. (2006). *Advanced PID Control*. ISA — The Instrumentation, Systems, and Automation Society.
