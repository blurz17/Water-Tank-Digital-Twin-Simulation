# Water-Tank-Digital-Twin-Simulation

### Project 4: Water Tank Level and Pump Control Digital Twin

Complete **Software-in-the-Loop (SIL) & Hardware-in-the-Loop (HIL)** Digital Twin implementation installed 100% on the **`E:` drive**, with each layer in its own dedicated folder.

---

## Live System Screenshots & Experimental Results

### 1. Live Guided Digital Twin Dashboard — Normal PID Operation & 90s "What-If" Validation
*(Notice the live bottom graph transitioning from On/Off oscillation ripples on the left to smooth flat PID tracking on the right!)*
![Live Digital Twin Dashboard - PID Mode](docs/screenshots/dashboard_live_pid.png)

### 2. Real-Time Leak / Fault Detection via Digital Twin Residual
*(When an unexpected tank leak is triggered, the Real Tank drops below the Digital Twin's mass-balance prediction and triggers an automatic fault alert.)*
![Digital Twin Leak Detection](docs/screenshots/dashboard_leak_detected.png)

### 3. Node-RED Visual Flow Architecture & Embedded Aedes MQTT Broker
![Node-RED Flow Editor](docs/screenshots/nodered_flow_editor.png)

### 4. Automated Benchmark Plots (Twin vs. Real Step Response & PID vs. On/Off)
| Twin vs. Real Step Response | PID vs. On/Off Control & Pump Duty |
| :---: | :---: |
| ![Twin vs Real](python-twin/results/1_twin_vs_real_step_response.png) | ![PID vs OnOff](python-twin/results/2_pid_vs_onoff_comparison.png) |

---

## 1. Where All Code, Flows, Plots & Documentation Are Located

| Component / Layer | Exact File / Folder Path on `E:` | Purpose |
| :--- | :--- | :--- |
| **Full Academic Report & Docs** | `docs/PROJECT_REPORT_AND_DOCS.md` | Complete report matching Section 2 requirements (*Introduction, Literature Review, Architecture, Hardware Design, Modelling, Codes, Demo Results, Conclusion, References*) |
| **ESP32 Firmware (C++ / Arduino)** | `wokwi-simulator/project/sketch/sketch.ino` | Edge firmware: JSN-SR04T ultrasonic filtering, YF-S201 pulse counter, Float Switch 92 cm safety interlock, PID & On/Off pump PWM control, SSD1306 OLED, Wi-Fi + MQTT |
| **Wokwi Circuit Wiring Diagram** | `wokwi-simulator/project/diagram.json` | Complete Wokwi circuit schematic (ESP32, HC-SR04/JSN-SR04T, Float Switch, Flow Pot, SSD1306 OLED, Pump/Valve/Alarm LEDs) |
| **Wokwi Simulator Config** | `wokwi-simulator/project/wokwi.toml` | Wokwi CLI & MCP firmware configuration |
| **Python Digital Twin Engine** | `python-twin/digital_twin_engine.py` | Real-time 5 Hz RK4 solver for $A\frac{dh}{dt} = Q_{\text{in}} - k\sqrt{h}$, Virtual Physical Tank + Edge emulator, What-If 90s predictor, and MQTT bridge |
| **Automated Demo Benchmarks & Plots** | `python-twin/run_experiments_and_plots.py` | Generates Step-Response (Twin vs. Real), PID vs. On/Off comparison plots, and duty-cycle CSV metrics |
| **Generated Plots & CSV Results** | `python-twin/results/` | `1_twin_vs_real_step_response.png`, `2_pid_vs_onoff_comparison.png`, `demo_kpi_summary.csv`, `pid_run_log.csv`, `onoff_run_log.csv` |
| **Node-RED SCADA Flows & Broker** | `node-red/data/flows.json` | Deployed Node-RED flow containing the embedded Aedes MQTT Broker (`1883`), animated SCADA Tank/Pump/Valve Mimic, Water Tank gauges, live charts, and What-If controls |

---

## 2. How to Run the Full System Anytime (2 Clicks)

1. **Start Node-RED + Embedded MQTT Broker (`localhost:1880` & `localhost:1883`):**
   - Double-click `node-red/start-node-red.bat`
   - Open the live SCADA Dashboard in your browser: **`http://localhost:1880/dashboard/water-tank`**
   - *(Optional)* Open the Node-RED Flow Editor to inspect all visual nodes: **`http://localhost:1880`**

2. **Start the Python Digital Twin & Closed-Loop Plant Engine:**
   - Double-click `python-twin/start-twin-engine.bat`
   - Streams 5 Hz real-time closed-loop tank physics and Digital Twin predictions over MQTT to the dashboard.

3. **Re-generate Report Plots & CSV Tables:**
   ```powershell
   .\python-twin\.venv\Scripts\python.exe .\python-twin\run_experiments_and_plots.py
   ```

4. **Test Hardware Circuit in Wokwi (Browser or Wokwi CLI/MCP):**
   - Copy `wokwi-simulator/project/diagram.json` and `wokwi-simulator/project/sketch/sketch.ino` into https://wokwi.com (or run `wokwi-simulator/bin/wokwi-cli.exe` inside `wokwi-simulator/project`).
