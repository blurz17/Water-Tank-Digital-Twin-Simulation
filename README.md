# Water-Tank-Digital-Twin-Simulation

### Project 4: Water Tank Level and Pump Control Digital Twin (Process Control)

Complete **Explicit Hardware-in-the-Loop (HIL)** Digital Twin linking a **simplified ~95-line ESP32 C++ circuit in Wokwi** directly over **bi-directional MQTT** to a **Python RK4 Mass-Balance Digital Twin** ($A\frac{dh}{dt} = Q_{\text{in}} - k\sqrt{h}$), with **both** a rich **Python Interactive Studio (`http://localhost:8050`)** and a **Node-RED Animated Tank SVG Dashboard (`http://localhost:1880/dashboard/water-tank`)**, plus **Print-Ready Word (`.docx`) and PDF (`.pdf`) Academic Reports**.

---

## Print-Ready Academic Reports (`docs/`)

| Deliverable | File Path | Description |
| :--- | :--- | :--- |
| **Editable Word Report (`.docx`)** | `docs/Water_Tank_Digital_Twin_Report.docx` | Ready for printing — fill in `[Student Name]`, `[Student ID]`, and `[University]` on the Cover Page and print! |
| **Print-Ready A4 PDF (`.pdf`)** | `docs/Water_Tank_Digital_Twin_Report.pdf` | Clean white-background A4 PDF (Abstract, Literature Review & Related-Work Comparison Table, Architecture, Wiring Schematic, Math Model, C++ & Python Codes, Demo Results, Conclusion, IEEE References) |
| **Markdown Report** | `docs/PROJECT_REPORT_AND_DOCS.md` | Full web-viewable academic report |
| **Egyptian-Arabic Study & Defense Guide (PDF & MD)** | `docs/SHARH_EL_MASHROO3_BEL_MASRY.pdf` / `.md` | Concise 4-page RTL study guide explaining hardware, pins, protocols, C++ line-by-line, and Digital Twin |

---

## Visual Overview & Diagrams

### 1. Python Interactive Digital Twin Studio (`http://localhost:8050`)
*Explicit two-way MQTT link to Wokwi ESP32 (`broker.emqx.io`), live RX/TX packet inspector, live PID gain tuning, 120-second PID vs. On/Off "What-If" Strategy Race, and 1-click CSV export.*
![Python Digital Twin Studio](docs/screenshots/python_dashboard_studio.png)

### 2. Five-Layer Digital Twin System Architecture & ESP32 Wiring Schematic
| Five-Layer Bi-Directional Architecture | ESP32 Hardware Wiring Diagram |
| :---: | :---: |
| ![Architecture](docs/figures/architecture_diagram_print.png) | ![Wiring](docs/figures/wiring_diagram_print.png) |

### 3. Node-RED Animated SVG Dashboard (`http://localhost:1880/dashboard/water-tank`)
![Node-RED Dashboard](docs/screenshots/dashboard_live_pid.png)

### 4. Closed-Loop Benchmark Plots (Twin vs. Real Step Response & PID vs. On/Off)
| Twin vs. Real Step Response | PID vs. On/Off Control & Pump Duty |
| :---: | :---: |
| ![Twin vs Real](python-twin/results/1_twin_vs_real_step_response.png) | ![PID vs OnOff](python-twin/results/2_pid_vs_onoff_comparison.png) |

---

## Project Folder Structure (Each Tool in Its Own Folder on `E:`)

| Folder | Key Files | Purpose |
| :--- | :--- | :--- |
| **`wokwi-simulator/`** | `project/sketch/sketch.ino`, `project/diagram.json`, `project/libraries.txt` | **Simplified ~95-line ESP32 C++ firmware** (needs **only 1 library: `PubSubClient`**) + visual wired circuit (`HC-SR04`, Float Switch, Flow Pot, Pump/Valve/Alarm LEDs) |
| **`python-dashboard/`** | `app.py`, `templates/index.html`, `start-python-dashboard.bat` | **Rich Python Interactive Web Dashboard (`http://localhost:8050`)** with live Wokwi MQTT wire inspector, PID tuner, 120s PID-vs-On/Off What-If Race, and CSV export |
| **`python-twin/`** | `digital_twin_engine.py`, `run_experiments_and_plots.py` | **Explicit Wokwi-linked RK4 Mass-Balance Digital Twin** ($A\frac{dh}{dt} = Q_{\text{in}} - k\sqrt{h}$) — no fake sensor values inside Python |
| **`node-red/`** | `data/flows.json`, `start-node-red.bat` | **Standalone Node-RED + Embedded Aedes MQTT Broker (`1883`) + Animated Tank SVG Dashboard** |
| **`node-red-mcp/`** | `package.json` | Local Node-RED MCP server integration |
| **`docs/`** | `Water_Tank_Digital_Twin_Report.docx`, `Water_Tank_Digital_Twin_Report.pdf`, `figures/` | Print-ready Word & PDF academic reports and 300-DPI white-background figures |

---

## Quick Start (Explicit Wokwi Hardware <-> Python & Node-RED)

1. **Run the Wokwi ESP32 Hardware Circuit:**
   - Open https://wokwi.com/projects/new/esp32
   - Paste `wokwi-simulator/project/sketch/sketch.ino` into `sketch.ino`
   - Paste `wokwi-simulator/project/diagram.json` into `diagram.json`
   - In **Library Manager**, add **only 1 library: `PubSubClient`**
   - Click **`▶ Start Simulation`** — drag the Ultrasonic slider, turn the Flow Potentiometer, or flip the Float Switch!

2. **Open the Python Interactive Digital Twin Studio (`http://localhost:8050`):**
   - Double-click `python-dashboard/start-python-dashboard.bat`
   - Watch the top-right badge turn **`🟢 WOKWI ESP32 CONNECTED (LIVE MQTT)`** as live JSON packets arrive from Wokwi and Python sends validated Pump PWM commands back to Wokwi's Green Pump LED!

3. **Open the Node-RED Animated Tank Dashboard (`http://localhost:1880/dashboard/water-tank`):**
   - Double-click `node-red/start-node-red.bat`
