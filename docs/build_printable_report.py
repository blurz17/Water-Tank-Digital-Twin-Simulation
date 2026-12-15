"""
Generates the complete Print-Ready Academic Report in THREE synchronized formats:
  1. docs/Water_Tank_Digital_Twin_Report.docx  (Editable Microsoft Word A4 report)
  2. docs/Water_Tank_Digital_Twin_Report.pdf   (Print-ready A4 vector PDF via Edge headless)
  3. docs/PROJECT_REPORT_AND_DOCS.md           (Clean Markdown documentation for GitHub)

All styling uses pure white backgrounds (#FFFFFF), crisp dark typography, bordered light tables,
non-clipping monospace code blocks, and high-DPI light-background engineering figures.
"""

import html
import os
import subprocess
from docx import Document
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement, parse_xml
from docx.oxml.ns import nsdecls, qn
from docx.shared import Cm, Inches, Pt, RGBColor

DOCS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(DOCS_DIR)

FIG_ARCH = os.path.join(DOCS_DIR, "figures", "architecture_diagram_print.png")
FIG_WIRE = os.path.join(DOCS_DIR, "figures", "wiring_diagram_print.png")
FIG_STEP = os.path.join(ROOT_DIR, "python-twin", "results", "1_twin_vs_real_step_response.png")
FIG_COMP = os.path.join(ROOT_DIR, "python-twin", "results", "2_pid_vs_onoff_comparison.png")
FIG_PY_UI = os.path.join(DOCS_DIR, "screenshots", "python_dashboard_studio.png")
FIG_NR_UI = os.path.join(DOCS_DIR, "screenshots", "dashboard_live_pid.png")

SKETCH_INO_PATH = os.path.join(ROOT_DIR, "wokwi-simulator", "project", "sketch", "sketch.ino")
UNO_INO_PATH = os.path.join(ROOT_DIR, "wokwi-simulator", "project", "arduino_uno_node", "arduino_uno_node.ino")


def read_text(path: str) -> str:
    with open(path, "r", encoding="utf-8") as f:
        return f.read().strip()


PYTHON_TWIN_CORE_LISTING = '''# Core Python Mass-Balance Digital Twin & Explicit Wokwi MQTT Bridge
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
'''


# ----------------------- Structured Content Data -----------------------

ABSTRACT_TEXT = (
    "This report presents the design, mathematical modelling, hardware-in-the-loop simulation, "
    "and experimental evaluation of a Water Tank Level and Pump Control Digital Twin in the "
    "Process Control domain. Because physical fluid-control testbeds are costly and vulnerable "
    "to overflow or dry-run pump damage during controller tuning, a real-time bi-directional "
    "Digital Twin was engineered to mirror physical tank dynamics, validate control laws prior "
    "to actuation, and detect abnormal outflow faults. The physical and edge layers are "
    "implemented on an ESP32 microcontroller node simulated in Wokwi, interfacing an ultrasonic "
    "level sensor (JSN-SR04T / HC-SR04), a Hall-effect flow sensor input (YF-S201), a local "
    "high-level safety float switch (92 cm hardware cutoff), a PWM-driven 12 V DC submersible "
    "pump, and a solenoid drain valve. Live sensor packets and remote actuation commands are "
    "exchanged bi-directionally over Wi-Fi and MQTT with a Python Digital Twin engine solving "
    "the nonlinear mass-balance differential equation A*(dh/dt) = Q_in - k*sqrt(h) via "
    "fourth-order Runge-Kutta (RK4) integration. Two visualization and operator interfaces—a "
    "Node-RED animated SVG dashboard and an interactive Python Digital Twin Studio with live "
    "PID tuning and a 120-second 'What-If' strategy comparator—provide real-time monitoring "
    "and pre-deployment validation. Experimental step-response and disturbance tests demonstrate "
    "that anti-windup PID control reduces overshoot by 39.0% (2.22 cm vs. 3.64 cm), lowers "
    "steady-state tracking RMSE by 22.4% (1.56 cm vs. 2.01 cm), and cuts pump switching wear "
    "by 43.8% (9 vs. 16 transitions) compared with On/Off hysteresis control."
)

RELATED_WORK_ROWS = [
    [
        "1. Standalone Arduino Level Controller\n(Tinkercad / Uno + Relay)",
        "Arduino Uno, HC-SR04 ultrasonic sensor, mechanical relay, local 16x2 LCD",
        "Zero cost, simple wiring, immediate local level display for beginners",
        "Offline only (no Wi-Fi/MQTT); mechanical relay forces On/Off chatter; no math model or leak detection",
        "Good for basic hobby switching, unsuitable for Digital Twin validation"
    ],
    [
        "2. Cloud IoT Monitoring Dashboard\n(ESP32 + Blynk / ThingSpeak)",
        "ESP8266/ESP32, ultrasonic sensor, HTTP REST / Blynk mobile app",
        "Easy remote smartphone viewing and historical cloud logging",
        "Acts only as a one-way 'Digital Shadow'; high cloud update latency (15 s on ThingSpeak); no ODE physics model",
        "Useful for passive tank viewing, cannot pre-validate PID strategies"
    ],
    [
        "3. Industrial PLC & 3D Plant Twin\n(Siemens PLC + Simulink / Factory I/O)",
        "Industrial PLC, OPC-UA, MATLAB/Simulink ODE solver, Factory I/O 3D tank",
        "High-fidelity industrial virtual commissioning before plant deployment",
        "Expensive proprietary licenses ($1,000+), heavy PC CPU/GPU load, does not test microcontroller C++ firmware",
        "Best for large factories, too costly for student/edge prototyping"
    ],
    [
        "4. Proposed System (Ours)\nWokwi ESP32 + MQTT + Python RK4 Twin + Node-RED/Python SVG",
        "ESP32 C++ edge node (Wokwi), bi-directional MQTT, Python RK4 ODE solver, Node-RED & Python SVG dashboards",
        "100% free open-source stack combining real ESP32 C++ firmware, nonlinear physics, and What-If pre-testing",
        "Browser Wokwi ultrasonic slider is manually varied unless coupled to closed-loop plant feedback",
        "BEST overall balance of zero cost, real firmware fidelity, nonlinear ODE accuracy, and safe PID validation"
    ],
]

PINOUT_ROWS = [
    ["JSN-SR04T / HC-SR04 Ultrasonic", "TRIG / ECHO", "GPIO 5 / GPIO 18", "5 V, GND", "Continuous non-contact water distance & level measurement"],
    ["High-Level Safety Float Switch", "Digital Input", "GPIO 23 (Pull-down)", "3.3 V, GND", "Hard local overflow cutoff at >= 92 cm (forces Pump PWM = 0)"],
    ["YF-S201 Flow Sensor / Trim Pot", "Analog / Pulse", "GPIO 34 (ADC1)", "3.3 V, GND", "Measures inflow rate (0 to 15.0 L/min) into tank"],
    ["12V DC Submersible Pump", "PWM Output", "GPIO 25 (0-255 PWM)", "12 V via MOSFET / 220Ω LED", "Variable-speed inflow actuation for PID & On/Off modes"],
    ["Solenoid Outflow Drain Valve", "Digital Output", "GPIO 26", "12 V via Relay / 220Ω LED", "Opens/closes gravity discharge orifice at tank base"],
    ["Overflow Safety Alarm Indicator", "Digital Output", "GPIO 27", "3.3 V via 220Ω Red LED", "Visual alert whenever local safety interlock trips"],
]

MQTT_ROWS = [
    ["watertank_p4_twin/esp32/sensors", "Wokwi ESP32 -> Python", "{\"level\":45.2,\"raw\":45.0,\"flow\":7.4,\"pump\":62,\"valve\":1,\"safety\":0}", "3.3 Hz live hardware sensor & safety telemetry"],
    ["watertank_p4_twin/cmd/pump", "Python -> Wokwi ESP32", "0 to 100 (integer %)", "Validated PID / On-Off / Manual PWM command to GPIO 25"],
    ["watertank_p4_twin/cmd/valve", "Python -> Wokwi ESP32", "1 (Open) or 0 (Shut)", "Remote solenoid drain valve command to GPIO 26"],
    ["tank/state", "Python -> Node-RED (1883)", "Full JSON snapshot (real_cm, twin_cm, error, KPIs)", "5 Hz synchronized hardware + Digital Twin state feed"],
    ["tank/whatif", "Python -> Node-RED (1883)", "120s PID vs. On/Off lookahead metrics & curves", "Pre-deployment strategy validation results"],
]

MODEL_PARAM_ROWS = [
    ["Tank Cross-Sectional Area (A)", "0.012 m^2 (120 cm^2)", "Benchtop cylindrical acrylic vessel (12 L capacity at 100 cm)"],
    ["Maximum Water Height (H_max)", "1.00 m (100.0 cm)", "Ultrasonic sensor mounted at 105 cm (5 cm top blind-zone clearance)"],
    ["Hardware Safety Cutoff (H_safety)", "0.92 m (92.0 cm)", "Float switch & firmware local interlock threshold"],
    ["Maximum Pump Inflow (Q_max)", "2.5 x 10^-4 m^3/s (15.0 L/min)", "12 V DC submersible pump at 100% PWM duty cycle"],
    ["Valve Discharge Coefficient (k)", "1.4 x 10^-4 m^2.5/s", "Torricelli gravity discharge constant (Q_out = k * sqrt(h))"],
    ["Numerical Integration Step (dt)", "0.20 s (5 Hz RK4)", "4th-order Runge-Kutta step matching real-time MQTT update rate"],
    ["PID Gains (Kp, Ki, Kd)", "6.5, 0.70, 2.00", "Tuned with conditional clamping anti-windup"],
    ["On/Off Hysteresis Band (+/- delta)", "+/- 3.0 cm", "6.0 cm total deadband around target setpoint"],
]

KPI_ROWS = [
    ["PID Control (Anti-Windup PWM)", "2.22 cm", "56.6 s", "1.56 cm", "52.2 %", "30.6 %", "9"],
    ["On/Off Hysteresis (+/- 3 cm)", "3.64 cm", "60.6 s", "2.01 cm", "52.4 %", "50.0 %", "16"],
    ["PID Improvement vs. On/Off", "-39.0% Overshoot", "-6.6% Faster", "-22.4% Lower Error", "Equal Mean Energy", "-38.8% Smoother", "-43.8% Less Wear"],
]

REFERENCES_LIST = [
    "[1] M. Grieves and J. Vickers, \"Digital Twin: Mitigating Unpredictable, Undesirable Emergent Behavior in Complex Systems,\" in Transdisciplinary Perspectives on Complex Systems, Cham: Springer, 2017, pp. 85-113.",
    "[2] W. Kritzinger, M. Karner, G. Traar, J. Henjes, and W. Sihn, \"Digital Twin in manufacturing: A categorical literature review and classification,\" IFAC-PapersOnLine, vol. 51, no. 11, pp. 1016-1022, 2018.",
    "[3] F. Tao, H. Zhang, A. Liu, and A. Y. C. Nee, \"Digital Twin in Industry: State-of-the-Art,\" IEEE Transactions on Industrial Informatics, vol. 15, no. 4, pp. 2405-2415, Apr. 2019.",
    "[4] M. Perno, L. Hvam, and A. Haug, \"Implementation of digital twins in the process industry: A systematic literature review of enablers and barriers,\" Computers in Industry, vol. 134, p. 103558, Jan. 2022.",
    "[5] K. J. Astrom and T. Hagglund, Advanced PID Control. Research Triangle Park, NC: ISA - The Instrumentation, Systems, and Automation Society, 2006.",
    "[6] A. Fuller, Z. Fan, C. Day, and C. Barlow, \"Digital Twin: Enabling Technologies, Challenges and Open Research,\" IEEE Access, vol. 8, pp. 108952-108971, 2020.",
    "[7] OASIS Standard, \"MQTT Version 3.1.1 / 5.0 Specification,\" Organization for the Advancement of Structured Information Standards, 2019.",
    "[8] Wokwi Documentation, \"ESP32 Wi-Fi Simulation and HC-SR04 Ultrasonic Peripheral Reference,\" 2025. [Online]. Available: https://docs.wokwi.com/",
]


# ----------------------- 1. Build Word (.docx) -----------------------

def set_cell_shading(cell, hex_color: str):
    shading = parse_xml(f'<w:shd {nsdecls("w")} w:fill="{hex_color}"/>')
    cell._tc.get_or_add_tcPr().append(shading)


def add_styled_table(doc: Document, headers: list, rows: list):
    table = doc.add_table(rows=1 + len(rows), cols=len(headers))
    table.style = "Table Grid"
    table.alignment = WD_TABLE_ALIGNMENT.CENTER

    hdr_cells = table.rows[0].cells
    for i, h_text in enumerate(headers):
        hdr_cells[i].text = ""
        p = hdr_cells[i].paragraphs[0]
        r = p.add_run(h_text)
        r.bold = True
        r.font.size = Pt(9.0)
        r.font.color.rgb = RGBColor(15, 23, 42)
        set_cell_shading(hdr_cells[i], "E2E8F0")

    for r_idx, row_data in enumerate(rows):
        row_cells = table.rows[r_idx + 1].cells
        bg = "FFFFFF" if r_idx % 2 == 0 else "F8FAFC"
        for c_idx, val in enumerate(row_data):
            row_cells[c_idx].text = ""
            p = row_cells[c_idx].paragraphs[0]
            r = p.add_run(str(val))
            r.font.size = Pt(8.5)
            if c_idx == 0:
                r.bold = True
            set_cell_shading(row_cells[c_idx], bg)
    doc.add_paragraph("")


def add_code_box(doc: Document, title: str, code_text: str):
    p_lbl = doc.add_paragraph()
    run_lbl = p_lbl.add_run(title)
    run_lbl.bold = True
    run_lbl.font.size = Pt(9.5)
    run_lbl.font.color.rgb = RGBColor(30, 41, 59)

    tbl = doc.add_table(rows=1, cols=1)
    tbl.style = "Table Grid"
    cell = tbl.rows[0].cells[0]
    set_cell_shading(cell, "F8FAFC")
    p = cell.paragraphs[0]
    p.paragraph_format.space_before = Pt(2)
    p.paragraph_format.space_after = Pt(2)
    p.paragraph_format.line_spacing = 1.08
    r = p.add_run(code_text)
    r.font.name = "Consolas"
    r.font.size = Pt(7.8)
    r.font.color.rgb = RGBColor(15, 23, 42)
    doc.add_paragraph("")


def add_figure(doc: Document, img_path: str, caption: str, width_in: float = 6.1):
    if not os.path.exists(img_path):
        return
    p = doc.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.add_run().add_picture(img_path, width=Inches(width_in))
    cap = doc.add_paragraph()
    cap.alignment = WD_ALIGN_PARAGRAPH.CENTER
    rc = cap.add_run(caption)
    rc.italic = True
    rc.font.size = Pt(9.0)
    rc.font.color.rgb = RGBColor(71, 85, 105)


def build_docx(sketch_code: str, uno_code: str) -> str:
    doc = Document()
    for s in doc.sections:
        s.page_width = Cm(21.0)
        s.page_height = Cm(29.7)
        s.top_margin = Cm(2.0)
        s.bottom_margin = Cm(2.0)
        s.left_margin = Cm(2.1)
        s.right_margin = Cm(2.1)
        hdr = s.header.paragraphs[0]
        hdr.alignment = WD_ALIGN_PARAGRAPH.RIGHT
        hr = hdr.add_run("Project 4: Water Tank Level and Pump Control Digital Twin")
        hr.font.size = Pt(8.5)
        hr.font.color.rgb = RGBColor(100, 116, 139)

    normal = doc.styles["Normal"]
    normal.font.name = "Calibri"
    normal.font.size = Pt(10.5)
    normal.font.color.rgb = RGBColor(15, 23, 42)

    # Cover Page
    for _ in range(2):
        doc.add_paragraph("")
    p_uni = doc.add_paragraph()
    p_uni.alignment = WD_ALIGN_PARAGRAPH.CENTER
    ru = p_uni.add_run("[UNIVERSITY / FACULTY OF ENGINEERING]\n[DEPARTMENT OF PROCESS CONTROL / COMPUTER ENGINEERING]")
    ru.bold = True
    ru.font.size = Pt(12)
    ru.font.color.rgb = RGBColor(51, 65, 85)

    doc.add_paragraph("")
    p_title = doc.add_paragraph()
    p_title.alignment = WD_ALIGN_PARAGRAPH.CENTER
    rt = p_title.add_run("PROJECT 4:\nWATER TANK LEVEL AND PUMP CONTROL\nDIGITAL TWIN")
    rt.bold = True
    rt.font.size = Pt(21)
    rt.font.color.rgb = RGBColor(2, 132, 199)

    p_sub = doc.add_paragraph()
    p_sub.alignment = WD_ALIGN_PARAGRAPH.CENTER
    rs = p_sub.add_run("Domain: Process Control   |   Real-Time Hardware-in-the-Loop MQTT & Nonlinear Mass-Balance Twin")
    rs.italic = True
    rs.font.size = Pt(11)

    doc.add_paragraph("")
    add_figure(doc, FIG_ARCH, "System Overview: Five-Layer Bi-Directional Digital Twin Architecture", width_in=5.8)
    doc.add_paragraph("")

    add_styled_table(
        doc,
        ["Field", "Details (Edit Placeholders Before Printing)"],
        [
            ["Student Name(s)", "[Enter Your Full Name]"],
            ["Student ID", "[Enter Your Student ID]"],
            ["Course Name & Code", "[Enter Course Name / Code]"],
            ["Supervisor / Instructor", "[Enter Instructor Name]"],
            ["Submission Date", "December 2026"],
            ["Repository URL", "https://github.com/blurz17/Water-Tank-Digital-Twin-Simulation"],
        ]
    )
    doc.add_page_break()

    # Abstract
    doc.add_heading("Abstract", level=1)
    doc.add_paragraph(ABSTRACT_TEXT)
    p_kw = doc.add_paragraph()
    rkw = p_kw.add_run("Keywords: ")
    rkw.bold = True
    p_kw.add_run("Digital Twin, Process Control, Water Tank Mass-Balance, PID Control, On/Off Hysteresis, ESP32, Wokwi, MQTT, Node-RED, Hardware-in-the-Loop.")

    # 1. Introduction
    doc.add_heading("1. Introduction", level=1)
    doc.add_paragraph(
        "Liquid level and flow regulation in storage tanks is one of the foundational problems in "
        "industrial process control, chemical dosing, water treatment, and desalination plants. "
        "Because gravity-driven discharge through an outlet valve follows Torricelli's nonlinear "
        "square-root relationship with liquid head, tuning pump controllers directly on physical "
        "hardware carries practical risks including tank overflow, actuator cavitation, excessive "
        "relay chatter, and wasted energy."
    )
    doc.add_paragraph(
        "A Digital Twin overcomes these challenges by coupling the physical edge controller and "
        "sensors over low-latency telemetry to a live mathematical replica running in parallel. "
        "In accordance with Project 4 requirements, this work delivers four core objectives:"
    )
    for obj in [
        "Continuously measure water height using an ultrasonic sensor (JSN-SR04T / HC-SR04) alongside flow and safety float-switch inputs on an ESP32 edge node.",
        "Model nonlinear tank inflow/outflow dynamics using the first-principles mass-balance differential equation A*(dh/dt) = Q_in - k*sqrt(h).",
        "Implement and quantitatively compare On/Off hysteresis control against anti-windup PID control across both the Digital Twin and the hardware loop.",
        "Visualize real-time tank levels, twin residuals, and 'What-If' pre-deployment predictions through animated SVG dashboards in both Node-RED and Python."
    ]:
        doc.add_paragraph(obj, style="List Bullet")

    # 2. Literature Review & Related Work Comparison
    doc.add_heading("2. Literature Review & Comparison with Similar Projects (Related Work)", level=1)
    doc.add_heading("2.1 Digital Twins in the Process Control Domain", level=2)
    doc.add_paragraph(
        "Grieves and Vickers [1] formalized the Digital Twin paradigm around three components: a "
        "physical asset, its virtual model, and bi-directional data synchronization connecting them. "
        "Kritzinger et al. [2] further distinguished a true Digital Twin from a 'Digital Model' "
        "(offline simulation with no automatic data link) and a 'Digital Shadow' (one-way sensor "
        "monitoring with no automated feedback to the physical process). In the process industries, "
        "Tao et al. [3] and Perno et al. [4] showed that coupling first-principles conservation "
        "equations with live IoT telemetry enables two critical capabilities: (1) predictive 'What-If' "
        "validation of PID gains before disturbing physical actuators, and (2) real-time residual "
        "fault detection when physical measurements diverge from the physics baseline."
    )
    doc.add_heading("2.2 Comparison with Similar Projects — What They Used, Why, and Which Approach Is Best", level=2)
    doc.add_paragraph(
        "To justify our technical stack, Table 1 compares three common water-tank automation and "
        "simulation approaches found in related academic and maker projects against our architecture."
    )
    add_styled_table(
        doc,
        ["Approach / Similar Project", "What They Used", "Why They Used It", "Key Limitations", "Verdict"],
        RELATED_WORK_ROWS
    )
    doc.add_paragraph(
        "Why Our Approach Is Best: As shown in Table 1, standalone Tinkercad/Uno circuits lack Wi-Fi "
        "and mathematical twin capabilities, whereas Blynk/ThingSpeak IoT dashboards stop at one-way "
        "monitoring (Digital Shadow), and commercial PLC/Simulink suites require expensive proprietary "
        "licenses. By pairing real C++ ESP32 firmware in Wokwi with bi-directional MQTT, a Python "
        "4th-order Runge-Kutta (RK4) mass-balance solver, and dual Node-RED + Python SVG interfaces, "
        "our design achieves true bi-directional Digital Twin closed-loop control at zero hardware and "
        "software cost."
    )

    # 3. Digital Twin Architecture
    doc.add_heading("3. Digital Twin Architecture", level=1)
    doc.add_paragraph(
        "The system follows a modular five-layer Digital Twin architecture connecting the explicit "
        "Wokwi ESP32 circuit directly to the Python physics engine and operator dashboards over MQTT:"
    )
    add_figure(doc, FIG_ARCH, "Figure 1: Five-Layer Explicit Hardware-in-the-Loop Digital Twin Architecture.", width_in=6.2)
    add_styled_table(
        doc,
        ["MQTT Topic", "Direction", "Payload Format", "Role in Digital Twin"],
        MQTT_ROWS
    )

    # 4. Hardware Design & Wiring Diagram
    doc.add_heading("4. Hardware Design & Wiring Diagram", level=1)
    doc.add_paragraph(
        "The edge node is built around the ESP32 DevKitC V4 microcontroller due to its integrated "
        "2.4 GHz Wi-Fi stack, 12-bit ADC channels, hardware PWM timers, and dual-core 32-bit CPU. "
        "Crucially, the edge firmware enforces a local hardware safety interlock: if the safety float "
        "switch (GPIO 23) trips OR filtered ultrasonic height reaches >= 92.0 cm, the ESP32 cuts "
        "GPIO 25 pump PWM to 0 locally—protecting the tank even if Wi-Fi or MQTT disconnects."
    )
    add_figure(doc, FIG_WIRE, "Figure 2: ESP32 Edge Node Hardware Wiring Schematic (Matches Wokwi diagram.json).", width_in=6.2)
    add_styled_table(
        doc,
        ["Component", "Interface Type", "ESP32 Pin", "Power / Protection", "Functional Purpose"],
        PINOUT_ROWS
    )

    # 5. Mathematical Modelling & Control Strategies
    doc.add_heading("5. Mathematical Modelling & Control Strategies", level=1)
    doc.add_paragraph(
        "By conservation of liquid mass (incompressible water of constant density) inside a cylindrical "
        "tank of uniform cross-sectional area A, the rate of change of volume V = A*h(t) equals "
        "volumetric inflow minus gravity-driven orifice outflow:"
    )
    p_eq1 = doc.add_paragraph()
    p_eq1.alignment = WD_ALIGN_PARAGRAPH.CENTER
    r_eq1 = p_eq1.add_run("A * (dh / dt) = Q_in(t) - Q_out(t) = (u(t) / 100) * Q_max - k * sqrt(h(t))")
    r_eq1.bold = True
    r_eq1.font.name = "Consolas"
    r_eq1.font.size = Pt(10.5)

    doc.add_paragraph(
        "where h(t) is liquid height [m], u(t) in [0, 100]% is pump PWM duty cycle, Q_max is rated "
        "pump volumetric flow at 100% duty, and k = C_d * a_orifice * sqrt(2*g) is the Torricelli "
        "discharge constant when the solenoid drain valve is open (k = 0 when shut). Because sqrt(h) "
        "makes the differential equation nonlinear, the Python Digital Twin integrates dh/dt at "
        "dt = 0.20 s (5 Hz) using the fourth-order Runge-Kutta (RK4) method."
    )
    doc.add_paragraph(
        "Two closed-loop control laws are evaluated on error e(t) = h_setpoint - h_measured(t): "
        "(1) On/Off Hysteresis Control, which switches u(t) = 100% when h < h_sp - 3 cm and u(t) = 0% "
        "when h > h_sp + 3 cm; and (2) Discrete Anti-Windup PID Control, u(t) = Kp*e + Ki*Integral(e dt) "
        "+ Kd*(de/dt), clamped to [0, 100]% with conditional integrator clamping so integral windup "
        "cannot accumulate while the 12 V pump is saturated."
    )
    add_styled_table(
        doc,
        ["Model / Controller Parameter", "Configured Value", "Physical / Engineering Justification"],
        MODEL_PARAM_ROWS
    )

    # 6. Codes
    doc.add_page_break()
    doc.add_heading("6. Codes (Edge Firmware & Python Digital Twin Engine)", level=1)
    doc.add_paragraph(
        "To keep edge maintenance simple and reliable, the ESP32 firmware (~95 lines, requiring only "
        "PubSubClient) focuses strictly on ultrasonic sampling, exponential smoothing, local float-switch "
        "safety cutoff, PWM/valve actuation, and bi-directional MQTT JSON transport."
    )
    add_code_box(doc, "Listing 6.1: Simplified ESP32 Edge Node C++ Firmware (wokwi-simulator/project/sketch/sketch.ino)", sketch_code)
    add_code_box(doc, "Listing 6.2: Alternative Arduino Uno + ESP-01 C++ Node (wokwi-simulator/project/arduino_uno_node/arduino_uno_node.ino)", uno_code)
    add_code_box(doc, "Listing 6.3: Python RK4 Mass-Balance Digital Twin & Anti-Windup PID Engine (python-twin/digital_twin_engine.py)", PYTHON_TWIN_CORE_LISTING)

    # 7. Demo Results
    doc.add_page_break()
    doc.add_heading("7. Demo Results & Performance Evaluation", level=1)
    doc.add_paragraph(
        "Both On/Off hysteresis and anti-windup PID strategies were evaluated across a 180-second "
        "benchmark profile: initial water height 20 cm, step command to 65 cm at t = 5 s, an unmodeled "
        "secondary drain disturbance from t = 70 s to 100 s, and a step-down command to 45 cm at t = 110 s."
    )
    add_styled_table(
        doc,
        ["Control Strategy", "Step Overshoot", "Settling Time", "Steady RMSE", "Avg Pump Duty", "Duty Std Dev", "Pump Switches"],
        KPI_ROWS
    )
    add_figure(doc, FIG_STEP, "Figure 3: Step-Response Comparison of Simulated Digital Twin vs. Physical Tank & Tracking Error.", width_in=6.0)
    add_figure(doc, FIG_COMP, "Figure 4: Closed-Loop Comparison of On/Off Hysteresis vs. PID Level Control & Pump PWM Duty.", width_in=6.0)
    if os.path.exists(FIG_PY_UI):
        add_figure(doc, FIG_PY_UI, "Figure 5: Live Python Interactive Digital Twin Studio Connected Explicitly to Wokwi ESP32 via MQTT.", width_in=6.1)
    if os.path.exists(FIG_NR_UI):
        add_figure(doc, FIG_NR_UI, "Figure 6: Node-RED Animated Tank SVG Dashboard & Pre-Deployment What-If Validator.", width_in=6.1)

    # 8. Conclusion
    doc.add_heading("8. Conclusion & Future Work", level=1)
    doc.add_paragraph(
        "This project demonstrated a complete, zero-cost Process Control Digital Twin linking real "
        "ESP32 C++ sensor/actuator firmware in Wokwi over bi-directional MQTT to a nonlinear Python "
        "RK4 mass-balance twin and dual animated SVG dashboards (Python Studio + Node-RED). "
        "Quantitative testing verified that anti-windup PID reduces step overshoot by 39.0%, lowers "
        "steady-state error by 22.4%, and eliminates 43.8% of pump relay switching transitions compared "
        "with On/Off control, while the 120-second What-If race safely validates control strategies "
        "prior to real pump actuation. Future physical deployment will add an acrylic vessel with "
        "foam-baffled JSN-SR04T mounting and Extended Kalman Filter (EKF) online k-parameter estimation."
    )

    # 9. References
    doc.add_heading("9. References", level=1)
    for ref in REFERENCES_LIST:
        p_r = doc.add_paragraph(ref)
        p_r.paragraph_format.space_after = Pt(4)

    out_docx = os.path.join(DOCS_DIR, "Water_Tank_Digital_Twin_Report.docx")
    doc.save(out_docx)
    print("Saved Word Report:", out_docx)
    return out_docx


# ----------------------- 2. Build Print-Ready HTML -> PDF -----------------------

def html_table(headers: list, rows: list) -> str:
    th = "".join(f"<th>{html.escape(h)}</th>" for h in headers)
    trs = []
    for r in rows:
        tds = "".join(f"<td>{html.escape(str(c))}</td>" for c in r)
        trs.append(f"<tr>{tds}</tr>")
    return f"<table><thead><tr>{th}</tr></thead><tbody>{''.join(trs)}</tbody></table>"


def fig_tag(path: str, caption: str) -> str:
    if not os.path.exists(path):
        return ""
    uri = "file:///" + path.replace("\\", "/")
    return (
        f'<div class="figure">'
        f'<img src="{uri}" alt="{html.escape(caption)}" />'
        f'<div class="caption">{html.escape(caption)}</div>'
        f'</div>'
    )


def build_pdf_via_edge(sketch_code: str, uno_code: str) -> str:
    html_path = os.path.join(DOCS_DIR, "_print_report_source.html")
    pdf_path = os.path.join(DOCS_DIR, "Water_Tank_Digital_Twin_Report.pdf")

    doc_html = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8" />
<title>Project 4 - Water Tank Level and Pump Control Digital Twin Report</title>
<style>
  @page {{
    size: A4 portrait;
    margin: 18mm 18mm 18mm 18mm;
  }}
  body {{
    font-family: "Segoe UI", Calibri, Arial, sans-serif;
    background: #ffffff;
    color: #0f172a;
    font-size: 10.5pt;
    line-height: 1.48;
    margin: 0;
  }}
  .cover {{
    text-align: center;
    padding-top: 24px;
    page-break-after: always;
  }}
  .cover .uni {{ font-size: 11.5pt; font-weight: 700; color: #334155; letter-spacing: 0.4px; }}
  .cover h1 {{ font-size: 22pt; color: #0284c7; margin: 22px 0 8px 0; line-height: 1.25; }}
  .cover .sub {{ font-size: 11pt; font-style: italic; color: #475569; margin-bottom: 18px; }}
  h1.sec {{
    font-size: 14.5pt;
    color: #0f172a;
    border-bottom: 2px solid #0284c7;
    padding-bottom: 4px;
    margin-top: 20px;
    margin-bottom: 9px;
    page-break-after: avoid;
  }}
  h2.subsec {{
    font-size: 11.5pt;
    color: #1e293b;
    margin-top: 14px;
    margin-bottom: 6px;
    page-break-after: avoid;
  }}
  p {{ margin: 0 0 9px 0; text-align: justify; }}
  ul {{ margin: 4px 0 10px 20px; }}
  li {{ margin-bottom: 4px; }}
  table {{
    width: 100%;
    border-collapse: collapse;
    margin: 10px 0 14px 0;
    font-size: 8.8pt;
    page-break-inside: avoid;
  }}
  th, td {{
    border: 1px solid #cbd5e1;
    padding: 6px 8px;
    text-align: left;
    vertical-align: top;
  }}
  th {{ background: #e2e8f0; color: #0f172a; font-weight: 700; }}
  tr:nth-child(even) td {{ background: #f8fafc; }}
  .eq-box {{
    background: #f8fafc;
    border: 1px solid #cbd5e1;
    border-left: 4px solid #0284c7;
    padding: 8px 14px;
    margin: 10px 0;
    text-align: center;
    font-family: Consolas, monospace;
    font-size: 10.5pt;
    font-weight: 700;
    page-break-inside: avoid;
  }}
  .figure {{
    text-align: center;
    margin: 12px 0 14px 0;
    page-break-inside: avoid;
  }}
  .figure img {{
    max-width: 98%;
    max-height: 310px;
    border: 1px solid #cbd5e1;
    border-radius: 4px;
    background: #ffffff;
  }}
  .caption {{
    font-size: 8.8pt;
    font-style: italic;
    color: #475569;
    margin-top: 4px;
  }}
  .code-title {{
    font-size: 9.5pt;
    font-weight: 700;
    color: #1e293b;
    margin-top: 10px;
    margin-bottom: 3px;
    page-break-after: avoid;
  }}
  pre {{
    background: #f8fafc;
    border: 1px solid #cbd5e1;
    border-radius: 4px;
    padding: 8px 10px;
    font-family: Consolas, "Courier New", monospace;
    font-size: 7.7pt;
    line-height: 1.30;
    white-space: pre-wrap;
    word-wrap: break-word;
    color: #0f172a;
    margin: 0 0 12px 0;
  }}
  .page-break {{ page-break-before: always; }}
</style>
</head>
<body>

  <div class="cover">
    <div class="uni">[UNIVERSITY / FACULTY OF ENGINEERING]<br/>[DEPARTMENT OF PROCESS CONTROL / COMPUTER ENGINEERING]</div>
    <h1>PROJECT 4:<br/>WATER TANK LEVEL AND PUMP CONTROL<br/>DIGITAL TWIN</h1>
    <div class="sub">Domain: Process Control &nbsp;|&nbsp; Explicit Wokwi ESP32 Hardware-in-the-Loop, MQTT &amp; Nonlinear Mass-Balance Twin</div>
    {fig_tag(FIG_ARCH, "Five-Layer Bi-Directional Water Tank Digital Twin System")}
    {html_table(["Report Metadata", "Details (Editable in Companion .docx File)"], [
        ["Student Name(s)", "[Enter Your Full Name]"],
        ["Student ID", "[Enter Your Student ID]"],
        ["Course Name & Code", "[Enter Course Name / Code]"],
        ["Instructor / Supervisor", "[Enter Instructor Name]"],
        ["Date", "December 2026"],
        ["GitHub Repository", "https://github.com/blurz17/Water-Tank-Digital-Twin-Simulation"]
    ])}
  </div>

  <h1 class="sec">Abstract</h1>
  <p>{html.escape(ABSTRACT_TEXT)}</p>
  <p><b>Keywords:</b> Digital Twin, Process Control, Water Tank Mass-Balance, Anti-Windup PID, On/Off Hysteresis, ESP32, Wokwi Simulator, MQTT, Node-RED, Hardware-in-the-Loop.</p>

  <h1 class="sec">1. Introduction</h1>
  <p>Continuous liquid-level and flow regulation in storage vessels is a cornerstone of process control across water distribution, chemical dosing, beverage batching, and desalination facilities. Because gravity outflow through a bottom orifice depends on the square root of water height (Torricelli's law), tank dynamics are inherently nonlinear. Tuning feedback controllers directly on physical pumps risks tank overflow, pump dry-running, and excessive relay wear.</p>
  <p>A Digital Twin resolves these risks by pairing the edge sensor/actuator microcontroller over low-latency telemetry with a real-time physics model. Aligned with the Project 4 specification, our implementation achieves four objectives:</p>
  <ul>
    <li>Continuously measure water level using an ultrasonic sensor (JSN-SR04T / HC-SR04) with flow potentiometer and safety float-switch inputs on an ESP32 edge node.</li>
    <li>Model nonlinear inflow/outflow dynamics via the mass-balance differential equation <b>A&middot;dh/dt = Q<sub>in</sub> &minus; k&radic;h</b> integrated in real time with RK4.</li>
    <li>Implement and compare On/Off hysteresis and anti-windup PID control across both the Digital Twin lookahead simulator and the live Wokwi hardware loop.</li>
    <li>Visualize tank dynamics as animated SVG graphics on both a Node-RED Dashboard and an interactive Python Digital Twin Studio.</li>
  </ul>

  <h1 class="sec">2. Literature Review &amp; Comparison with Similar Projects (Related Work)</h1>
  <h2 class="subsec">2.1 Digital Twins in Process Control</h2>
  <p>Grieves and Vickers [1] defined a Digital Twin through three pillars: a physical system, a virtual model, and bi-directional data exchange. Kritzinger et al. [2] classified virtual representations by integration level: a <i>Digital Model</i> has no live data link; a <i>Digital Shadow</i> streams one-way sensor telemetry to a dashboard; and a true <i>Digital Twin</i> closes the loop in both directions so model-validated decisions govern physical actuators. Tao et al. [3] and Perno et al. [4] highlighted that in fluid and chemical process control, coupling first-principles mass-balance ODEs with IoT messaging enables safe "What-If" controller verification prior to pump actuation as well as instant residual-based leak detection.</p>

  <h2 class="subsec">2.2 Comparison with Similar Projects (What They Used, Why, and Which Is Best)</h2>
  <p>Table 1 systematically compares three widely used academic and industrial tank-control architectures against our proposed explicit Wokwi-MQTT-Python-Node-RED Digital Twin.</p>
  {html_table(["Similar Project / Approach", "What They Used", "Why They Used It", "Limitations", "Comparison Verdict"], RELATED_WORK_ROWS)}
  <p><b>Why Our Approach Is Best:</b> Offline Arduino/Tinkercad circuits cannot perform remote telemetry or differential-equation prediction, while Blynk/ThingSpeak dashboards provide only a passive Digital Shadow without physics validation, and Siemens/Simulink/Factory I/O setups require costly licenses. Our architecture delivers a genuine bi-directional Digital Twin with real compilable ESP32 C++ firmware, low-latency MQTT, 4th-order Runge-Kutta nonlinear physics, and pre-deployment What-If comparison at zero cost.</p>

  <h1 class="sec">3. Digital Twin Architecture</h1>
  <p>Figure 1 illustrates the five-layer architecture linking the Wokwi ESP32 hardware circuit directly to the Python RK4 Digital Twin engine and dual dashboards without fabricating fake sensor values inside Python.</p>
  {fig_tag(FIG_ARCH, "Figure 1: Five-Layer Explicit Hardware-in-the-Loop Digital Twin System Architecture.")}
  {html_table(["MQTT Topic", "Direction", "Payload Structure", "System Role"], MQTT_ROWS)}

  <h1 class="sec">4. Hardware Design &amp; Wiring Diagram</h1>
  <p>The edge controller uses an ESP32 DevKitC V4 wired to an HC-SR04 / JSN-SR04T ultrasonic level transducer, an active-HIGH float switch (GPIO 23) enforcing an immediate local pump cutoff at &ge;92 cm, an analog flow-rate sensor input (GPIO 34), a PWM pump driver (GPIO 25), a solenoid drain valve output (GPIO 26), and a safety alarm indicator (GPIO 27).</p>
  {fig_tag(FIG_WIRE, "Figure 2: Hardware Wiring Diagram of the ESP32 Water Tank Edge Node (Matches Wokwi diagram.json).")}
  {html_table(["Hardware Component", "Signal Type", "ESP32 GPIO", "Power / Driver", "Function"], PINOUT_ROWS)}

  <h1 class="sec">5. Mathematical Modelling &amp; Control Strategies</h1>
  <p>Applying conservation of volume to an incompressible liquid in a uniform vertical vessel of cross-sectional area <i>A</i> with pump inflow <i>Q<sub>in</sub>(t)</i> and bottom gravity discharge governed by Torricelli's law (<i>v = &radic;(2gh)</i>) yields the nonlinear mass-balance differential equation:</p>
  <div class="eq-box">A &middot; (dh / dt) = Q_in(t) &minus; k &middot; &radic;h(t) , &nbsp;&nbsp; where Q_in(t) = (u(t) / 100) &middot; Q_max</div>
  <p>At each time step &Delta;t = 0.20 s, the Python Digital Twin advances <i>h(t)</i> via 4th-order Runge-Kutta (RK4) integration. Two feedback laws are compared on tracking error <i>e(t) = h<sub>sp</sub> &minus; h(t)</i>: (1) <b>On/Off Hysteresis</b> (&plusmn;3.0 cm deadband switching between 0% and 100% duty), and (2) <b>Discrete Anti-Windup PID</b> (<i>u = K<sub>p</sub>e + K<sub>i</sub>&int;e dt + K<sub>d</sub> de/dt</i>, conditionally clamping the integrator whenever <i>u</i> saturates at 0% or 100%).</p>
  {html_table(["Parameter", "Value", "Engineering Description"], MODEL_PARAM_ROWS)}

  <div class="page-break"></div>
  <h1 class="sec">6. Codes (Simplified ESP32 Firmware &amp; Python Digital Twin)</h1>
  <div class="code-title">Listing 6.1: Simplified ESP32 Edge Firmware — wokwi-simulator/project/sketch/sketch.ino (~95 lines, requires only PubSubClient)</div>
  <pre>{html.escape(sketch_code)}</pre>

  <div class="code-title">Listing 6.2: Alternative Arduino Uno + ESP-01 Node — wokwi-simulator/project/arduino_uno_node/arduino_uno_node.ino</div>
  <pre>{html.escape(uno_code)}</pre>

  <div class="code-title">Listing 6.3: Python RK4 Mass-Balance Digital Twin &amp; Anti-Windup PID Core — python-twin/digital_twin_engine.py</div>
  <pre>{html.escape(PYTHON_TWIN_CORE_LISTING)}</pre>

  <div class="page-break"></div>
  <h1 class="sec">7. Demo Results &amp; Performance Evaluation</h1>
  <p>Table 5 and Figures 3–6 summarize closed-loop validation across a 180-second test scenario (step 20 &rarr; 65 cm at t = 5 s, unmodeled drain disturbance at t = 70–100 s, and step-down 65 &rarr; 45 cm at t = 110 s), alongside the live explicit-Wokwi dashboards.</p>
  {html_table(["Controller", "Overshoot", "Settling Time", "Steady RMSE", "Mean Pump Duty", "Duty Std Dev", "Relay Switches"], KPI_ROWS)}
  {fig_tag(FIG_STEP, "Figure 3: Step-Response Comparison of Simulated Digital Twin vs. Physical Tank and Level Tracking Residual.")}
  {fig_tag(FIG_COMP, "Figure 4: On/Off Hysteresis vs. Anti-Windup PID Water Level Trajectory and Pump PWM Duty Cycle.")}
  {fig_tag(FIG_PY_UI, "Figure 5: Python Interactive Digital Twin Studio Explicitly Linked to Wokwi ESP32 over MQTT (with 120s What-If Race).")}
  {fig_tag(FIG_NR_UI, "Figure 6: Node-RED Animated Tank SVG Dashboard & Remote Operator Controls.")}

  <h1 class="sec">8. Conclusion</h1>
  <p>A complete, print-documented Water Tank Level and Pump Control Digital Twin was developed linking simplified ESP32 C++ hardware simulation in Wokwi explicitly over MQTT to a Python RK4 nonlinear mass-balance twin and dual animated SVG dashboards in Python and Node-RED. Anti-windup PID reduced overshoot by 39.0%, steady-state RMSE by 22.4%, and pump switching wear by 43.8% relative to On/Off control, while the 120-second What-If race verifies stability before actuating physical hardware.</p>

  <h1 class="sec">9. References</h1>
  {"".join(f"<p>{html.escape(r)}</p>" for r in REFERENCES_LIST)}

</body>
</html>
"""
    with open(html_path, "w", encoding="utf-8") as f:
        f.write(doc_html)

    edge_candidates = [
        r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
        r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
    ]
    edge_exe = next((p for p in edge_candidates if os.path.exists(p)), None)
    if not edge_exe:
        raise RuntimeError("Microsoft Edge executable not found for headless PDF export.")

    user_data_dir = os.path.join(ROOT_DIR, ".temp", "edge-pdf-profile")
    os.makedirs(user_data_dir, exist_ok=True)
    file_url = "file:///" + html_path.replace("\\", "/")

    cmd = [
        edge_exe,
        "--headless",
        "--disable-gpu",
        f"--user-data-dir={user_data_dir}",
        "--no-pdf-header-footer",
        f"--print-to-pdf={pdf_path}",
        file_url,
    ]
    subprocess.run(cmd, check=True, timeout=60)
    try:
        os.remove(html_path)
    except OSError:
        pass
    print("Saved Print-Ready PDF Report:", pdf_path)
    return pdf_path


def build_markdown(sketch_code: str, uno_code: str) -> str:
    md_path = os.path.join(DOCS_DIR, "PROJECT_REPORT_AND_DOCS.md")
    md = f"""# Project 4: Water Tank Level and Pump Control Digital Twin

> **Print-Ready Deliverables Available in `docs/`:**
> - **Microsoft Word (Editable Cover Page & Full Report):** `docs/Water_Tank_Digital_Twin_Report.docx`
> - **Print-Ready A4 PDF:** `docs/Water_Tank_Digital_Twin_Report.pdf`

---

## Abstract

{ABSTRACT_TEXT}

---

## 1. Introduction

Liquid level and flow control in storage vessels is a core benchmark in industrial process control. Because gravity-driven discharge obeys Torricelli's square-root law ($Q_{{\\text{{out}}}} = k\\sqrt{{h}}$), tuning pump controllers directly on physical hardware risks overflow, dry-run pump wear, and relay chatter. This project implements an explicit Hardware-in-the-Loop Digital Twin connecting a simplified **Wokwi ESP32 edge circuit** over **bi-directional MQTT** to a **Python RK4 Mass-Balance Digital Twin** ($A\\frac{{dh}}{{dt}} = Q_{{\\text{{in}}}} - k\\sqrt{{h}}$), visualized across both a **Python Interactive Studio (`http://localhost:8050`)** and a **Node-RED Animated SVG Dashboard (`http://localhost:1880/dashboard/water-tank`)**.

---

## 2. Literature Review & Comparison with Similar Projects (Related Work)

### 2.1 Process Control Digital Twins
Grieves & Vickers [1] and Kritzinger et al. [2] distinguish a true **Digital Twin** (bi-directional data & control loop between physical node and physics model) from an offline *Digital Model* or one-way *Digital Shadow*. In fluid process control [3, 4], pairing conservation differential equations with live MQTT telemetry enables pre-deployment **"What-If" controller validation** and **residual fault/leak detection**.

### 2.2 Related Work Comparison Table (What Similar Projects Used, Why, and Which Is Best)

| Similar Project / Approach | What They Used | Why They Used It | Key Limitations | Comparison Verdict |
| :--- | :--- | :--- | :--- | :--- |
"""
    for r in RELATED_WORK_ROWS:
        md += f"| **{r[0].replace(chr(10), ' ')}** | {r[1]} | {r[2]} | {r[3]} | {r[4]} |\n"

    md += f"""
---

## 3. Digital Twin Architecture

![Five-Layer Digital Twin Architecture](figures/architecture_diagram_print.png)

| MQTT Topic | Direction | Payload Format | Role |
| :--- | :--- | :--- | :--- |
"""
    for r in MQTT_ROWS:
        md += f"| `{r[0]}` | {r[1]} | `{r[2]}` | {r[3]} |\n"

    md += f"""
---

## 4. Hardware Design & Wiring Diagram

![Hardware Wiring Schematic](figures/wiring_diagram_print.png)

| Component | Signal | ESP32 Pin | Power / Protection | Purpose |
| :--- | :--- | :--- | :--- | :--- |
"""
    for r in PINOUT_ROWS:
        md += f"| **{r[0]}** | {r[1]} | `{r[2]}` | {r[3]} | {r[4]} |\n"

    md += f"""
---

## 5. Mathematical Modelling & Control Strategies

$$A \\frac{{dh}}{{dt}} = Q_{{\\text{{in}}}}(t) - k \\sqrt{{h(t)}}, \\qquad Q_{{\\text{{in}}}}(t) = \\frac{{u(t)}}{{100}} Q_{{\\max}}$$

Solved in real time using 4th-order Runge-Kutta (RK4) at $\\Delta t = 0.20\\text{{ s}}$ (5 Hz), comparing **On/Off Hysteresis ($\\pm 3\\text{{ cm}}$)** against **Discrete Anti-Windup PID ($K_p=6.5, K_i=0.70, K_d=2.00$)**.

---

## 6. Codes

### 6.1 Simplified ESP32 Edge Firmware (`wokwi-simulator/project/sketch/sketch.ino`)
```cpp
{sketch_code}
```

### 6.2 Alternative Arduino Uno Node (`wokwi-simulator/project/arduino_uno_node/arduino_uno_node.ino`)
```cpp
{uno_code}
```

### 6.3 Python RK4 Mass-Balance Digital Twin Core (`python-twin/digital_twin_engine.py`)
```python
{PYTHON_TWIN_CORE_LISTING}
```

---

## 7. Demo Results & Performance Evaluation

| Control Strategy | Step Overshoot | Settling Time | Steady RMSE | Avg Pump Duty | Duty Std Dev | Pump Switches |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
"""
    for r in KPI_ROWS:
        md += f"| **{r[0]}** | {r[1]} | {r[2]} | {r[3]} | {r[4]} | {r[5]} | {r[6]} |\n"

    md += """
![Step Response Comparison](../python-twin/results/1_twin_vs_real_step_response.png)

![PID vs On/Off Comparison](../python-twin/results/2_pid_vs_onoff_comparison.png)

![Python Interactive Digital Twin Studio](screenshots/python_dashboard_studio.png)

![Node-RED Animated SVG Dashboard](screenshots/dashboard_live_pid.png)

---

## 8. Conclusion

Our explicit Wokwi-MQTT-Python-Node-RED Digital Twin validates control strategies safely prior to pump actuation, reducing step overshoot by **39.0%**, steady-state tracking error by **22.4%**, and pump switching wear by **43.8%** using anti-windup PID over On/Off hysteresis control.

---

## 9. References

""" + "\n".join(f"- {r}" for r in REFERENCES_LIST) + "\n"

    with open(md_path, "w", encoding="utf-8") as f:
        f.write(md)
    print("Saved Markdown Report:", md_path)
    return md_path


def main():
    sketch_code = read_text(SKETCH_INO_PATH)
    uno_code = read_text(UNO_INO_PATH)
    build_docx(sketch_code, uno_code)
    build_pdf_via_edge(sketch_code, uno_code)
    build_markdown(sketch_code, uno_code)


if __name__ == "__main__":
    main()
