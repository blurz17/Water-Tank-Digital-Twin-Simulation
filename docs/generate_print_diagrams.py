"""
Generates 300-DPI pure-white-background engineering diagrams optimized for laser/inkjet printing:
  1. docs/figures/wiring_diagram_print.png  (ESP32 Hardware & Sensor/Actuator Wiring Schematic)
  2. docs/figures/architecture_diagram_print.png (5-Layer Digital Twin Bi-Directional Architecture)
"""

import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

FIG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "figures")
os.makedirs(FIG_DIR, exist_ok=True)


def draw_box(ax, x, y, w, h, title, subtitle="", facecolor="#ffffff", edgecolor="#1e293b",
             lw=1.8, title_color="#0f172a", title_size=10.5, sub_size=8.8):
    patch = FancyBboxPatch(
        (x, y), w, h,
        boxstyle="round,pad=0.02,rounding_size=0.15",
        facecolor=facecolor, edgecolor=edgecolor, linewidth=lw
    )
    ax.add_patch(patch)
    if subtitle:
        ax.text(x + w / 2, y + h * 0.66, title, ha="center", va="center",
                fontsize=title_size, fontweight="bold", color=title_color)
        ax.text(x + w / 2, y + h * 0.30, subtitle, ha="center", va="center",
                fontsize=sub_size, color="#334155")
    else:
        ax.text(x + w / 2, y + h / 2, title, ha="center", va="center",
                fontsize=title_size, fontweight="bold", color=title_color)


def generate_wiring_diagram():
    fig, ax = plt.subplots(figsize=(11, 6.6), dpi=300)
    fig.patch.set_facecolor("#ffffff")
    ax.set_facecolor("#ffffff")
    ax.set_xlim(0, 12)
    ax.set_ylim(0, 7.4)
    ax.axis("off")

    ax.text(6.0, 7.05, "Hardware Wiring Schematic — ESP32 Water Tank Edge Node",
            ha="center", va="center", fontsize=13.5, fontweight="bold", color="#0f172a")
    ax.text(6.0, 6.72, "Matches Wokwi Circuit (diagram.json) & Simplified C++ Firmware (sketch.ino)",
            ha="center", va="center", fontsize=9.5, color="#475569")

    # Central ESP32 Microcontroller
    draw_box(ax, 4.35, 1.35, 3.3, 4.85, "", facecolor="#f8fafc", edgecolor="#0f172a", lw=2.4)
    ax.text(6.0, 5.85, "ESP32 DevKitC V4", ha="center", va="center",
            fontsize=12, fontweight="bold", color="#0f172a")
    ax.text(6.0, 5.50, "Wi-Fi (Wokwi-GUEST) + MQTT\nSampling, Filtering & Safety Logic",
            ha="center", va="center", fontsize=8.6, color="#334155")

    # Pin badges on ESP32
    left_pins = [
        (4.80, "5V / GND"),
        (4.30, "GPIO 5 (TRIG)"),
        (3.85, "GPIO 18 (ECHO)"),
        (2.95, "GPIO 23 (IN)"),
        (2.00, "GPIO 34 (ADC)"),
    ]
    for py, label in left_pins:
        ax.text(4.48, py, label, ha="left", va="center", fontsize=8.3,
                fontfamily="monospace", fontweight="bold", color="#1e293b",
                bbox=dict(boxstyle="round,pad=0.2", facecolor="#e2e8f0", edgecolor="#94a3b8", lw=0.8))

    right_pins = [
        (4.65, "GPIO 25 (PWM)"),
        (3.35, "GPIO 26 (OUT)"),
        (2.05, "GPIO 27 (OUT)"),
    ]
    for py, label in right_pins:
        ax.text(7.52, py, label, ha="right", va="center", fontsize=8.3,
                fontfamily="monospace", fontweight="bold", color="#1e293b",
                bbox=dict(boxstyle="round,pad=0.2", facecolor="#e2e8f0", edgecolor="#94a3b8", lw=0.8))

    # Left-side Sensors
    draw_box(ax, 0.45, 3.70, 2.85, 1.45,
             "JSN-SR04T / HC-SR04\nUltrasonic Level Sensor",
             "VCC=5V, GND, TRIG, ECHO",
             facecolor="#eff6ff", edgecolor="#0284c7", lw=1.8)

    draw_box(ax, 0.45, 2.40, 2.85, 1.00,
             "Safety Float Switch",
             "3.3V / Active-HIGH Cutoff (>=92 cm)",
             facecolor="#fef2f2", edgecolor="#dc2626", lw=1.8)

    draw_box(ax, 0.45, 1.15, 2.85, 1.00,
             "YF-S201 Flow Sensor / Pot",
             "3.3V Analog / Pulse (0-15 L/min)",
             facecolor="#f5f3ff", edgecolor="#6366f1", lw=1.8)

    # Right-side Actuators
    draw_box(ax, 8.45, 4.10, 3.18, 1.15,
             "12V DC Submersible Pump",
             "MOSFET / L298N + Green LED (220Ω)",
             facecolor="#f0fdf4", edgecolor="#16a34a", lw=1.8, sub_size=8.1)

    draw_box(ax, 8.45, 2.80, 3.18, 1.10,
             "Solenoid Drain Valve",
             "Relay Driver + Blue LED (220Ω)",
             facecolor="#eff6ff", edgecolor="#0284c7", lw=1.8, sub_size=8.1)

    draw_box(ax, 8.45, 1.50, 3.18, 1.10,
             "Overflow Safety Alarm",
             "Hardware Cutoff + Red LED (220Ω)",
             facecolor="#fef2f2", edgecolor="#dc2626", lw=1.8, sub_size=8.1)

    # Connecting wires with clear print labels
    wires_left = [
        (3.30, 4.80, 4.35, 4.80, "#dc2626", "5V & GND"),
        (3.30, 4.30, 4.35, 4.30, "#16a34a", "TRIG"),
        (3.30, 3.85, 4.35, 3.85, "#0284c7", "ECHO"),
        (3.30, 2.95, 4.35, 2.95, "#ea580c", "FLOAT SIG"),
        (3.30, 2.00, 4.35, 2.00, "#6366f1", "FLOW ADC"),
    ]
    for x1, y1, x2, y2, col, lbl in wires_left:
        ax.plot([x1, x2], [y1, y2], color=col, lw=2.1)
        ax.text((x1 + x2) / 2, y1 + 0.11, lbl, ha="center", va="bottom",
                fontsize=7.6, fontweight="bold", color=col)

    wires_right = [
        (7.65, 4.65, 8.45, 4.65, "#16a34a", "PWM"),
        (7.65, 3.35, 8.45, 3.35, "#0284c7", "VALVE"),
        (7.65, 2.05, 8.45, 2.05, "#dc2626", "ALARM"),
    ]
    for x1, y1, x2, y2, col, lbl in wires_right:
        ax.plot([x1, x2], [y1, y2], color=col, lw=2.1)
        ax.text((x1 + x2) / 2, y1 + 0.11, lbl, ha="center", va="bottom",
                fontsize=7.6, fontweight="bold", color=col)

    ax.text(6.0, 0.55,
            "Note: Local Safety Interlock inside ESP32 immediately forces GPIO 25 Pump PWM = 0 whenever Float Switch (GPIO 23) = HIGH or Level >= 92 cm.",
            ha="center", va="center", fontsize=8.8, style="italic", color="#334155",
            bbox=dict(boxstyle="round,pad=0.35", facecolor="#f8fafc", edgecolor="#cbd5e1"))

    out = os.path.join(FIG_DIR, "wiring_diagram_print.png")
    plt.tight_layout()
    fig.savefig(out, dpi=300, facecolor="#ffffff")
    plt.close(fig)
    print("Saved:", out)


def generate_architecture_diagram():
    fig, ax = plt.subplots(figsize=(11, 5.2), dpi=300)
    fig.patch.set_facecolor("#ffffff")
    ax.set_facecolor("#ffffff")
    ax.set_xlim(0, 12.5)
    ax.set_ylim(0, 5.5)
    ax.axis("off")

    ax.text(6.25, 5.12, "Five-Layer Digital Twin System Architecture (Explicit Hardware-in-the-Loop)",
            ha="center", va="center", fontsize=13, fontweight="bold", color="#0f172a")

    layers = [
        (0.35, "1. Physical Layer\n(Wokwi Circuit)",
         "• Ultrasonic Sensor\n• YF-S201 Flow Pot\n• Safety Float Switch\n• 12V Pump & Valve",
         "#eff6ff", "#0284c7"),
        (2.78, "2. Edge Layer\n(ESP32 C++ Node)",
         "• 3.3 Hz Sampling\n• Smoothing Filter\n• Local >=92cm Cutoff\n• PWM Actuation",
         "#f0fdf4", "#16a34a"),
        (5.21, "3. Communication\n(Wi-Fi & MQTT)",
         "• broker.emqx.io:1883\n• Local Aedes:1883\n• Bi-directional JSON\n• Low-latency Pub/Sub",
         "#fffbeb", "#d97706"),
        (7.64, "4. Model Layer\n(Python RK4 Twin)",
         "• A·dh/dt = Qin − k√h\n• Anti-Windup PID\n• On/Off Hysteresis\n• 120s What-If Engine",
         "#eef2ff", "#4f46e5"),
        (10.07, "5. Application Layer\n(Dual Dashboards)",
         "• Python Studio (:8050)\n• Node-RED SVG (:1880)\n• Live PID Tuning\n• CSV & Fault Alerts",
         "#f8fafc", "#0f172a"),
    ]

    for lx, title, body, fc, ec in layers:
        draw_box(ax, lx, 1.05, 2.08, 3.45, "", facecolor=fc, edgecolor=ec, lw=2.0)
        ax.text(lx + 1.04, 4.02, title, ha="center", va="center",
                fontsize=9.8, fontweight="bold", color="#0f172a")
        ax.plot([lx + 0.15, lx + 1.93], [3.55, 3.55], color=ec, lw=1.0, alpha=0.5)
        ax.text(lx + 0.18, 2.35, body, ha="left", va="center",
                fontsize=8.3, color="#1e293b", linespacing=1.55)

    # Bi-directional arrows between layers
    for i in range(4):
        x_start = layers[i][0] + 2.10
        x_end = layers[i + 1][0] - 0.02
        ax.annotate("", xy=(x_end, 3.05), xytext=(x_start, 3.05),
                    arrowprops=dict(arrowstyle="->", color="#0284c7", lw=2.0))
        ax.annotate("", xy=(x_start, 2.35), xytext=(x_end, 2.35),
                    arrowprops=dict(arrowstyle="->", color="#dc2626", lw=2.0))

    ax.text(6.25, 0.45,
            "Blue Arrows (→): Live Sensor Telemetry & Twin Predictions   |   Red Arrows (←): Validated Pump PWM, Valve & Control Commands",
            ha="center", va="center", fontsize=8.8, fontweight="bold", color="#334155")

    out = os.path.join(FIG_DIR, "architecture_diagram_print.png")
    plt.tight_layout()
    fig.savefig(out, dpi=300, facecolor="#ffffff")
    plt.close(fig)
    print("Saved:", out)


if __name__ == "__main__":
    generate_wiring_diagram()
    generate_architecture_diagram()
