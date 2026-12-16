"""
Project 4: Water Tank Level and Pump Control Digital Twin
Explicit Hardware-Linked Digital Twin Engine

Architecture:
  - Hardware Source: Wokwi ESP32 (JSN-SR04T/HC-SR04 Ultrasonic, YF-S201 Flow Pot,
    Float Switch, 12V Pump PWM LED, Solenoid Valve LED) via MQTT (broker.emqx.io:1883).
  - No fake physical tank is simulated inside Python: physical readings come directly
    from the Wokwi ESP32 node ('watertank_p4_twin/esp32/sensors'), and pump/valve
    actuation commands are sent directly back to Wokwi ('watertank_p4_twin/cmd/pump',
    'watertank_p4_twin/cmd/valve').
  - Model Layer: Solves the nonlinear mass-balance ODE in real time using RK4:
        A * dh/dt = Q_in - k * sqrt(h)
  - Bridges live state to both the Python Interactive Dashboard (HTTP/JSON API)
    and the Node-RED Dashboard (local Aedes MQTT broker 127.0.0.1:1883).
"""

import csv
import io
import json
import math
import random
import threading
import time
from collections import deque
import paho.mqtt.client as mqtt

# Default Mass-Balance Model Parameters: A * dh/dt = Q_in - k * sqrt(h)
DEFAULT_AREA_M2 = 0.012       # 120 cm^2 benchtop tank cross-section
DEFAULT_QMAX_M3S = 2.5e-4     # 15.0 L/min max pump inflow at 100% PWM
DEFAULT_K_VALVE = 1.4e-4      # m^2.5/s Torricelli discharge coefficient
H_MAX_M = 1.00                # 100 cm max height
H_SAFETY_M = 0.92             # 92 cm float-switch safety threshold

# MQTT Endpoints
WOKWI_BROKER = "broker.emqx.io"
WOKWI_PORT = 1883
TOPIC_ESP32_SENSORS = "watertank_p4_twin/esp32/sensors"
TOPIC_ESP32_PUMP = "watertank_p4_twin/cmd/pump"
TOPIC_ESP32_VALVE = "watertank_p4_twin/cmd/valve"

LOCAL_NODERED_BROKER = "127.0.0.1"
LOCAL_NODERED_PORT = 1883


class ExplicitWaterTankTwin:
    def __init__(self):
        self.lock = threading.Lock()
        self.start_ts = time.time()

        # Explicit Wokwi ESP32 Hardware Link State
        self.wokwi_connected = False
        self.wokwi_broker_up = False
        self.last_esp32_rx_time = 0.0
        self.esp32_packet_count = 0
        self.last_rx_json = "Waiting for Wokwi ESP32..."
        self.last_tx_cmd = "None yet"

        # Live Hardware Readings from Wokwi ESP32
        self.hw_level_cm = None
        self.hw_raw_cm = None
        self.hw_flow_lpm = 0.0
        self.hw_actual_pump_pct = 0
        self.hw_valve_open = True
        self.hw_safety_tripped = False

        # Digital Twin Mass-Balance State: A * dh/dt = Q_in - k * sqrt(h)
        self.area_m2 = DEFAULT_AREA_M2
        self.q_max_m3s = DEFAULT_QMAX_M3S
        self.k_valve = DEFAULT_K_VALVE
        self.use_flow_pot_for_twin = False  # False = compute Qin from pump PWM; True = use Wokwi flow pot
        self.h_twin_m = 0.30                # 30.0 cm initial twin state
        self.twin_initialized = False

        # Control Strategy Settings (computed in Python, sent live to Wokwi Pump pin!)
        self.mode = "PID"                   # "PID", "ONOFF", "MANUAL"
        self.setpoint_cm = 60.0
        self.manual_pwm_pct = 50.0
        self.valve_cmd_open = True

        # PID & On/Off Tuning Parameters
        self.kp = 6.5
        self.ki = 0.70
        self.kd = 2.00
        self.hyst_cm = 3.0
        self.integral_err = 0.0
        self.prev_err = 0.0
        self.onoff_on = False
        self.computed_pump_pct = 0

        # Statistics & Telemetry History
        self.duty_window = deque(maxlen=600)
        self.err_window = deque(maxlen=600)
        self.history_log = deque(maxlen=900)  # ~3 minutes at 5 Hz for charts & CSV export
        self.switch_count = 0
        self.prev_pump_active = False
        self.pump_energy_wh = 0.0             # Assuming 12V * 1.5A = 18W rated DC pump

        # Latest What-If Comparison (PID vs On/Off side-by-side race)
        self.last_whatif = self._compute_whatif_race_unlocked(60.0, 120)
        self.latest_snapshot = None

        # MQTT client handles (attached by runner)
        self.wokwi_client = None
        self.local_client = None

    @staticmethod
    def _ode_rhs(h_m: float, q_in: float, k_coeff: float, area: float) -> float:
        return (q_in - k_coeff * math.sqrt(max(0.0, h_m))) / area

    @classmethod
    def rk4_step(cls, h_m: float, dt: float, q_in: float, k_coeff: float, area: float) -> float:
        k1 = cls._ode_rhs(h_m, q_in, k_coeff, area)
        k2 = cls._ode_rhs(h_m + 0.5 * dt * k1, q_in, k_coeff, area)
        k3 = cls._ode_rhs(h_m + 0.5 * dt * k2, q_in, k_coeff, area)
        k4 = cls._ode_rhs(h_m + dt * k3, q_in, k_coeff, area)
        h_next = h_m + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
        return max(0.0, min(H_MAX_M, h_next))

    def on_esp32_telemetry(self, raw_payload: str):
        """Ingests genuine sensor packet published by Wokwi ESP32 over MQTT."""
        try:
            d = json.loads(raw_payload)
        except Exception:
            return

        with self.lock:
            self.wokwi_connected = True
            self.last_esp32_rx_time = time.time()
            self.esp32_packet_count += 1
            self.last_rx_json = raw_payload.strip()

            lvl = float(d.get("level", 0.0))
            self.hw_level_cm = round(lvl, 2)
            self.hw_raw_cm = round(float(d.get("raw", lvl)), 2)
            self.hw_flow_lpm = round(float(d.get("flow", 0.0)), 2)
            self.hw_actual_pump_pct = int(d.get("pump", 0))
            self.hw_valve_open = bool(int(d.get("valve", 1)))
            self.hw_safety_tripped = bool(int(d.get("safety", 0)))

            # Align initial Digital Twin level to first live Wokwi hardware reading
            if not self.twin_initialized:
                self.h_twin_m = max(0.0, min(H_MAX_M, lvl / 100.0))
                self.twin_initialized = True

    def step(self, dt: float) -> dict:
        tx_pump = None
        tx_valve = None

        with self.lock:
            now = time.time()
            age_s = (now - self.last_esp32_rx_time) if self.last_esp32_rx_time > 0 else 9999.0
            # Keep connection active up to 180s because Chrome/Edge throttles Wokwi when its tab is in the background!
            self.wokwi_connected = (self.esp32_packet_count > 0) and (age_s <= 180.0)

            if self.wokwi_connected and self.hw_level_cm is not None:
                # 1. Compute Control Law from REAL Wokwi Ultrasonic Level
                err_cm = self.setpoint_cm - self.hw_level_cm
                if self.hw_safety_tripped or self.hw_level_cm >= H_SAFETY_M * 100.0:
                    u_pct = 0.0
                    self.integral_err = 0.0
                    self.onoff_on = False
                elif self.mode == "PID":
                    deriv = (err_cm - self.prev_err) / dt if dt > 0 else 0.0
                    u_pre = self.kp * err_cm + self.ki * self.integral_err + self.kd * deriv
                    if (0.0 < u_pre < 100.0) or (u_pre >= 100.0 and err_cm < 0) or (u_pre <= 0.0 and err_cm > 0):
                        max_i = 100.0 / max(0.05, self.ki)
                        self.integral_err = max(-max_i, min(max_i, self.integral_err + err_cm * dt))
                    u_pct = max(0.0, min(100.0, self.kp * err_cm + self.ki * self.integral_err + self.kd * deriv))
                elif self.mode == "ONOFF":
                    if self.hw_level_cm < (self.setpoint_cm - self.hyst_cm):
                        self.onoff_on = True
                    elif self.hw_level_cm > (self.setpoint_cm + self.hyst_cm):
                        self.onoff_on = False
                    u_pct = 100.0 if self.onoff_on else 0.0
                else:  # MANUAL
                    u_pct = max(0.0, min(100.0, self.manual_pwm_pct))

                self.prev_err = err_cm
                self.computed_pump_pct = int(round(u_pct))
                tx_pump = self.computed_pump_pct
                tx_valve = 1 if self.valve_cmd_open else 0

                # 2. Evolve Digital Twin Mass-Balance Equation: A * dh/dt = Q_in - k * sqrt(h)
                effective_pump_pct = 0.0 if self.hw_safety_tripped else float(self.computed_pump_pct)
                if self.use_flow_pot_for_twin:
                    q_in_m3s = (self.hw_flow_lpm / 60000.0) if effective_pump_pct > 0 else 0.0
                else:
                    q_in_m3s = (effective_pump_pct / 100.0) * self.q_max_m3s

                k_eff = self.k_valve if self.valve_cmd_open else 0.0
                self.h_twin_m = self.rk4_step(self.h_twin_m, dt, q_in_m3s, k_eff, self.area_m2)

                # 3. Update Duty Cycle, Energy & Switching Metrics
                pump_active = effective_pump_pct > 5.0
                if pump_active != self.prev_pump_active:
                    self.switch_count += 1
                    self.prev_pump_active = pump_active

                self.duty_window.append(effective_pump_pct)
                self.pump_energy_wh += (18.0 * (effective_pump_pct / 100.0) * dt) / 3600.0

                twin_cm = round(self.h_twin_m * 100.0, 2)
                twin_err_cm = round(self.hw_level_cm - twin_cm, 2)
                self.err_window.append(abs(twin_err_cm))
            else:
                # Waiting for Wokwi hardware: pause Twin integration & report waiting status
                twin_cm = round(self.h_twin_m * 100.0, 2)
                twin_err_cm = 0.0
                q_in_m3s = 0.0
                k_eff = self.k_valve if self.valve_cmd_open else 0.0

            avg_duty = round(sum(self.duty_window) / len(self.duty_window), 1) if self.duty_window else 0.0
            mae_twin = round(sum(self.err_window) / len(self.err_window), 2) if self.err_window else 0.0
            q_in_lpm = round(q_in_m3s * 60000.0, 2)
            q_out_lpm = round((k_eff * math.sqrt(max(0.0, self.h_twin_m))) * 60000.0, 2)

            # Diagnostic classification
            if not self.wokwi_connected:
                diag_code = "WAITING_WOKWI"
                diag_text = "Waiting for Wokwi ESP32 — Press Start Simulation in Wokwi to stream live hardware sensors."
            elif self.hw_safety_tripped:
                diag_code = "SAFETY_CUTOFF"
                diag_text = "EMERGENCY INTERLOCK: Wokwi ESP32 Float Switch / 92 cm limit cut off the 12V Pump locally!"
            elif abs(twin_err_cm) > 6.0:
                diag_code = "MODEL_DIVERGENCE"
                diag_text = (
                    f"Residual Alert ({twin_err_cm:+.1f} cm): Wokwi ultrasonic slider differs from Twin mass-balance "
                    "(manual slider move, unmodeled leak, or disturbance — click Sync Twin to re-align)."
                )
            elif age_s > 5.0:
                diag_code = "NOMINAL"
                diag_text = (
                    f"Wokwi Connected ({self.hw_level_cm:.1f} cm) — Wokwi browser tab is background-throttled "
                    f"(put Wokwi & Dashboard side-by-side for 0.3s real-time speed)."
                )
            else:
                diag_code = "NOMINAL"
                diag_text = f"Live Hardware Loop Active ({self.mode}): Wokwi ESP32 & Digital Twin synchronized within {abs(twin_err_cm):.1f} cm."

            snapshot = {
                "ts": round(now - self.start_ts, 1),
                "wokwi_connected": self.wokwi_connected,
                "wokwi_broker_up": self.wokwi_broker_up,
                "packet_count": self.esp32_packet_count,
                "packet_age_s": round(age_s, 1) if age_s < 900 else None,
                "last_rx_json": self.last_rx_json,
                "last_tx_cmd": self.last_tx_cmd,
                "mode": self.mode,
                "source": "WOKWI_ESP32_LIVE" if self.wokwi_connected else "WAITING_FOR_WOKWI_ESP32",
                "real_cm": self.hw_level_cm if self.wokwi_connected else None,
                "raw_cm": self.hw_raw_cm if self.wokwi_connected else None,
                "hw_flow_lpm": self.hw_flow_lpm if self.wokwi_connected else 0.0,
                "twin_cm": twin_cm,
                "setpoint_cm": round(self.setpoint_cm, 1),
                "twin_error_cm": twin_err_cm,
                "mae_twin_cm": mae_twin,
                "sp_error_cm": round(self.setpoint_cm - self.hw_level_cm, 2) if (self.wokwi_connected and self.hw_level_cm is not None) else 0.0,
                "pump_pct": float(self.computed_pump_pct if self.wokwi_connected else 0.0),
                "hw_pump_pct": self.hw_actual_pump_pct if self.wokwi_connected else 0,
                "avg_duty_pct": avg_duty,
                "switch_count": self.switch_count,
                "energy_wh": round(self.pump_energy_wh, 4),
                "q_in_lpm": q_in_lpm,
                "q_out_lpm": q_out_lpm,
                "valve_open": self.valve_cmd_open,
                "safety_tripped": self.hw_safety_tripped if self.wokwi_connected else False,
                "use_flow_pot": self.use_flow_pot_for_twin,
                "kp": self.kp,
                "ki": self.ki,
                "kd": self.kd,
                "hyst_cm": self.hyst_cm,
                "area_cm2": round(self.area_m2 * 10000.0, 1),
                "diag_code": diag_code,
                "diag_text": diag_text,
            }

            if self.wokwi_connected and self.hw_level_cm is not None:
                self.history_log.append({
                    "ts": snapshot["ts"],
                    "real_cm": snapshot["real_cm"],
                    "twin_cm": snapshot["twin_cm"],
                    "setpoint_cm": snapshot["setpoint_cm"],
                    "pump_pct": snapshot["pump_pct"],
                    "hw_flow_lpm": snapshot["hw_flow_lpm"],
                    "twin_error_cm": snapshot["twin_error_cm"],
                    "mode": snapshot["mode"],
                })
            self.latest_snapshot = snapshot

        # Send calculated pump & valve commands back to Wokwi ESP32 over MQTT (~2 Hz throttle)
        if tx_pump is not None and self.wokwi_client is not None:
            self._send_to_wokwi(tx_pump, tx_valve)

        return snapshot

    def _send_to_wokwi(self, pump_pct: int, valve_int: int):
        now = time.time()
        last_pub = getattr(self, "_last_wokwi_pub", 0.0)
        prev_pair = getattr(self, "_last_wokwi_pair", None)
        if (pump_pct, valve_int) != prev_pair or (now - last_pub >= 0.5):
            try:
                self.wokwi_client.publish(TOPIC_ESP32_PUMP, str(pump_pct))
                self.wokwi_client.publish(TOPIC_ESP32_VALVE, str(valve_int))
                self._last_wokwi_pub = now
                self._last_wokwi_pair = (pump_pct, valve_int)
                with self.lock:
                    self.last_tx_cmd = f"pump={pump_pct}%, valve={'OPEN' if valve_int else 'SHUT'}"
            except Exception:
                pass

    def _simulate_single_whatif(self, strat: str, sp_cm: float, h0_m: float, horizon_s: int,
                                kp: float, ki: float, kd: float, hyst: float,
                                valve: bool, area: float, qmax: float, k_v: float) -> dict:
        dt = 0.25
        steps = int(horizon_s / dt)
        h_m = h0_m
        integ = 0.0
        p_err = 0.0
        on_state = False
        max_h_cm = h_m * 100.0
        min_h_cm = h_m * 100.0
        h0_cm = h_m * 100.0
        settling_s = float(horizon_s)
        duties = []
        switches = 0
        prev_on = False
        series = []

        for i in range(steps):
            t_s = round(i * dt, 1)
            h_cm = h_m * 100.0
            err = sp_cm - h_cm
            if h_cm >= H_SAFETY_M * 100.0:
                u_pct = 0.0
            elif strat == "PID":
                deriv = (err - p_err) / dt
                u_pre = kp * err + ki * integ + kd * deriv
                if (0.0 < u_pre < 100.0) or (u_pre >= 100.0 and err < 0) or (u_pre <= 0.0 and err > 0):
                    max_i = 100.0 / max(0.05, ki)
                    integ = max(-max_i, min(max_i, integ + err * dt))
                u_pct = max(0.0, min(100.0, kp * err + ki * integ + kd * deriv))
            else:
                if h_cm < sp_cm - hyst:
                    on_state = True
                elif h_cm > sp_cm + hyst:
                    on_state = False
                u_pct = 100.0 if on_state else 0.0
            p_err = err

            active = u_pct > 5.0
            if active != prev_on:
                switches += 1
                prev_on = active
            duties.append(u_pct)

            q_in = (u_pct / 100.0) * qmax
            k_eff = k_v if valve else 0.0
            h_m = self.rk4_step(h_m, dt, q_in, k_eff, area)
            max_h_cm = max(max_h_cm, h_m * 100.0)
            min_h_cm = min(min_h_cm, h_m * 100.0)

            if abs(sp_cm - h_m * 100.0) > 1.5:
                settling_s = t_s

            if i % 4 == 0:  # 1s resolution
                series.append({"t": t_s, "h_cm": round(h_m * 100.0, 2), "u_pct": round(u_pct, 1)})

        if sp_cm >= h0_cm:
            os_cm = round(max(0.0, max_h_cm - sp_cm), 2)
        else:
            os_cm = round(max(0.0, sp_cm - min_h_cm), 2)

        return {
            "strategy": strat,
            "target_sp_cm": sp_cm,
            "final_cm": round(h_m * 100.0, 2),
            "overshoot_cm": os_cm,
            "settling_time_s": round(settling_s, 1),
            "avg_duty_pct": round(sum(duties) / len(duties), 1),
            "predicted_switches": switches,
            "safe_to_apply": max_h_cm < (H_SAFETY_M * 100.0),
            "trajectory": series,
        }

    def _compute_whatif_race_unlocked(self, target_sp_cm: float, horizon_s: int = 120) -> dict:
        h0 = self.h_twin_m
        pid_res = self._simulate_single_whatif(
            "PID", target_sp_cm, h0, horizon_s,
            self.kp, self.ki, self.kd, self.hyst_cm,
            self.valve_cmd_open, self.area_m2, self.q_max_m3s, self.k_valve
        )
        onoff_res = self._simulate_single_whatif(
            "ONOFF", target_sp_cm, h0, horizon_s,
            self.kp, self.ki, self.kd, self.hyst_cm,
            self.valve_cmd_open, self.area_m2, self.q_max_m3s, self.k_valve
        )
        active_res = pid_res if self.mode != "ONOFF" else onoff_res
        recommended = "PID" if (pid_res["overshoot_cm"] <= onoff_res["overshoot_cm"] + 0.5 and
                                pid_res["predicted_switches"] <= onoff_res["predicted_switches"]) else "ONOFF"
        return {
            **active_res,
            "horizon_s": horizon_s,
            "recommended": recommended,
            "pid": pid_res,
            "onoff": onoff_res,
        }

    def run_what_if(self, target_sp_cm: float = None, horizon_s: int = 120) -> dict:
        with self.lock:
            sp = float(target_sp_cm if target_sp_cm is not None else self.setpoint_cm)
            self.last_whatif = self._compute_whatif_race_unlocked(sp, horizon_s)
            res = self.last_whatif
        if self.local_client:
            try:
                self.local_client.publish("tank/whatif", json.dumps(res))
            except Exception:
                pass
        return res

    def apply_control_update(self, params: dict) -> dict:
        run_wi = False
        with self.lock:
            if "mode" in params:
                m = str(params["mode"]).upper()
                if m in ("PID", "ONOFF", "MANUAL"):
                    self.mode = m
                    self.integral_err = 0.0
            if "setpoint_cm" in params:
                self.setpoint_cm = max(5.0, min(90.0, float(params["setpoint_cm"])))
            if "manual_pwm_pct" in params:
                self.manual_pwm_pct = max(0.0, min(100.0, float(params["manual_pwm_pct"])))
            if "valve_open" in params:
                v = params["valve_open"]
                self.valve_cmd_open = v if isinstance(v, bool) else (str(v).lower() in ("1", "true", "open", "on"))
            if "use_flow_pot" in params:
                self.use_flow_pot_for_twin = bool(params["use_flow_pot"])
            if "kp" in params:
                self.kp = max(0.1, min(30.0, float(params["kp"])))
            if "ki" in params:
                self.ki = max(0.0, min(10.0, float(params["ki"])))
            if "kd" in params:
                self.kd = max(0.0, min(15.0, float(params["kd"])))
            if "hyst_cm" in params:
                self.hyst_cm = max(0.5, min(15.0, float(params["hyst_cm"])))
            if "area_cm2" in params:
                self.area_m2 = max(20.0, min(2000.0, float(params["area_cm2"]))) / 10000.0
            if params.get("sync_twin"):
                if self.hw_level_cm is not None:
                    self.h_twin_m = max(0.0, min(H_MAX_M, self.hw_level_cm / 100.0))
                self.err_window.clear()
            if params.get("reset_stats"):
                self.switch_count = 0
                self.pump_energy_wh = 0.0
                self.duty_window.clear()
                self.err_window.clear()
            if params.get("run_whatif"):
                run_wi = True

        if run_wi:
            return self.run_what_if(params.get("whatif_sp_cm"), int(params.get("horizon_s", 120)))
        return {"ok": True}

    def handle_nodered_mqtt_cmd(self, topic: str, payload_str: str):
        s = payload_str.strip()
        if topic == "tank/cmd/mode":
            self.apply_control_update({"mode": s})
        elif topic == "tank/cmd/setpoint":
            try:
                self.apply_control_update({"setpoint_cm": float(s)})
            except ValueError:
                pass
        elif topic == "tank/cmd/manual_pwm":
            try:
                self.apply_control_update({"mode": "MANUAL", "manual_pwm_pct": float(s)})
            except ValueError:
                pass
        elif topic == "tank/cmd/valve":
            self.apply_control_update({"valve_open": s})
        elif topic == "tank/cmd/sync_twin":
            self.apply_control_update({"sync_twin": True})
        elif topic == "tank/cmd/whatif":
            self.run_what_if()

    def export_csv(self) -> str:
        with self.lock:
            rows = list(self.history_log)
        buf = io.StringIO()
        writer = csv.DictWriter(
            buf,
            fieldnames=["ts", "mode", "setpoint_cm", "real_cm", "twin_cm", "twin_error_cm", "pump_pct", "hw_flow_lpm"]
        )
        writer.writeheader()
        writer.writerows(rows)
        return buf.getvalue()


def start_twin_background_threads(twin: ExplicitWaterTankTwin):
    """Starts Wokwi MQTT bridge, Node-RED local MQTT bridge, and 5 Hz ODE loop."""
    wokwi_mqtt = mqtt.Client(
        mqtt.CallbackAPIVersion.VERSION2,
        client_id=f"p4-twin-wokwi-{random.randint(10000, 99999)}"
    )
    local_mqtt = mqtt.Client(
        mqtt.CallbackAPIVersion.VERSION2,
        client_id=f"p4-twin-nodered-{random.randint(10000, 99999)}"
    )
    twin.wokwi_client = wokwi_mqtt
    twin.local_client = local_mqtt

    def on_wokwi_connect(client, userdata, flags, rc, properties=None):
        with twin.lock:
            twin.wokwi_broker_up = (rc == 0)
        print(f"[Wokwi Link] Connected to {WOKWI_BROKER}:{WOKWI_PORT} — listening on '{TOPIC_ESP32_SENSORS}'")
        client.subscribe(TOPIC_ESP32_SENSORS)

    def on_wokwi_disconnect(client, userdata, flags, rc, properties=None):
        with twin.lock:
            twin.wokwi_broker_up = False

    def on_wokwi_msg(client, userdata, msg):
        twin.on_esp32_telemetry(msg.payload.decode("utf-8", errors="ignore"))

    wokwi_mqtt.on_connect = on_wokwi_connect
    wokwi_mqtt.on_disconnect = on_wokwi_disconnect
    wokwi_mqtt.on_message = on_wokwi_msg

    def on_local_connect(client, userdata, flags, rc, properties=None):
        print(f"[Node-RED Link] Connected to local MQTT broker ({LOCAL_NODERED_BROKER}:{LOCAL_NODERED_PORT})")
        client.subscribe("tank/cmd/#")
        client.publish("tank/whatif", json.dumps(twin.last_whatif))

    def on_local_msg(client, userdata, msg):
        twin.handle_nodered_mqtt_cmd(msg.topic, msg.payload.decode("utf-8", errors="ignore"))

    local_mqtt.on_connect = on_local_connect
    local_mqtt.on_message = on_local_msg

    try:
        wokwi_mqtt.connect_async(WOKWI_BROKER, WOKWI_PORT, keepalive=60)
        wokwi_mqtt.loop_start()
    except Exception as e:
        print(f"[Wokwi Link] Broker connect warning: {e}")

    def local_connect_worker():
        while True:
            try:
                local_mqtt.connect(LOCAL_NODERED_BROKER, LOCAL_NODERED_PORT, keepalive=60)
                local_mqtt.loop_start()
                break
            except Exception:
                time.sleep(3.0)

    threading.Thread(target=local_connect_worker, daemon=True).start()

    def physics_loop():
        dt = 0.20
        while True:
            t0 = time.time()
            snap = twin.step(dt)
            try:
                if local_mqtt.is_connected():
                    local_mqtt.publish("tank/state", json.dumps(snap))
            except Exception:
                pass
            elapsed = time.time() - t0
            time.sleep(max(0.02, dt - elapsed))

    threading.Thread(target=physics_loop, daemon=True).start()


def main():
    import socket
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        if sock.connect_ex(("127.0.0.1", 8050)) == 0:
            print("[Notice] Python Digital Twin Studio (port 8050) is ALREADY running!")
            print("Exiting duplicate engine so two MQTT publishers do not fight each other.")
            return
    twin = ExplicitWaterTankTwin()
    start_twin_background_threads(twin)
    print("[Digital Twin Engine] Running explicit Wokwi <-> Python <-> Node-RED bridge (Ctrl+C to stop)...")
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        print("Stopped.")


if __name__ == "__main__":
    main()
