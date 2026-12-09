"""
Project 4: Water Tank Level and Pump Control Digital Twin
Real-Time Closed-Loop Plant Simulator + Mass-Balance Digital Twin Engine

Model Equation (from project specification):
    A * dh/dt = Q_in - k * sqrt(h)

Publishes real-time telemetry (5 Hz) to Node-RED's local Aedes MQTT broker (localhost:1883)
and optionally bridges live telemetry from the Wokwi ESP32 Hardware-in-the-Loop node.
"""

import json
import math
import random
import threading
import time
from collections import deque
import paho.mqtt.client as mqtt

# ----------------- Physical & Twin Parameters -----------------
# Tank geometry: Benchtop acrylic cylinder (100 cm height, cross-section A = 0.012 m^2 = 120 cm^2, 12 L capacity)
A_NOMINAL = 0.012         # m^2 (Twin model area)
Q_MAX_NOMINAL = 2.5e-4    # m^3/s (15.0 L/min at 100% pump PWM)
K_VALVE_NOMINAL = 1.4e-4  # m^2.5/s (Torricelli discharge coefficient)

# Slight real-world plant mismatch + realistic sensor/actuator imperfections
# so comparing "Simulated Twin vs. Real Tank" shows authentic tracking error!
A_REAL = 0.0124           # +3.3% geometric tolerance
Q_MAX_REAL = 2.42e-4      # -3.2% pump wear / head loss
K_VALVE_REAL = 1.47e-4    # +5.0% real orifice discharge factor
H_MAX_M = 1.00            # 1.00 m = 100 cm
H_SAFETY_M = 0.92         # 92 cm float-switch safety cutoff

LOCAL_MQTT_HOST = "127.0.0.1"
LOCAL_MQTT_PORT = 1883

WOKWI_MQTT_HOST = "broker.emqx.io"
WOKWI_MQTT_PORT = 1883
WOKWI_TOPIC_TEL = "dt_watertank_p4_33b7/edge/telemetry"
WOKWI_TOPIC_CMD = "dt_watertank_p4_33b7/edge/cmd"


class WaterTankDigitalTwinSystem:
    def __init__(self):
        self.lock = threading.Lock()

        # Operating state
        self.mode = "PID"          # "PID", "ONOFF", "MANUAL"
        self.setpoint_cm = 60.0    # Target level (cm)
        self.manual_pwm = 0.0      # Manual duty cycle (0..100%)
        self.valve_open = True     # Solenoid outflow valve
        self.leak_factor = 0.0     # Extra disturbance leak (0..1)
        self.hil_wokwi_active = False
        self.last_wokwi_ts = 0.0

        # States in meters (0.0 .. 1.0 m)
        self.h_real_m = 0.25       # Physical/emulated real tank level (25 cm)
        self.h_twin_m = 0.25       # Digital Twin predicted tank level (25 cm)
        self.h_sensor_filt_cm = 25.0
        self.pump_cmd_pct = 0.0    # Controller output (0..100%)
        self.pump_act_pct = 0.0    # Actuator first-order lagged pump duty

        # PID gains & states
        self.kp = 6.5
        self.ki = 0.70
        self.kd = 2.00
        self.integral_err = 0.0
        self.prev_err = 0.0

        # On/Off hysteresis (+/- cm)
        self.hyst_cm = 3.0
        self.onoff_state = False

        # Safety float switch
        self.float_override = False
        self.safety_tripped = False

        # Duty-cycle & switching statistics (rolling 120s window)
        self.duty_history = deque(maxlen=600)
        self.error_history = deque(maxlen=600)
        self.switch_count = 0
        self.prev_pump_on = False
        self.start_time = time.time()

        # What-if last prediction summary
        self.whatif_result = {}

    @staticmethod
    def _ode_rhs(h_m: float, q_in: float, k_coeff: float, area: float) -> float:
        h_clamped = max(0.0, h_m)
        dh_dt = (q_in - k_coeff * math.sqrt(h_clamped)) / area
        return dh_dt

    @classmethod
    def _rk4_step(cls, h_m: float, dt: float, q_in: float, k_coeff: float, area: float) -> float:
        k1 = cls._ode_rhs(h_m, q_in, k_coeff, area)
        k2 = cls._ode_rhs(h_m + 0.5 * dt * k1, q_in, k_coeff, area)
        k3 = cls._ode_rhs(h_m + 0.5 * dt * k2, q_in, k_coeff, area)
        k4 = cls._ode_rhs(h_m + dt * k3, q_in, k_coeff, area)
        h_next = h_m + (dt / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)
        return max(0.0, min(H_MAX_M, h_next))

    def step(self, dt: float) -> dict:
        with self.lock:
            now = time.time()
            if self.hil_wokwi_active and (now - self.last_wokwi_ts > 5.0):
                self.hil_wokwi_active = False

            # 1. Measure real tank with realistic JSN-SR04T ultrasonic noise (+/- 0.25 cm)
            if not self.hil_wokwi_active:
                raw_cm = self.h_real_m * 100.0 + random.gauss(0.0, 0.22)
                raw_cm = max(0.0, min(100.0, raw_cm))
                self.h_sensor_filt_cm = 0.45 * raw_cm + 0.55 * self.h_sensor_filt_cm

            # 2. Local safety float switch check
            self.safety_tripped = self.float_override or (self.h_sensor_filt_cm >= H_SAFETY_M * 100.0)

            # 3. Edge Control Law (PID / ONOFF / MANUAL)
            err_cm = self.setpoint_cm - self.h_sensor_filt_cm
            if not self.hil_wokwi_active:
                if self.safety_tripped:
                    self.pump_cmd_pct = 0.0
                    self.onoff_state = False
                    self.integral_err = 0.0
                elif self.mode == "PID":
                    deriv = (err_cm - self.prev_err) / dt if dt > 0 else 0.0
                    u_pre = self.kp * err_cm + self.ki * self.integral_err + self.kd * deriv
                    if (0.0 < u_pre < 100.0) or (u_pre >= 100.0 and err_cm < 0) or (u_pre <= 0.0 and err_cm > 0):
                        max_int = 100.0 / max(0.05, self.ki)
                        self.integral_err = max(-max_int, min(max_int, self.integral_err + err_cm * dt))
                    u = self.kp * err_cm + self.ki * self.integral_err + self.kd * deriv
                    self.pump_cmd_pct = max(0.0, min(100.0, u))
                elif self.mode == "ONOFF":
                    if self.h_sensor_filt_cm < (self.setpoint_cm - self.hyst_cm):
                        self.onoff_state = True
                    elif self.h_sensor_filt_cm > (self.setpoint_cm + self.hyst_cm):
                        self.onoff_state = False
                    self.pump_cmd_pct = 100.0 if self.onoff_state else 0.0
                else:  # MANUAL
                    self.pump_cmd_pct = max(0.0, min(100.0, self.manual_pwm))
                self.prev_err = err_cm

                # First-order pump spin-up lag (tau = 0.45 s)
                alpha_pump = min(1.0, dt / 0.45)
                self.pump_act_pct += alpha_pump * (self.pump_cmd_pct - self.pump_act_pct)

                # 4. Evolve "Real" Physical Tank ODE
                u_real = self.pump_act_pct / 100.0
                q_in_real = u_real * Q_MAX_REAL
                k_eff_real = (K_VALVE_REAL if self.valve_open else 0.0) + (self.leak_factor * 0.8e-4)
                self.h_real_m = self._rk4_step(self.h_real_m, dt, q_in_real, k_eff_real, A_REAL)

            # 5. Evolve Digital Twin Mass-Balance ODE: A * dh/dt = Q_in - k * sqrt(h)
            u_twin = self.pump_cmd_pct / 100.0
            q_in_twin = u_twin * Q_MAX_NOMINAL
            k_eff_twin = K_VALVE_NOMINAL if self.valve_open else 0.0
            self.h_twin_m = self._rk4_step(self.h_twin_m, dt, q_in_twin, k_eff_twin, A_NOMINAL)

            # 6. Metrics & Statistics
            real_cm = round(self.h_sensor_filt_cm, 2)
            twin_cm = round(self.h_twin_m * 100.0, 2)
            twin_error_cm = round(real_cm - twin_cm, 2)
            sp_error_cm = round(self.setpoint_cm - real_cm, 2)

            pump_on_now = self.pump_cmd_pct > 5.0
            if pump_on_now != self.prev_pump_on:
                self.switch_count += 1
                self.prev_pump_on = pump_on_now

            self.duty_history.append(self.pump_cmd_pct)
            self.error_history.append(abs(twin_error_cm))

            avg_duty_pct = round(sum(self.duty_history) / len(self.duty_history), 1)
            mae_twin_cm = round(sum(self.error_history) / len(self.error_history), 2)
            q_in_lpm = round(q_in_twin * 60000.0, 2)
            q_out_lpm = round((k_eff_twin * math.sqrt(max(0.0, self.h_twin_m))) * 60000.0, 2)

            return {
                "ts": round(now - self.start_time, 1),
                "mode": self.mode,
                "source": "WOKWI_ESP32_HIL" if self.hil_wokwi_active else "VIRTUAL_ESP32_PLANT",
                "real_cm": real_cm,
                "twin_cm": twin_cm,
                "setpoint_cm": round(self.setpoint_cm, 1),
                "twin_error_cm": twin_error_cm,
                "mae_twin_cm": mae_twin_cm,
                "sp_error_cm": sp_error_cm,
                "pump_pct": round(self.pump_cmd_pct, 1),
                "avg_duty_pct": avg_duty_pct,
                "switch_count": self.switch_count,
                "q_in_lpm": q_in_lpm,
                "q_out_lpm": q_out_lpm,
                "valve_open": self.valve_open,
                "leak_pct": round(self.leak_factor * 100.0, 0),
                "safety_tripped": self.safety_tripped,
                "kp": self.kp,
                "ki": self.ki,
                "kd": self.kd,
            }

    def run_what_if(self, strategy: str = None, target_sp_cm: float = None, horizon_s: int = 90) -> dict:
        """
        Simulates a fast 90-second 'What-If' scenario purely on the Digital Twin
        BEFORE applying strategy/setpoint changes to the real pump!
        """
        with self.lock:
            strat = (strategy or self.mode).upper()
            sp = float(target_sp_cm if target_sp_cm is not None else self.setpoint_cm)
            h_m = self.h_twin_m
            valve = self.valve_open
            kp, ki, kd = self.kp, self.ki, self.kd
            hyst = self.hyst_cm

        dt = 0.25
        steps = int(horizon_s / dt)
        integ = 0.0
        p_err = 0.0
        on_state = False
        max_h_cm = h_m * 100.0
        settling_s = horizon_s
        duties = []
        switches = 0
        prev_on = False
        trajectory = []

        for i in range(steps):
            t_s = round(i * dt, 1)
            h_cm = h_m * 100.0
            err = sp - h_cm
            if h_cm >= H_SAFETY_M * 100.0:
                u_pct = 0.0
            elif strat == "PID":
                deriv = (err - p_err) / dt
                u_pre = kp * err + ki * integ + kd * deriv
                if (0.0 < u_pre < 100.0) or (u_pre >= 100.0 and err < 0) or (u_pre <= 0.0 and err > 0):
                    max_int = 100.0 / max(0.05, ki)
                    integ = max(-max_int, min(max_int, integ + err * dt))
                u_pct = max(0.0, min(100.0, kp * err + ki * integ + kd * deriv))
            else:  # ONOFF
                if h_cm < sp - hyst:
                    on_state = True
                elif h_cm > sp + hyst:
                    on_state = False
                u_pct = 100.0 if on_state else 0.0
            p_err = err

            is_on = u_pct > 5.0
            if is_on != prev_on:
                switches += 1
                prev_on = is_on
            duties.append(u_pct)

            q_in = (u_pct / 100.0) * Q_MAX_NOMINAL
            k_eff = K_VALVE_NOMINAL if valve else 0.0
            h_m = self._rk4_step(h_m, dt, q_in, k_eff, A_NOMINAL)
            max_h_cm = max(max_h_cm, h_m * 100.0)

            if abs(sp - h_m * 100.0) > 1.5:
                settling_s = t_s

            if i % 8 == 0:  # sample every 2s for lightweight dashboard chart
                trajectory.append({"t": t_s, "h_cm": round(h_m * 100.0, 2), "u_pct": round(u_pct, 1)})

        overshoot_cm = round(max(0.0, max_h_cm - sp), 2)
        result = {
            "strategy": strat,
            "target_sp_cm": sp,
            "final_cm": round(h_m * 100.0, 2),
            "overshoot_cm": overshoot_cm,
            "settling_time_s": round(settling_s, 1),
            "avg_duty_pct": round(sum(duties) / len(duties), 1),
            "predicted_switches": switches,
            "safe_to_apply": max_h_cm < (H_SAFETY_M * 100.0),
            "trajectory": trajectory,
        }
        with self.lock:
            self.whatif_result = result
        return result

    def handle_command(self, topic: str, payload_str: str, local_client: mqtt.Client, wokwi_client: mqtt.Client = None):
        payload_str = payload_str.strip()
        try:
            data = json.loads(payload_str) if payload_str.startswith("{") else None
        except Exception:
            data = None

        with self.lock:
            if topic == "tank/cmd/mode":
                m = (data.get("mode") if data else payload_str).upper()
                if m in ("PID", "ONOFF", "MANUAL"):
                    self.mode = m
                    self.integral_err = 0.0
                    if wokwi_client:
                        wokwi_client.publish(WOKWI_TOPIC_CMD, f"MODE:{m}")
            elif topic == "tank/cmd/setpoint":
                val = float(data.get("setpoint") if data else payload_str)
                self.setpoint_cm = max(5.0, min(90.0, val))
                if wokwi_client:
                    wokwi_client.publish(WOKWI_TOPIC_CMD, f"SP:{self.setpoint_cm:.1f}")
            elif topic == "tank/cmd/manual_pwm":
                val = float(data.get("pwm") if data else payload_str)
                self.manual_pwm = max(0.0, min(100.0, val))
                self.mode = "MANUAL"
                if wokwi_client:
                    wokwi_client.publish(WOKWI_TOPIC_CMD, f"PWM:{self.manual_pwm:.1f}")
            elif topic == "tank/cmd/valve":
                v = str(data.get("valve") if data else payload_str).lower()
                self.valve_open = v in ("1", "true", "open", "on")
                if wokwi_client:
                    wokwi_client.publish(WOKWI_TOPIC_CMD, f"VALVE:{1 if self.valve_open else 0}")
            elif topic == "tank/cmd/leak":
                val = float(data.get("leak") if data else payload_str)
                self.leak_factor = max(0.0, min(1.0, val / 100.0))
            elif topic == "tank/cmd/float_test":
                v = str(payload_str).lower()
                self.float_override = v in ("1", "true", "on", "trip")
            elif topic == "tank/cmd/pid":
                if data:
                    self.kp = float(data.get("kp", self.kp))
                    self.ki = float(data.get("ki", self.ki))
                    self.kd = float(data.get("kd", self.kd))
            elif topic == "tank/cmd/sync_twin":
                self.h_twin_m = self.h_sensor_filt_cm / 100.0

        if topic == "tank/cmd/whatif":
            strat = data.get("strategy", self.mode) if data else self.mode
            sp = data.get("setpoint", self.setpoint_cm) if data else self.setpoint_cm
            res = self.run_what_if(strategy=strat, target_sp_cm=sp)
            local_client.publish("tank/whatif", json.dumps(res))

    def ingest_wokwi_telemetry(self, payload_str: str):
        try:
            d = json.loads(payload_str)
            with self.lock:
                self.hil_wokwi_active = True
                self.last_wokwi_ts = time.time()
                self.h_sensor_filt_cm = float(d.get("level_cm", self.h_sensor_filt_cm))
                self.pump_cmd_pct = float(d.get("pump_pct", self.pump_cmd_pct))
                self.setpoint_cm = float(d.get("sp_cm", self.setpoint_cm))
                self.mode = str(d.get("mode", self.mode))
                self.valve_open = bool(d.get("valve", 1))
                self.safety_tripped = bool(d.get("safety", 0))
        except Exception:
            pass


def main():
    system = WaterTankDigitalTwinSystem()

    local_mqtt = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="python-digital-twin-engine")
    wokwi_mqtt = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"python-wokwi-bridge-{random.randint(1000,9999)}")

    def on_local_connect(client, userdata, flags, rc, properties=None):
        print(f"[Twin Engine] Connected to local Node-RED MQTT broker ({LOCAL_MQTT_HOST}:{LOCAL_MQTT_PORT})")
        client.subscribe("tank/cmd/#")

    def on_local_message(client, userdata, msg):
        system.handle_command(msg.topic, msg.payload.decode("utf-8", errors="ignore"), local_mqtt, wokwi_mqtt)

    local_mqtt.on_connect = on_local_connect
    local_mqtt.on_message = on_local_message

    def on_wokwi_connect(client, userdata, flags, rc, properties=None):
        print(f"[Twin Engine] Connected to Wokwi HIL MQTT bridge ({WOKWI_MQTT_HOST}:{WOKWI_MQTT_PORT})")
        client.subscribe(WOKWI_TOPIC_TEL)

    def on_wokwi_message(client, userdata, msg):
        system.ingest_wokwi_telemetry(msg.payload.decode("utf-8", errors="ignore"))

    wokwi_mqtt.on_connect = on_wokwi_connect
    wokwi_mqtt.on_message = on_wokwi_message

    # Connect to local broker (retries automatically until Node-RED Aedes broker is up)
    while True:
        try:
            local_mqtt.connect(LOCAL_MQTT_HOST, LOCAL_MQTT_PORT, keepalive=60)
            break
        except Exception as e:
            print(f"[Twin Engine] Waiting for local MQTT broker on {LOCAL_MQTT_HOST}:{LOCAL_MQTT_PORT}... ({e})")
            time.sleep(2.0)

    local_mqtt.loop_start()

    # Optional Wokwi public MQTT bridge (non-fatal if offline)
    try:
        wokwi_mqtt.connect_async(WOKWI_MQTT_HOST, WOKWI_MQTT_PORT, keepalive=60)
        wokwi_mqtt.loop_start()
    except Exception:
        pass

    # Publish initial What-If baseline
    time.sleep(0.5)
    local_mqtt.publish("tank/whatif", json.dumps(system.run_what_if("PID", 60.0)))

    dt = 0.20  # 5 Hz update rate
    print("[Twin Engine] Running closed-loop Mass-Balance Digital Twin at 5 Hz...")
    try:
        while True:
            t0 = time.time()
            state = system.step(dt)
            local_mqtt.publish("tank/state", json.dumps(state))
            local_mqtt.publish("tank/real_level", str(state["real_cm"]))
            local_mqtt.publish("tank/twin_level", str(state["twin_cm"]))
            local_mqtt.publish("tank/pump_pwm", str(state["pump_pct"]))
            local_mqtt.publish("tank/tracking_error", str(state["twin_error_cm"]))
            elapsed = time.time() - t0
            time.sleep(max(0.01, dt - elapsed))
    except KeyboardInterrupt:
        print("[Twin Engine] Shutting down...")
    finally:
        local_mqtt.loop_stop()
        wokwi_mqtt.loop_stop()


if __name__ == "__main__":
    main()
