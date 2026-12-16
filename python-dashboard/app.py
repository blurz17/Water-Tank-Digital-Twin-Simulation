"""
Project 4: Water Tank Level and Pump Control Digital Twin
Standalone Rich Python Interactive Dashboard Server (http://localhost:8050)

Connects explicitly to the Wokwi ESP32 hardware over MQTT (broker.emqx.io:1883),
runs the RK4 Mass-Balance Digital Twin (A * dh/dt = Q_in - k * sqrt(h)),
serves the Python Interactive Control Studio on port 8050, and simultaneously
feeds Node-RED's local Aedes MQTT broker (127.0.0.1:1883).
"""

import json
import os
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

# Import shared Digital Twin engine from sibling python-twin folder
ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT_DIR, "python-twin"))

from digital_twin_engine import ExplicitWaterTankTwin, start_twin_background_threads

TEMPLATE_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "templates", "index.html")
PORT = 8050

TWIN = ExplicitWaterTankTwin()


class DashboardRequestHandler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        return  # Quiet HTTP polling logs

    def _send_json(self, payload: dict, status: int = 200):
        raw = json.dumps(payload).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self):
        parsed = urlparse(self.path)
        if parsed.path in ("/", "/index.html"):
            with open(TEMPLATE_PATH, "rb") as f:
                html = f.read()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(html)))
            self.end_headers()
            self.wfile.write(html)
        elif parsed.path == "/api/state":
            with TWIN.lock:
                hist = list(TWIN.history_log)[-180:]
                whatif = TWIN.last_whatif
                snap = TWIN.latest_snapshot
            if snap is None:
                snap = TWIN.step(0.0)
            self._send_json({"state": snap, "history": hist, "whatif": whatif})
        elif parsed.path == "/api/export.csv":
            csv_bytes = TWIN.export_csv().encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/csv; charset=utf-8")
            self.send_header("Content-Disposition", 'attachment; filename="water_tank_twin_telemetry.csv"')
            self.send_header("Content-Length", str(len(csv_bytes)))
            self.end_headers()
            self.wfile.write(csv_bytes)
        else:
            self.send_error(404, "Not Found")

    def do_POST(self):
        parsed = urlparse(self.path)
        length = int(self.headers.get("Content-Length", "0"))
        body = self.rfile.read(length).decode("utf-8", errors="ignore") if length > 0 else "{}"
        try:
            params = json.loads(body)
        except Exception:
            params = {}

        if parsed.path == "/api/control":
            res = TWIN.apply_control_update(params)
            self._send_json({"ok": True, "result": res})
        elif parsed.path == "/api/whatif":
            sp = params.get("setpoint_cm")
            horizon = int(params.get("horizon_s", 120))
            res = TWIN.run_what_if(sp, horizon)
            self._send_json({"ok": True, "whatif": res})
        else:
            self.send_error(404, "Not Found")


def main():
    import socket
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        if sock.connect_ex(("127.0.0.1", PORT)) == 0:
            print(f"[Notice] Python Digital Twin Studio is ALREADY running on http://localhost:{PORT}!")
            print("Exiting this duplicate instance so two MQTT engines do not conflict.")
            return

    start_twin_background_threads(TWIN)
    server = ThreadingHTTPServer(("127.0.0.1", PORT), DashboardRequestHandler)
    print(f"============================================================")
    print(f" Python Water Tank Digital Twin Dashboard Running!")
    print(f" -> Open in Browser: http://localhost:{PORT}")
    print(f" -> Explicit Wokwi MQTT Topic: watertank_p4_twin/esp32/sensors")
    print(f"============================================================")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("Shutting down Python Dashboard...")
        server.server_close()


if __name__ == "__main__":
    main()
