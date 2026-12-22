#!/usr/bin/env python3
"""Local bridge between the SmartEV browser dashboard and the C controller."""
from __future__ import annotations

import csv
import json
import os
import re
import subprocess
import threading
import time
import socket
import signal
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

UI_DIR = Path(__file__).resolve().parent
PROJECT_DIR = UI_DIR.parent
LOG_DIR = PROJECT_DIR / "logs"
RUN_SCRIPT = PROJECT_DIR / "run.sh"
CONTROL_ADDRESS = ("127.0.0.1", 39002)
live_process: subprocess.Popen[str] | None = None
live_lock = threading.Lock()
live_session_id: str | None = None
live_started_at = 0.0
control_lock = threading.Lock()


def read_text(path: Path) -> str:
    try:
        return path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return ""


def parse_backend_state() -> dict:
    log = read_text(LOG_DIR / "smartev.log")
    gps_path = LOG_DIR / "gps.csv"
    telemetry_path = LOG_DIR / "telemetry.jsonl"
    dashboards = re.findall(
        r"DASHBOARD t=(\d+) speed=\s*([\d.]+) driver=\s*([\d.]+) target=\s*([\d.]+) pwm=\s*([\d.]+) "
        r"charge=\s*([\d.]+)% state=([A-Z]+)\s+media=(ON|MUTED) fan=(ON|OFF) "
        r"warnings=0x([0-9a-f]+) \(([^)]*)\) cell=\((\d+),(\d+)\)", log
    )
    last = dashboards[-1] if dashboards else None
    route_lines = re.findall(
        r"ROUTE_PROGRESS t=(\d+) current=\((\d+),(\d+)\) next=\((\d+),(\d+)\) "
        r"step=(\d+)/(\d+) distance=(\d+) direction=([A-Z]+)", log
    )
    route = list(route_lines[-1]) if route_lines else None
    can_receptions = [
        {"tick": int(tick), "id": can_id.lower(), "row": int(row), "col": int(col), "message": f"CAN 0x{can_id.upper()} received at T+{int(tick):02d}; road ({row},{col}) closed; A* replanned"}
        for tick, can_id, row, col in re.findall(r"CAN_ACCEPT tick=(\d+) id=0x([0-9a-fA-F]+) row=(\d+) col=(\d+) checksum=valid", log)
        if can_id.lower() == "160"
    ]
    visuals = re.findall(r"ROUTE_VISUAL tick=\d+\n((?:ROUTE_ROW [.#*]+\n){8})", log)
    route_map = visuals[-1].splitlines() if visuals else None
    security = []
    control_feedback = []
    for line in log.splitlines():
        if "SECURITY_REJECT" in line or "SECURITY_ALERT" in line:
            security.append(line)
        if "CONTROL_ACCEPT" in line or "CONTROL_REJECT" in line:
            control_feedback.append(line)
    gps = []
    if gps_path.exists():
        try:
            with gps_path.open(newline="", encoding="utf-8", errors="replace") as stream:
                gps = list(csv.DictReader(stream))
        except OSError:
            gps = []
    telemetry = None
    if telemetry_path.exists():
        try:
            for line in telemetry_path.read_text(encoding="utf-8", errors="replace").splitlines()[::-1]:
                try:
                    telemetry = json.loads(line)
                    break
                except json.JSONDecodeError:
                    continue
        except OSError:
            telemetry = None
    summary = re.search(r"SUMMARY final_state=([A-Z]+) final_speed=([\d.]+) charge=([\d.]+) row=(\d+) col=(\d+)", log)
    obd = re.search(r"OBD tick=60 (.*)", log)
    scenario = re.search(r"SCENARIO source=(\S+) duration=(\d+) start_charge=([\d.]+)", log)
    return {
        "ok": bool(log),
        "last_dashboard": list(last) if last else None,
        "route_progress": route,
        "can_receptions": can_receptions,
        "route_map": route_map,
        "route_update_count": log.count("ROUTE_UPDATE"),
        "dashboard_count": len(dashboards),
        "summary": list(summary.groups()) if summary else None,
        "obd": obd.group(1) if obd else None,
        "scenario": list(scenario.groups()) if scenario else None,
        "security": security,
        "control_feedback": control_feedback[-1] if control_feedback else None,
        "gps": gps,
        "log_tail": log.splitlines()[-25:],
        "telemetry": telemetry,
        "session_id": live_session_id,
    }


def run_controller(charge: str, scenario: str | None, live: bool) -> tuple[int, str]:
    if os.name == "nt":
        drive = PROJECT_DIR.drive.rstrip(":").lower()
        project = f"/mnt/{drive}/" + str(PROJECT_DIR).split(":", 1)[1].replace("\\", "/").lstrip("/")
        project = project.replace("'", "'\\''")
        command = ["wsl.exe", "bash", "-lc", f"cd '{project}' && chmod +x run.sh && ./run.sh {charge} " + (f"--scenario={scenario} " if scenario else "") + ("--live" if live else "")]
    else:
        command = ["bash", str(RUN_SCRIPT), charge]
        if scenario:
            command.append(f"--scenario={scenario}")
        if live:
            command.append("--live")
    completed = subprocess.run(command, cwd=PROJECT_DIR, capture_output=True, text=True, timeout=30)
    return completed.returncode, (completed.stdout + "\n" + completed.stderr)[-6000:]


def live_running() -> bool:
    return live_process is not None and live_process.poll() is None


def start_live_controller(charge: str, scenario: str | None) -> None:
    global live_process, live_session_id, live_started_at
    with live_lock:
        if live_running():
            raise RuntimeError("A live C session is already running.")
        live_session_id = uuid.uuid4().hex
        live_started_at = time.time()
        if os.name == "nt":
            drive = PROJECT_DIR.drive.rstrip(":").lower()
            project = f"/mnt/{drive}/" + str(PROJECT_DIR).split(":", 1)[1].replace("\\", "/").lstrip("/")
            command = ["wsl.exe", "bash", "-lc", f"cd '{project}' && chmod +x run.sh && ./run.sh {charge} " + (f"--scenario={scenario} " if scenario else "") + "--realtime"]
        else:
            command = ["bash", str(RUN_SCRIPT), charge]
            if scenario:
                command.append(f"--scenario={scenario}")
            command.append("--realtime")
        live_process = subprocess.Popen(command, cwd=PROJECT_DIR, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, text=True)
        time.sleep(0.15)
        if live_process.poll() is not None:
            code = live_process.returncode
            live_process = None
            raise RuntimeError(f"C controller exited during startup (code {code}).")


def wait_for_live_snapshot(timeout: float = 8.0) -> None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            if (LOG_DIR / "smartev.log").stat().st_mtime >= live_started_at and (LOG_DIR / "telemetry.jsonl").stat().st_mtime >= live_started_at:
                if parse_backend_state().get("telemetry") is not None:
                    return
        except OSError:
            pass
        time.sleep(0.1)
    raise RuntimeError("C controller did not publish live telemetry during startup.")


def stop_live_controller() -> None:
    global live_process
    with live_lock:
        if live_process is None:
            return
        if live_process.poll() is None:
            live_process.send_signal(signal.SIGTERM if os.name != "nt" else signal.SIGTERM)
            try:
                live_process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                live_process.kill()
                live_process.wait(timeout=3)
        live_process = None


def send_live_command(command: str) -> tuple[bool, str]:
    command_key = command.split(" ", 1)[0]
    if command == "MEDIA ON":
        command_key = "MEDIA_ON"
    elif command == "MEDIA OFF":
        command_key = "MEDIA_OFF"
    with control_lock:
        log_before = read_text(LOG_DIR / "smartev.log")
        if os.name == "nt":
            safe_command = command.replace("'", "")
            subprocess.run(
                ["wsl.exe", "bash", "-lc", f"printf '%s' '{safe_command}' >/dev/udp/127.0.0.1/39002"],
                check=True,
                capture_output=True,
                text=True,
                timeout=2,
            )
        else:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as client:
                client.sendto(command.encode("ascii"), CONTROL_ADDRESS)
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            current = read_text(LOG_DIR / "smartev.log")
            new_text = current[len(log_before):] if current.startswith(log_before) else current
            for line in new_text.splitlines():
                if "CONTROL_ACCEPT" in line and f"command={command_key}" in line:
                    return True, line
                if "CONTROL_REJECT" in line and (f"command={command_key}" in line or command_key == "INVALID"):
                    return False, line
            time.sleep(0.05)
        raise TimeoutError(f"C controller did not acknowledge command {command_key}.")


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_args) -> None:
        return

    def send_bytes(self, payload: bytes, content_type: str, status: int = 200) -> None:
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    def json(self, value: dict, status: int = 200) -> None:
        self.send_bytes(json.dumps(value).encode("utf-8"), "application/json; charset=utf-8", status)

    def do_GET(self) -> None:
        parsed = urlparse(self.path)
        if parsed.path == "/api/status":
            state = parse_backend_state()
            state["live_running"] = live_running()
            self.json(state)
            return
        if parsed.path == "/api/live/start":
            query = parse_qs(parsed.query)
            charge = query.get("charge", ["80"])[0]
            scenario = query.get("scenario", ["scenario.conf"])[0]
            if not re.fullmatch(r"(?:100|[0-9]{1,2})(?:\.[0-9]+)?", charge):
                self.json({"ok": False, "error": "Charge must be between 0 and 100."}, 400)
                return
            try:
                start_live_controller(charge, scenario)
                wait_for_live_snapshot()
                state = parse_backend_state()
                state.update({"live_running": live_running(), "ok": True})
                self.json(state)
            except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
                self.json({"ok": False, "error": str(exc)}, 500)
            return
        if parsed.path == "/api/live/control":
            query = parse_qs(parsed.query)
            command = query.get("command", [""])[0].lower()
            value = query.get("value", [""])[0]
            if not live_running():
                self.json({"ok": False, "error": "No live C controller is running."}, 409)
                return
            commands = {"pause": "PAUSE", "resume": "RESUME", "step": "STEP", "brake": "BRAKE", "stop": "STOP", "release_stop": "RELEASE_STOP", "media_on": "MEDIA ON", "media_off": "MEDIA OFF", "clear_fault": "CLEAR_FAULT", "obd_read": "OBD_READ"}
            if command == "speed":
                if not re.fullmatch(r"(?:130|[0-9]{1,2})(?:\.[0-9]+)?", value):
                    self.json({"ok": False, "error": "Speed must be between 0 and 130 km/h."}, 400)
                    return
                message = f"SPEED {value}"
            elif command in {"coolant", "battery_temp", "charge"}:
                limits = {"coolant": (-40, 150, "Coolant temperature"), "battery_temp": (-40, 150, "Battery temperature"), "charge": (0, 100, "Battery charge")}
                minimum, maximum, label = limits[command]
                if not re.fullmatch(r"-?(?:\d+)(?:\.\d+)?", value) or not minimum <= float(value) <= maximum:
                    self.json({"ok": False, "confirmed": False, "error": f"{label} must be between {minimum} and {maximum}."}, 400)
                    return
                message = f"{'BATTERY_TEMP' if command == 'battery_temp' else command.upper()} {value}"
            else:
                message = commands.get(command, "")
            if not message:
                self.json({"ok": False, "error": "Unsupported live command."}, 400)
                return
            try:
                acknowledged, acknowledgment = send_live_command(message)
                time.sleep(0.1)
                state = parse_backend_state()
                state.update({"ok": acknowledged, "command": command, "confirmed": acknowledged, "command_acknowledged": acknowledged, "acknowledgment": acknowledgment, "live_running": live_running()})
                self.json(state, 200 if acknowledged else 409)
            except (OSError, TimeoutError, subprocess.SubprocessError) as exc:
                self.json({"ok": False, "error": str(exc)}, 500)
            return
        if parsed.path == "/api/live/reset":
            query = parse_qs(parsed.query)
            charge = query.get("charge", ["80"])[0]
            scenario = query.get("scenario", ["scenario.conf"])[0]
            if not re.fullmatch(r"(?:100|[0-9]{1,2})(?:\.[0-9]+)?", charge):
                self.json({"ok": False, "error": "Charge must be between 0 and 100."}, 400)
                return
            try:
                stop_live_controller()
                start_live_controller(charge, scenario)
                wait_for_live_snapshot()
                state = parse_backend_state()
                state.update({"ok": True, "live_running": live_running()})
                self.json(state)
            except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
                self.json({"ok": False, "error": str(exc)}, 500)
            return
        if parsed.path == "/api/live/stop":
            try:
                stop_live_controller()
                self.json({"ok": True, "live_running": False})
            except (OSError, subprocess.SubprocessError) as exc:
                self.json({"ok": False, "error": str(exc)}, 500)
            return
        if parsed.path == "/api/run":
            query = parse_qs(parsed.query)
            charge = query.get("charge", ["80"])[0]
            scenario = query.get("scenario", [None])[0]
            live = query.get("live", ["0"])[0] == "1"
            if not re.fullmatch(r"(?:100|[0-9]{1,2})(?:\.[0-9]+)?", charge):
                self.json({"ok": False, "error": "Charge must be between 0 and 100."}, 400)
                return
            try:
                code, output = run_controller(charge, scenario, live)
                result = parse_backend_state()
                result.update({"returncode": code, "command_output": output, "ok": code == 0 and result["ok"]})
                self.json(result, 200 if code == 0 else 500)
            except (OSError, subprocess.SubprocessError) as exc:
                self.json({"ok": False, "error": str(exc)}, 500)
            return
        self.serve_file(parsed.path)

    def serve_file(self, path: str) -> None:
        relative = "index.html" if path in ("", "/") else path.lstrip("/")
        candidate = (UI_DIR / relative).resolve()
        if UI_DIR not in candidate.parents and candidate != UI_DIR:
            self.send_bytes(b"Not found", "text/plain", 404)
            return
        types = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8", ".css": "text/css; charset=utf-8"}
        if not candidate.is_file():
            self.send_bytes(b"Not found", "text/plain", 404)
            return
        self.send_bytes(candidate.read_bytes(), types.get(candidate.suffix, "application/octet-stream"))


if __name__ == "__main__":
    port = int(os.environ.get("SMARTEV_UI_PORT", "8765"))
    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    print(f"SmartEV UI: http://127.0.0.1:{port}")
    print("Backend API: /api/status and /api/run?charge=80")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
