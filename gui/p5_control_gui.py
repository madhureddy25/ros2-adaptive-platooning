#!/usr/bin/env python3
"""
p5_control_gui.py -- PLATOON-X P5-P7 Control & Emergency Stop Desktop GUI.

Features:
  - Huge red EMERGENCY STOP ALL [SPACE / ESC] + per-rover STOP buttons (UDP 5005)
  - Stage selector (p5, p5b, p6, p7) and Strategy selector
    (baseline, event, dmpc, consensus, ftc, marl)
  - Configurable Distance (m), Initial Gap (m), Min Battery (V)
  - CHECK FLEET button (live battery & forward LiDAR gap)
  - START 3-ROVER PLATOON button (launches R3 -> R2 -> R1 on p5_platoon_controller.py
    and pulls logs into logs/)
"""
import base64
import json
import os
import socket
import threading
import time
import tkinter as tk
from tkinter import scrolledtext, ttk
import urllib.request
import paramiko
import websocket

# --- Rover login details are not stored in this repository --------------------------------------------------
# Copy gui/rover_secrets.example.json to gui/rover_secrets.json (git-ignored) and fill it in, or set the
# environment variables PLATOONX_SSH_USER, PLATOONX_SSH_PASS and PLATOONX_R3_TOKEN.
import json as _json
import os as _os

_SECRETS_FILE = _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), "rover_secrets.json")
try:
    with open(_SECRETS_FILE, encoding="utf-8") as _fh:
        _SECRETS = _json.load(_fh)
except (OSError, ValueError):
    _SECRETS = {}


def _cfg(env_name, key):
    return _os.environ.get(env_name) or _SECRETS.get(key, "")


SSH_USER = _cfg("PLATOONX_SSH_USER", "ssh_user")
SSH_PASS = _cfg("PLATOONX_SSH_PASS", "ssh_password")

ROVERS = {
    "R1": "172.17.80.170",
    "R2": "172.17.80.126",
    "R3": "172.17.80.171",
}
R3_TOK = _cfg("PLATOONX_R3_TOKEN", "r3_jupyter_token")
ESTOP_PORT = 5005
STAGES = ("p5", "p5b", "p6", "p7")
STRATEGIES = ("baseline", "event", "dmpc", "consensus", "ftc", "marl")


class PlatoonP5ControlApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("PLATOON-X P5-P7 Control & Emergency Stop")
        self.root.geometry("620x620")
        self.root.configure(bg="#111827")
        self.root.attributes("-topmost", True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.running_platoon = False
        os.makedirs("logs", exist_ok=True)

        tk.Label(
            root, text="PLATOON-X P5–P7 CONTROL & E-STOP", font=("Segoe UI", 15, "bold"),
            fg="#f8fafc", bg="#111827"
        ).pack(pady=(10, 2))

        self.status_lbl = tk.Label(
            root, text="ARMED — Press SPACE, ESC, or click STOP", font=("Segoe UI", 10),
            fg="#34d399", bg="#111827"
        )
        self.status_lbl.pack(pady=(0, 8))

        tk.Button(
            root, text="EMERGENCY STOP ALL\n[SPACE / ESC]",
            font=("Segoe UI", 15, "bold"), fg="#ffffff", bg="#dc2626",
            activebackground="#991b1b", activeforeground="#ffffff",
            relief="raised", bd=4, height=3, width=26,
            command=lambda: self.trigger_estop("ALL")
        ).pack(pady=4)

        estop_row = tk.Frame(root, bg="#111827")
        estop_row.pack(pady=6)
        for rid in ("R1", "R2", "R3"):
            tk.Button(
                estop_row, text=f"STOP {rid}", font=("Segoe UI", 10, "bold"),
                fg="#ffffff", bg="#b45309", activebackground="#92400e",
                width=10, height=1,
                command=lambda r=rid: self.trigger_estop(r)
            ).pack(side=tk.LEFT, padx=6)

        # Stage & Strategy Frame
        cfg = tk.Frame(root, bg="#1f2937", bd=1, relief="solid")
        cfg.pack(fill=tk.X, padx=16, pady=6)

        self.stage_var = tk.StringVar(value="p5")
        self.strat_var = tk.StringVar(value="baseline")
        self.dist_var = tk.StringVar(value="3.0")
        self.init_gap_var = tk.StringVar(value="1.00")
        self.min_batt_var = tk.StringVar(value="8.5")
        self.stop_lidar_var = tk.StringVar(value="0.55")

        tk.Label(cfg, text="Stage:", fg="#e5e7eb", bg="#1f2937", font=("Segoe UI", 9)).grid(row=0, column=0, padx=(10, 4), pady=8, sticky="e")
        ttk.Combobox(cfg, textvariable=self.stage_var, values=STAGES, state="readonly", width=7).grid(row=0, column=1, padx=(0, 12), pady=8)

        tk.Label(cfg, text="Strategy:", fg="#e5e7eb", bg="#1f2937", font=("Segoe UI", 9)).grid(row=0, column=2, padx=(4, 4), pady=8, sticky="e")
        ttk.Combobox(cfg, textvariable=self.strat_var, values=STRATEGIES, state="readonly", width=11).grid(row=0, column=3, padx=(0, 12), pady=8)

        tk.Label(cfg, text="Min Batt (V):", fg="#e5e7eb", bg="#1f2937", font=("Segoe UI", 9)).grid(row=0, column=4, padx=(4, 4), pady=8, sticky="e")
        tk.Entry(cfg, textvariable=self.min_batt_var, width=6, font=("Consolas", 10)).grid(row=0, column=5, padx=(0, 10), pady=8)

        tk.Label(cfg, text="Max Dist (m):", fg="#e5e7eb", bg="#1f2937", font=("Segoe UI", 9)).grid(row=1, column=0, padx=(10, 4), pady=(0, 8), sticky="e")
        tk.Entry(cfg, textvariable=self.dist_var, width=7, font=("Consolas", 10)).grid(row=1, column=1, padx=(0, 12), pady=(0, 8))

        tk.Label(cfg, text="Initial Gap (m):", fg="#e5e7eb", bg="#1f2937", font=("Segoe UI", 9)).grid(row=1, column=2, padx=(4, 4), pady=(0, 8), sticky="e")
        tk.Entry(cfg, textvariable=self.init_gap_var, width=7, font=("Consolas", 10)).grid(row=1, column=3, padx=(0, 12), pady=(0, 8))

        tk.Label(cfg, text="Stop LiDAR (m):", fg="#e5e7eb", bg="#1f2937", font=("Segoe UI", 9)).grid(row=1, column=4, padx=(4, 4), pady=(0, 8), sticky="e")
        tk.Entry(cfg, textvariable=self.stop_lidar_var, width=6, font=("Consolas", 10)).grid(row=1, column=5, padx=(0, 10), pady=(0, 8))

        # Action Buttons
        act_row = tk.Frame(root, bg="#111827")
        act_row.pack(pady=6)
        self.check_btn = tk.Button(
            act_row, text="CHECK FLEET (BATT + LIDAR)", font=("Segoe UI", 10, "bold"),
            fg="#ffffff", bg="#2563eb", activebackground="#1d4ed8", width=24, height=2,
            command=self.start_check_fleet
        )
        self.check_btn.pack(side=tk.LEFT, padx=6)

        self.start_btn = tk.Button(
            act_row, text="START 3-ROVER PLATOON", font=("Segoe UI", 10, "bold"),
            fg="#ffffff", bg="#059669", activebackground="#047857", width=24, height=2,
            command=self.start_platoon
        )
        self.start_btn.pack(side=tk.LEFT, padx=6)

        # Output Log Box
        self.log_box = scrolledtext.ScrolledText(
            root, height=13, bg="#0f172a", fg="#cbd5e1", font=("Consolas", 9), state="disabled"
        )
        self.log_box.pack(fill=tk.BOTH, expand=True, padx=16, pady=(6, 12))

        root.bind("<space>", lambda _e: self.trigger_estop("ALL"))
        root.bind("<Escape>", lambda _e: self.trigger_estop("ALL"))

    def log(self, msg: str):
        def _append():
            self.log_box.configure(state="normal")
            self.log_box.insert(tk.END, f"[{time.strftime('%H:%M:%S')}] {msg}\n")
            self.log_box.see(tk.END)
            self.log_box.configure(state="disabled")
        self.root.after(0, _append)

    def trigger_estop(self, target: str):
        ips = list(ROVERS.values()) if target == "ALL" else [ROVERS[target]]
        payload = json.dumps({
            "type": "ESTOP", "target": target, "ts_ns": time.monotonic_ns(),
        }).encode("utf-8")
        sent = 0
        for _ in range(8):
            for ip in ips:
                try:
                    self.sock.sendto(payload, (ip, ESTOP_PORT))
                    sent += 1
                except OSError:
                    pass
            time.sleep(0.005)
        ts = time.strftime("%H:%M:%S")
        self.status_lbl.config(text=f"E-STOP SENT ({target}) @ {ts} ({sent} pkts)", fg="#f87171")
        self.log(f"E-STOP SENT -> {target} ({sent} UDP pkts)")

    def start_check_fleet(self):
        threading.Thread(target=self._check_fleet_worker, daemon=True).start()

    def _check_fleet_worker(self):
        self.log("Checking R1, R2, R3 LiDAR & Battery...")
        script = (
            "import time,json,serial\n"
            "from lidar_module import LidarModule\n"
            "l=LidarModule(); l.start(); time.sleep(0.8); info=l.get_forward_gap_info(0.5); l.stop()\n"
            "s=serial.Serial('/dev/ttyAMA0',115200,timeout=0.1); vs=[]; t0=time.monotonic()\n"
            "while time.monotonic()-t0<0.8:\n"
            " ln=s.readline().decode('utf-8','ignore').strip()\n"
            " if ln.startswith('{'):\n"
            "  try:\n"
            "   d=json.loads(ln)\n"
            "   if d.get('T')==1001 and 'v' in d: vs.append(float(d['v']))\n"
            "  except Exception: pass\n"
            "s.close()\n"
            "v=round(sum(vs)/len(vs)/100,2) if vs else None\n"
            "print('CHK:' + json.dumps({'batt_v':v,'gap_m':info.get('gap_m'),'valid':info.get('valid')}))\n"
        )
        b64 = base64.b64encode(script.encode("utf-8")).decode("ascii")
        remote_cmd = f"import base64; exec(base64.b64decode('{b64}').decode())"

        def _chk_ssh(rid):
            try:
                ssh = paramiko.SSHClient(); ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
                ssh.connect(ROVERS[rid], port=22, username=SSH_USER, password=SSH_PASS, timeout=4)
                _, out, err = ssh.exec_command(f'cd /home/ws/ugv_rpi && /home/ws/ugv_rpi/ugv-env/bin/python3 -c "{remote_cmd}"', timeout=8)
                txt = out.read().decode() + err.read().decode()
                ssh.close()
                for ln in txt.splitlines():
                    if "CHK:" in ln:
                        self.log(f"{rid}: {ln.split('CHK:', 1)[1]}")
                        return
                self.log(f"{rid}: {txt.strip()[-180:]}")
            except Exception as exc:
                self.log(f"{rid} ERROR: {exc}")

        def _chk_r3():
            tname = None
            try:
                treq = urllib.request.Request(f"http://{ROVERS['R3']}:8888/api/terminals", data=b"", method="POST", headers={"Authorization": f"token {R3_TOK}"})
                with urllib.request.urlopen(treq, timeout=4) as resp:
                    tname = json.loads(resp.read().decode())["name"]
                ws = websocket.create_connection(f"ws://{ROVERS['R3']}:8888/terminals/websocket/{tname}?token={R3_TOK}", timeout=8)
                ws.send(json.dumps(["stdin", f'/home/ragul/ugv_env/bin/python3 -c "{remote_cmd}"\n']))
                out = ""; t0 = time.time()
                while time.time() - t0 < 5.0:
                    try:
                        ws.settimeout(0.4); m = json.loads(ws.recv())
                        if m[0] == "stdout":
                            out += m[1]
                            if '"valid":' in out and "}" in out.split('"valid":')[-1]:
                                break
                    except Exception:
                        pass
                ws.close()
                for ln in out.splitlines():
                    if "CHK:" in ln and "print" not in ln:
                        self.log(f"R3: {ln.split('CHK:', 1)[1]}")
                        return
            except Exception as exc:
                self.log(f"R3 ERROR: {exc}")
            finally:
                if tname:
                    try: urllib.request.urlopen(urllib.request.Request(f"http://{ROVERS['R3']}:8888/api/terminals/{tname}", method="DELETE", headers={"Authorization": f"token {R3_TOK}"}), timeout=3)
                    except Exception: pass

        ts = [threading.Thread(target=_chk_ssh, args=("R1",), daemon=True),
              threading.Thread(target=_chk_ssh, args=("R2",), daemon=True),
              threading.Thread(target=_chk_r3, daemon=True)]
        for t in ts: t.start()
        for t in ts: t.join()
        self.log("Fleet check finished.")

    def start_platoon(self):
        if self.running_platoon:
            self.log("Platoon run already active!")
            return
        try:
            stage = self.stage_var.get()
            strat = self.strat_var.get()
            dist = float(self.dist_var.get())
            igap = float(self.init_gap_var.get())
            min_batt = float(self.min_batt_var.get())
            stop_lidar = float(self.stop_lidar_var.get())
        except ValueError:
            self.log("Invalid numeric parameters!")
            return
        self.running_platoon = True
        self.start_btn.configure(state="disabled")
        self.status_lbl.config(text=f"RUNNING {stage.upper()} ({strat}) — SPACE/ESC TO E-STOP", fg="#fbbf24")
        threading.Thread(target=self._platoon_worker, args=(stage, strat, dist, igap, min_batt, stop_lidar), daemon=True).start()

    def _platoon_worker(self, stage: str, strat: str, dist: float, igap: float, min_batt: float, stop_lidar: float):
        r3_ready = threading.Event()
        r3_done = threading.Event()
        ssh1 = ssh2 = None
        log_prefix = f"{stage}_{strat}"
        try:
            self.log(f"Starting R3 ({stage}/{strat}, init_gap={igap}, min_batt={min_batt}V)...")
            def _r3():
                tname = None
                try:
                    treq = urllib.request.Request(f"http://{ROVERS['R3']}:8888/api/terminals", data=b"", method="POST", headers={"Authorization": f"token {R3_TOK}"})
                    with urllib.request.urlopen(treq, timeout=5) as resp:
                        tname = json.loads(resp.read().decode())["name"]
                    ws = websocket.create_connection(f"ws://{ROVERS['R3']}:8888/terminals/websocket/{tname}?token={R3_TOK}", timeout=60)
                    cmd = (
                        f"/home/ragul/ugv_env/bin/python3 -u p5_platoon_controller.py R3 "
                        f"--stage {stage} --strategy {strat} --initial-gap-m {igap} --min-battery-v {min_batt}\n"
                    )
                    ws.send(json.dumps(["stdin", cmd]))
                    out = ""; t0 = time.time()
                    while time.time() - t0 < 55.0:
                        try:
                            ws.settimeout(0.5); m = json.loads(ws.recv())
                            if m[0] == "stdout":
                                out += m[1]
                                if "[R3] Ready" in out and not r3_ready.is_set():
                                    r3_ready.set()
                                if "Log saved:" in out or "RuntimeError" in out or "Traceback" in out:
                                    if "RuntimeError" in out or "Traceback" in out:
                                        self.log(f"R3 ERR: {out.strip().splitlines()[-1]}")
                                    break
                        except Exception:
                            pass
                    ws.close()
                except Exception as exc:
                    self.log(f"R3 thread error: {exc}")
                finally:
                    r3_done.set()
                    if tname:
                        try:
                            urllib.request.urlopen(urllib.request.Request(f"http://{ROVERS['R3']}:8888/api/terminals/{tname}", method="DELETE", headers={"Authorization": f"token {R3_TOK}"}), timeout=3)
                        except Exception:
                            pass

            threading.Thread(target=_r3, daemon=True).start()
            if not r3_ready.wait(timeout=12.0):
                self.log("ABORT: R3 failed startup gate!")
                return
            self.log("R3 Ready! Starting R2...")

            ssh2 = paramiko.SSHClient(); ssh2.set_missing_host_key_policy(paramiko.AutoAddPolicy())
            ssh2.connect(ROVERS["R2"], port=22, username=SSH_USER, password=SSH_PASS, timeout=5)
            ch2 = ssh2.get_transport().open_session()
            ch2.exec_command(
                f"cd /home/ws/ugv_rpi && /home/ws/ugv_rpi/ugv-env/bin/python3 -u p5_platoon_controller.py R2 "
                f"--stage {stage} --strategy {strat} --initial-gap-m {igap} --min-battery-v {min_batt}"
            )
            r2_out = ""; r2_ok = False; t_w = time.time()
            while time.time() - t_w < 12.0:
                if ch2.recv_ready():
                    r2_out += ch2.recv(4096).decode("utf-8", errors="ignore")
                    if "[R2] Ready" in r2_out:
                        r2_ok = True; break
                if ch2.exit_status_ready():
                    break
                time.sleep(0.05)
            if not r2_ok:
                self.log(f"ABORT: R2 failed startup gate! {r2_out}")
                return
            self.log(f"R2 Ready! Launching R1 (max_dist={dist}m, stop_lidar={stop_lidar}m)...")

            ssh1 = paramiko.SSHClient(); ssh1.set_missing_host_key_policy(paramiko.AutoAddPolicy())
            ssh1.connect(ROVERS["R1"], port=22, username=SSH_USER, password=SSH_PASS, timeout=5)
            _, out1, _ = ssh1.exec_command(
                f"cd /home/ws/ugv_rpi && /home/ws/ugv_rpi/ugv-env/bin/python3 -u p5_platoon_controller.py R1 "
                f"--stage {stage} --strategy {strat} --distance {dist} --stop-lidar-m {stop_lidar} --min-battery-v {min_batt}"
            )
            self.log(out1.read().decode().strip())

            t_fin = time.time()
            while not ch2.exit_status_ready() and time.time() - t_fin < 30.0:
                time.sleep(0.1)
            r3_done.wait(timeout=15.0)

            # Pull logs
            sftp1 = ssh1.open_sftp(); sftp1.get(f"/home/ws/ugv_rpi/{log_prefix}_r1_log.json", f"logs/{log_prefix}_r1_gui_log.json"); sftp1.close()
            sftp2 = ssh2.open_sftp(); sftp2.get(f"/home/ws/ugv_rpi/{log_prefix}_r2_log.json", f"logs/{log_prefix}_r2_gui_log.json"); sftp2.close()
            req3 = urllib.request.Request(f"http://{ROVERS['R3']}:8888/api/contents/{log_prefix}_r3_log.json", headers={"Authorization": f"token {R3_TOK}"})
            with urllib.request.urlopen(req3, timeout=5) as resp:
                r3_json = json.loads(json.loads(resp.read().decode())["content"])
            with open(f"logs/{log_prefix}_r3_gui_log.json", "w") as f:
                json.dump(r3_json, f, indent=2)

            for rid in ("r1", "r2", "r3"):
                with open(f"logs/{log_prefix}_{rid}_gui_log.json") as f:
                    s = json.load(f)["samples"]
                last = s[-1] if s else {}
                self.log(
                    f"[{rid.upper()}] x={last.get('x_m')}m | v={last.get('v_mps')}m/s | "
                    f"yaw={last.get('yaw_deg')}° | state={last.get('state')} ({last.get('reason')})"
                )
            self.log(f"Run complete! Logs saved to logs/{log_prefix}_r*_gui_log.json")
        except Exception as exc:
            self.log(f"ERROR: {exc}")
        finally:
            if ssh1: ssh1.close()
            if ssh2: ssh2.close()
            self.running_platoon = False
            self.root.after(0, lambda: self.start_btn.configure(state="normal"))
            self.root.after(0, lambda: self.status_lbl.config(text="ARMED — Press SPACE, ESC, or click STOP", fg="#34d399"))


def main():
    root = tk.Tk()
    PlatoonP5ControlApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()

