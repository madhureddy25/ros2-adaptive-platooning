#!/usr/bin/env python3
"""
p4_estop_gui.py -- PLATOON-X Run Control & Emergency Stop Desktop GUI.

Features:
  - Huge red EMERGENCY STOP ALL [SPACE / ESC] + per-rover STOP buttons (UDP 5005)
  - Configurable Distance (m), Initial Gap (m), Target Gap (m)
  - CHECK FLEET button (online status, live battery, live forward LiDAR)
  - START 3-ROVER PLATOON button (launches R3 -> R2 -> R1 and pulls logs to logs/)
"""
import json
import socket
import threading
import time
import tkinter as tk
from tkinter import scrolledtext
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


class PlatoonControlApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("PLATOON-X Control & Emergency Stop")
        self.root.geometry("540x560")
        self.root.configure(bg="#111827")
        self.root.attributes("-topmost", True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.running_platoon = False

        tk.Label(
            root, text="PLATOON-X CONTROL & E-STOP", font=("Segoe UI", 15, "bold"),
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

        # Parameters Frame
        cfg = tk.Frame(root, bg="#1f2937", bd=1, relief="solid")
        cfg.pack(fill=tk.X, padx=16, pady=8)

        self.dist_var = tk.StringVar(value="3.0")
        self.init_gap_var = tk.StringVar(value="1.07")
        self.tgt_gap_var = tk.StringVar(value="1.00")

        for idx, (lbl, var) in enumerate([
            ("R1 Distance (m):", self.dist_var),
            ("Initial Gap (m):", self.init_gap_var),
            ("Target Gap (m):", self.tgt_gap_var),
        ]):
            tk.Label(cfg, text=lbl, fg="#e5e7eb", bg="#1f2937", font=("Segoe UI", 9)).grid(row=0, column=idx*2, padx=(8, 2), pady=8)
            tk.Entry(cfg, textvariable=var, width=6, font=("Consolas", 10)).grid(row=0, column=idx*2+1, padx=(0, 8), pady=8)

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
            root, height=11, bg="#0f172a", fg="#cbd5e1", font=("Consolas", 9), state="disabled"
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
        import base64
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
                _, out, err = ssh.exec_command(f'cd /home/ws/ugv_rpi && /home/ws/ugv_rpi/ugv-env/bin/python3 -c "{remote_cmd}"', timeout=6)
                txt = out.read().decode() + err.read().decode()
                ssh.close()
                matched = False
                for ln in txt.splitlines():
                    if "CHK:" in ln:
                        self.log(f"{rid}: {ln.split('CHK:', 1)[1]}")
                        matched = True
                if not matched:
                    self.log(f"{rid}: {txt.strip()[-180:]}")
            except Exception as exc:
                self.log(f"{rid} ERROR: {exc}")

        def _chk_r3():
            tname = None
            try:
                treq = urllib.request.Request(f"http://{ROVERS['R3']}:8888/api/terminals", data=b"", method="POST", headers={"Authorization": f"token {R3_TOK}"})
                with urllib.request.urlopen(treq, timeout=4) as resp:
                    tname = json.loads(resp.read().decode())["name"]
                ws = websocket.create_connection(f"ws://{ROVERS['R3']}:8888/terminals/websocket/{tname}?token={R3_TOK}", timeout=6)
                ws.send(json.dumps(["stdin", f'/home/ragul/ugv_env/bin/python3 -c "{remote_cmd}"\n']))
                out = ""; t0 = time.time()
                while time.time() - t0 < 4.5:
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
            dist = float(self.dist_var.get())
            igap = float(self.init_gap_var.get())
            tgap = float(self.tgt_gap_var.get())
        except ValueError:
            self.log("Invalid numeric parameters!")
            return
        self.running_platoon = True
        self.start_btn.configure(state="disabled")
        self.status_lbl.config(text="RUNNING 3-ROVER PLATOON — SPACE/ESC TO E-STOP", fg="#fbbf24")
        threading.Thread(target=self._platoon_worker, args=(dist, igap, tgap), daemon=True).start()

    def _platoon_worker(self, dist: float, igap: float, tgap: float):
        r3_ready = threading.Event()
        r3_done = threading.Event()
        ssh1 = ssh2 = None
        try:
            self.log(f"Starting R3 (init_gap={igap}, tgt_gap={tgap})...")
            def _r3():
                tname = None
                try:
                    treq = urllib.request.Request(f"http://{ROVERS['R3']}:8888/api/terminals", data=b"", method="POST", headers={"Authorization": f"token {R3_TOK}"})
                    with urllib.request.urlopen(treq, timeout=5) as resp:
                        tname = json.loads(resp.read().decode())["name"]
                    ws = websocket.create_connection(f"ws://{ROVERS['R3']}:8888/terminals/websocket/{tname}?token={R3_TOK}", timeout=45)
                    ws.send(json.dumps(["stdin", f"/home/ragul/ugv_env/bin/python3 p4_distance_platoon.py R3 --initial-gap-m {igap} --target-gap-m {tgap}\n"]))
                    out = ""; t0 = time.time()
                    while time.time() - t0 < 40.0:
                        try:
                            ws.settimeout(0.5); m = json.loads(ws.recv())
                            if m[0] == "stdout":
                                out += m[1]
                                if "[R3] Ready." in out and not r3_ready.is_set():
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
            ch2.exec_command(f"cd /home/ws/ugv_rpi && /home/ws/ugv_rpi/ugv-env/bin/python3 -u p4_distance_platoon.py R2 --initial-gap-m {igap} --target-gap-m {tgap}")
            r2_out = ""; r2_ok = False; t_w = time.time()
            while time.time() - t_w < 12.0:
                if ch2.recv_ready():
                    r2_out += ch2.recv(4096).decode("utf-8", errors="ignore")
                    if "[R2] Ready." in r2_out:
                        r2_ok = True; break
                if ch2.exit_status_ready():
                    break
                time.sleep(0.05)
            if not r2_ok:
                self.log(f"ABORT: R2 failed startup gate! {r2_out}")
                return
            self.log(f"R2 Ready! Launching R1 (--distance {dist})...")

            ssh1 = paramiko.SSHClient(); ssh1.set_missing_host_key_policy(paramiko.AutoAddPolicy())
            ssh1.connect(ROVERS["R1"], port=22, username=SSH_USER, password=SSH_PASS, timeout=5)
            _, out1, _ = ssh1.exec_command(f"cd /home/ws/ugv_rpi && /home/ws/ugv_rpi/ugv-env/bin/python3 -u p4_distance_platoon.py R1 --distance {dist}")
            self.log(out1.read().decode().strip())

            t_fin = time.time()
            while not ch2.exit_status_ready() and time.time() - t_fin < 25.0:
                time.sleep(0.1)
            r3_done.wait(timeout=15.0)

            # Pull logs
            sftp1 = ssh1.open_sftp(); sftp1.get("/home/ws/ugv_rpi/p4_r1_log.json", "logs/p4_r1_gui_log.json"); sftp1.close()
            sftp2 = ssh2.open_sftp(); sftp2.get("/home/ws/ugv_rpi/p4_r2_log.json", "logs/p4_r2_gui_log.json"); sftp2.close()
            req3 = urllib.request.Request(f"http://{ROVERS['R3']}:8888/api/contents/p4_r3_log.json", headers={"Authorization": f"token {R3_TOK}"})
            with urllib.request.urlopen(req3, timeout=5) as resp:
                r3_json = json.loads(json.loads(resp.read().decode())["content"])
            with open("logs/p4_r3_gui_log.json", "w") as f:
                json.dump(r3_json, f, indent=2)

            for rid in ("r1", "r2", "r3"):
                with open(f"logs/p4_{rid}_gui_log.json") as f:
                    s = json.load(f)["samples"]
                last = s[-1] if s else {}
                self.log(f"[{rid.upper()}] dist={last.get('distance_m')}m | yaw={last.get('yaw_deg')}° | state={last.get('state')} ({last.get('reason')})")
            self.log("Run complete! Logs saved to logs/p4_r*_gui_log.json")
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
    PlatoonControlApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
