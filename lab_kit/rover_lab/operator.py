"""
operator.py - the operator link of one rover (UDP port 5005, same port and E-stop packet as p4_estop_gui.py).

Received (JSON):
  {"type":"ESTOP","target":"ALL"|"R1"..,"ts_ns":..}   P4 GUI packet, unchanged. Applied AT ONCE from this thread
                                                       (motors to 0 before the next control cycle) and latched.
  {"type":"HB","seq":n}                                operator heartbeat (laptop GUI / orchestrator, 5 Hz)
  {"type":"START","target":"ALL"|rover,"run_id":..}    start the run (run_id must match if given)
  {"type":"STOP","target":"ALL"|rover}                 controlled stop request (leader brakes, then done)
  {"type":"PING","n":..}                               -> {"type":"PONG", ...} (T10 round trip)
Replies go back to the sender: ESTOP_ACK (with the rover-side time from packet arrival to the zero command),
START_ACK, STOP_ACK, PONG. The rover sends its live status to the address of the last HB / START packet,
port 5010 (laptop status port).
"""
from __future__ import annotations

import json
import math
import socket
import threading
import time
from typing import Callable, Optional


class OperatorChannel:
    def __init__(self, rover: str, port: int, status_port: int = 5010, bind_ip: str = "0.0.0.0",
                 on_estop: Optional[Callable[[dict], Optional[float]]] = None, run_id: str = "") -> None:
        self.rover = rover
        self.status_port = status_port
        self.on_estop = on_estop
        self.run_id = run_id
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((bind_ip, port))
        self.sock.settimeout(0.2)
        self.estop = False
        self.estop_info: dict = {}
        self.stop_req = False
        self.start_evt = threading.Event()
        self.start_info: dict = {}
        self.t_last_hb: Optional[float] = None
        self.hb_count = 0
        self.operator_addr: Optional[tuple] = None
        self.log: list = []
        self._run = True
        self._th = threading.Thread(target=self._loop, name=f"op-{rover}", daemon=True)
        self._th.start()

    def _targets_me(self, d: dict) -> bool:
        return d.get("target", "ALL") in ("ALL", self.rover, None)

    def _reply(self, addr, d: dict) -> None:
        try:
            self.sock.sendto(json.dumps(d).encode(), addr)
        except OSError:
            pass

    def _loop(self) -> None:
        while self._run:
            try:
                data, addr = self.sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            t_rx = time.monotonic()
            try:
                d = json.loads(data.decode("utf-8"))
            except Exception:
                continue
            if not isinstance(d, dict):
                continue
            typ = d.get("type")
            if typ == "ESTOP" and self._targets_me(d):
                t_zero = None
                first = not self.estop
                if first and self.on_estop is not None:
                    try:
                        t_zero = self.on_estop(d)
                    except Exception:
                        t_zero = None
                self.estop = True
                if first:                                  # the 8x burst: keep the FIRST packet's arrival time
                    self.estop_info = dict(d, t_rx=t_rx, src=addr[0], t_zero=t_zero)
                self.log.append(dict(t=t_rx, type="ESTOP", src=addr[0]))
                self._reply(addr, dict(type="ESTOP_ACK", rover=self.rover, ts_ns=d.get("ts_ns"),
                                       rx_to_zero_ms=(round(1000 * (t_zero - t_rx), 2) if t_zero else None)))
            elif typ == "HB":
                self.t_last_hb = t_rx
                self.hb_count += 1
                self.operator_addr = (addr[0], int(d.get("status_port", self.status_port)))
            elif typ == "START" and self._targets_me(d):
                rid = d.get("run_id")
                if rid and self.run_id and rid != self.run_id:
                    self._reply(addr, dict(type="START_NACK", rover=self.rover, reason=f"run_id {rid} != {self.run_id}"))
                    continue
                self.operator_addr = (addr[0], int(d.get("status_port", self.status_port)))
                self.start_info = dict(d, t_rx=t_rx)
                self.start_evt.set()
                self._reply(addr, dict(type="START_ACK", rover=self.rover))
            elif typ == "STOP" and self._targets_me(d):
                self.stop_req = True
                self.log.append(dict(t=t_rx, type="STOP", src=addr[0]))
                self._reply(addr, dict(type="STOP_ACK", rover=self.rover))
            elif typ == "PING":
                self._reply(addr, dict(type="PONG", rover=self.rover, n=d.get("n"), ts_ns=d.get("ts_ns")))

    def hb_age(self) -> float:
        return math.inf if self.t_last_hb is None else time.monotonic() - self.t_last_hb

    def send_status(self, d: dict) -> None:
        if self.operator_addr is not None:
            try:
                self.sock.sendto(json.dumps(d, default=str).encode(), self.operator_addr)
            except OSError:
                pass

    def close(self) -> None:
        self._run = False
        try:
            self.sock.close()
        except OSError:
            pass
        self._th.join(timeout=0.5)
