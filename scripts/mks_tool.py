#!/usr/bin/env python3
"""Simple GUI to read/edit all 6 MKS drivers on one daisy-chained RS485 bus (USB-RS485 adapter).

Run:  python3 scripts/mks_tool.py          (real bus; disconnect the Teensy from RS485 first)
      python3 scripts/mks_tool.py --mock   (fake drivers, UI preview)
Codec / parameter table: scripts/mks_rs485.py.  Motion commands are locked until ARM is ticked.
"""
import argparse
import json
import os
import queue
import termios
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from mks_rs485 import (AXES, COUNTS_PER_REV, MAX_MA, PARAMS, RUN_STATE, WRITE_ONLY, Bus, FakeSerial,
                       MksError, be, speed_bytes)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ROWS = [(k, label, cmd, ch) for k, label, _, _, cmd, ch in PARAMS] + list(WRITE_ONLY)
COLORS = {"": "white", "changed": "#fff3a0", "ok": "#c8f0c8", "err": "#f5b5b5"}
SMALL = ("", 9)
DATA_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "data", "mks_config")


def to_text(value, choices):
    if isinstance(choices, list):
        return next((c for c in choices if int(c.split()[0]) == value), str(value))
    return str(value)


def to_int(text):
    return int(text.split()[0], 0)


class App:
    def __init__(self, root, mock):
        self.root, self.mock, self.bus = root, mock, None
        self.addrs = [a for _, _, a in AXES]
        self.jobs, self.ui = queue.Queue(), queue.Queue()
        self.live, self.armed, self.logcsv = tk.BooleanVar(), tk.BooleanVar(), tk.BooleanVar()
        self.logf = None  # Live-status CSV while Log CSV is ticked
        self.cells = {}   # (key, col) -> [StringVar, widget, original int or None]
        self.status = {}  # col -> StringVar
        style = ttk.Style(root)
        style.theme_use("clam")
        for name, color in COLORS.items():
            for w in ("TEntry", "TCombobox"):
                style.configure(f"{name}.{w}", fieldbackground=color)
                style.map(f"{name}.{w}", fieldbackground=[("readonly", color)])
                style.configure(f"{name}.{w}", padding=1)  # compact rows: 30+ params x 6 axes on one screen
        for w in ("TEntry", "TCombobox"):
            style.configure(w, padding=1)
        style.configure("Small.TButton", padding=0, font=SMALL)
        style.configure("Stop.TButton", background="#d33", foreground="white", font=("", 11, "bold"))
        self._build()
        threading.Thread(target=self._worker, daemon=True).start()
        root.after(50, self._pump)

    # ---------- layout ----------
    def _build(self):
        r = self.root
        r.title("MKS 6-axis RS485 tool" + (" [MOCK]" if self.mock else ""))
        top = ttk.Frame(r, padding=4)
        top.pack(fill="x")
        self.port = ttk.Combobox(top, width=16, values=self._ports())
        self.port.set((self.port["values"] or [""])[0])
        self.baud = ttk.Combobox(top, width=8, values=[9600, 19200, 38400, 57600, 115200, 256000])
        self.baud.set(115200)
        for w in (ttk.Label(top, text="Port"), self.port, ttk.Button(top, text="↻", width=2, command=self._refresh),
                  ttk.Label(top, text="Baud"), self.baud,
                  ttk.Button(top, text="Connect", command=self.connect),
                  ttk.Button(top, text="Read all", command=self.read_all),
                  ttk.Button(top, text="Write changed", command=self.write_changed),
                  ttk.Button(top, text="Save…", command=self.save),
                  ttk.Button(top, text="Load…", command=self.load),
                  ttk.Checkbutton(top, text="Live status", variable=self.live),
                  ttk.Checkbutton(top, text="Log CSV", variable=self.logcsv)):
            w.pack(side="left", padx=2)
        ttk.Button(top, text="STOP ALL", style="Stop.TButton", command=self.stop_all).pack(side="right", padx=4)

        grid = ttk.Frame(r, padding=4)
        for c, (joint, model, addr) in enumerate(AXES):
            ttk.Label(grid, text=f"{joint} · {model} · addr {addr}", font=("", 10, "bold")).grid(row=0, column=c + 1)
        for c in range(6):  # live status + per-axis buttons right under the header
            v = tk.StringVar(value="-")
            ttk.Label(grid, textvariable=v, font=("monospace", 8), foreground="#333").grid(row=1, column=c + 1)
            self.status[c] = v
            f = ttk.Frame(grid)
            f.grid(row=2, column=c + 1, pady=(0, 4))
            ttk.Button(f, text="Release prot.", style="Small.TButton", command=lambda c=c: self.simple(c, 0x3D, "release protect")).pack(side="left")
            ttk.Button(f, text="Restart", style="Small.TButton", command=lambda c=c: self.simple(c, 0x41, "restart", ask=True)).pack(side="left")
        ttk.Label(grid, text="live status", foreground="#555").grid(row=1, column=0, sticky="w")
        for i, (key, label, cmd, choices) in enumerate(ROWS, start=3):
            ttk.Label(grid, text=f"{label}  [{cmd:02X}]", font=SMALL).grid(row=i, column=0, sticky="w")
            for c in range(6):
                var = tk.StringVar()
                if isinstance(choices, list):
                    w = ttk.Combobox(grid, textvariable=var, values=choices, width=12, state="readonly", font=SMALL)
                else:
                    w = ttk.Entry(grid, textvariable=var, width=14, font=SMALL)
                w.grid(row=i, column=c + 1, padx=1, pady=0)
                self.cells[key, c] = [var, w, None]
                var.trace_add("write", lambda *_, k=key, c=c: self._recolor(k, c))

        mo = ttk.LabelFrame(r, text="Motion (locked until ARM)", padding=4)
        mo.pack(side="bottom", fill="x", padx=4)
        ttk.Checkbutton(mo, text="ARM", variable=self.armed).pack(side="left")
        self.m_axis = ttk.Combobox(mo, width=5, state="readonly", values=[j for j, _, _ in AXES])
        self.m_axis.current(0)
        self.m_kind = ttk.Combobox(mo, width=16, state="readonly",
                                   values=["Rel ° (F4)", "Abs ° (F5)", "Speed CW (F6)", "Speed CCW (F6)"])
        self.m_kind.current(0)
        self.m_val, self.m_rpm, self.m_acc = tk.StringVar(value="10"), tk.StringVar(value="30"), tk.StringVar(value="2")
        for w in (self.m_axis, self.m_kind, ttk.Label(mo, text="°"), ttk.Entry(mo, textvariable=self.m_val, width=7),
                  ttk.Label(mo, text="RPM"), ttk.Entry(mo, textvariable=self.m_rpm, width=6),
                  ttk.Label(mo, text="acc"), ttk.Entry(mo, textvariable=self.m_acc, width=4),
                  ttk.Button(mo, text="Go", command=self.go),
                  ttk.Button(mo, text="Stop axis", command=lambda: self.motion(0xF7, b"", "stop", ask=False)),
                  ttk.Button(mo, text="Enable", command=lambda: self.motion(0xF3, b"\x01", "enable")),
                  ttk.Button(mo, text="Disable", command=lambda: self.motion(0xF3, b"\x00", "disable")),
                  ttk.Button(mo, text="Set zero", command=lambda: self.motion(0x92, b"", "set current position as zero")),
                  ttk.Button(mo, text="GoHome", command=lambda: self.motion(0x91, b"", "GO HOME (motor moves)")),
                  ttk.Button(mo, text="Calibrate", command=lambda: self.motion(
                      0x80, b"\x00", "CALIBRATE encoder — motor MUST be unloaded (decoupled from the arm)")),
                  ttk.Button(mo, text="Restore default", command=self.restore)):
            w.pack(side="left", padx=2)

        self.logbox = tk.Text(r, height=5, font=("monospace", 9))
        self.logbox.pack(side="bottom", fill="x", padx=4, pady=4, before=mo)
        grid.pack(fill="both", expand=True)  # packed last: the table gets what remains

    def _ports(self):
        from serial.tools import list_ports
        return (["MOCK"] if self.mock else []) + [p.device for p in list_ports.comports()]

    def _refresh(self):
        self.port["values"] = self._ports()

    # ---------- threading helpers ----------
    def post(self, fn):
        self.ui.put(fn)

    def log(self, s):
        self.post(lambda: (self.logbox.insert("end", s + "\n"), self.logbox.see("end")))

    def _pump(self):
        while not self.ui.empty():
            self.ui.get()()
        self.root.after(50, self._pump)

    def submit(self, fn):
        if not self.bus:
            messagebox.showwarning("MKS", "Connect first")
            return
        self.jobs.put(fn)

    def _worker(self):
        while True:
            try:
                job = self.jobs.get(timeout=0.002 if self.logf else 0.2)  # logging: poll back-to-back
            except queue.Empty:
                if self.live.get() and self.bus:
                    self._poll()
                continue
            try:
                job()
            except (MksError, OSError, termios.error) as e:  # termios.error: USB unplugged mid-request (not an OSError)
                self.log(f"ERROR {e}")

    def _log_file(self):
        """Open/close data/motion/<date>/mks_<time>.csv with the Log CSV box: every Live-status read.
        While logging only the Motion axis is polled, back-to-back (all six every 0.2 s is ~260 ms per axis)."""
        if self.logcsv.get() and not self.logf:
            path = os.path.join(ROOT, "data", "motion", time.strftime("%Y-%m-%d/mks_%Y-%m-%d_%H%M%S.csv"))
            os.makedirs(os.path.dirname(path), exist_ok=True)
            self.logf = open(path, "w", buffering=1)
            self.logf.write("t,joint,encoder_motor_deg,rpm\n")
            self.log(f"logging live status to {path}")
        elif not self.logcsv.get() and self.logf:
            self.logf.close()
            self.logf = None

    def _poll(self):
        self._log_file()
        for c in [self.m_axis.current()] if self.logf else range(len(self.addrs)):
            addr = self.addrs[c]
            try:
                s = self.bus.read_status(addr)
            except (MksError, OSError, termios.error):
                self.post(lambda c=c: self.status[c].set("NO REPLY"))
                continue
            if self.logf:
                self.logf.write(f"{time.monotonic():.4f},{AXES[c][0]},{s['encoder'] * 360 / COUNTS_PER_REV:.3f},{s['rpm']}\n")
            text = (f"{RUN_STATE.get(s['run'], s['run'])}  en={s['en']} prot={s['protected']}\n"
                    f"{s['encoder'] * 360 / COUNTS_PER_REV:9.2f}° {s['rpm']:5d} rpm\n"
                    f"err {s['error'] * 360 / 51200:.2f}°  io {s['io']:04b}")
            self.post(lambda c=c, t=text: self.status[c].set(t))

    # ---------- cells ----------
    def _recolor(self, key, c):
        var, w, orig = self.cells[key, c]
        try:
            state = "" if var.get() == "" else ("" if orig is not None and to_int(var.get()) == orig else "changed")
        except ValueError:
            state = "err"
        self._paint(w, state)

    def _paint(self, w, state):
        w.configure(style=f"{state}.{'TCombobox' if isinstance(w, ttk.Combobox) else 'TEntry'}")

    def _set_read(self, c, cfg):
        for key, _, _, choices in ROWS:
            if key in cfg:
                cell = self.cells[key, c]
                cell[2] = cfg[key]
                cell[0].set(to_text(cfg[key], choices))

    # ---------- actions ----------
    def connect(self):
        if self.bus:
            self.bus.close()
        try:
            port = self.port.get()
            self.bus = Bus(FakeSerial(), self.log) if port == "MOCK" else Bus.open(port, int(self.baud.get()), self.log)
            self.log(f"connected {port} @ {self.baud.get()}")
            self.read_all()
        except Exception as e:  # serial open errors vary by platform
            self.bus = None
            messagebox.showerror("MKS", f"Cannot open {self.port.get()}: {e}")

    def read_all(self):
        def job():
            for c, addr in enumerate(self.addrs):
                try:
                    cfg = self.bus.read_config(addr)
                    self.post(lambda c=c, cfg=cfg: (self._set_read(c, cfg), self.status[c].set("OK")))
                except MksError as e:
                    self.log(f"{AXES[c][0]}: {e}")
                    self.post(lambda c=c: self.status[c].set("NO REPLY"))
            self._poll()
        self.submit(job)

    def _changed(self, c):
        return [k for k, *_ in ROWS if self.cells[k, c][1].cget("style").startswith("changed")]

    def write_changed(self):
        plan = {}
        for c, (joint, model, _) in enumerate(AXES):
            keys = self._changed(c)
            if not keys:
                continue
            cmds = {cmd for k, _, cmd, _ in ROWS if k in keys}
            try:
                values = {k: to_int(self.cells[k, c][0].get()) for k, _, cmd, _ in ROWS if cmd in cmds}
            except ValueError:
                messagebox.showerror("MKS", f"{joint}: fill every field of the edited command (same [hex] code)")
                return
            for k, _, _, ch in ROWS:
                if k in values and isinstance(ch, tuple) and not ch[0] <= values[k] <= ch[1]:
                    messagebox.showerror("MKS", f"{joint} {k}={values[k]} outside {ch}")
                    return
            if values.get("ma", 0) > MAX_MA[model] or values.get("hmma", 0) > MAX_MA[model]:
                messagebox.showerror("MKS", f"{joint} ({model}) current max {MAX_MA[model]} mA")
                return
            if {"addr", "baud"} & set(keys) and not messagebox.askyesno(
                    "MKS", f"{joint}: changing address/baud. The tool loses contact if the bus does not follow. Continue?"):
                return
            plan[c] = (keys, values)
        if not plan:
            self.log("nothing changed")
            return

        def job():
            for c, (keys, values) in plan.items():
                addr = self.addrs[c]
                results = dict(self.bus.write_params(addr, values))
                for k, _, cmd, _ in ROWS:
                    if k in keys:
                        ok = results.get(cmd, False)
                        self.post(lambda k=k, c=c, ok=ok: self._paint(self.cells[k, c][1], "ok" if ok else "err"))
                        if ok:
                            self.cells[k, c][2] = values[k]
                if results.get(0x8B):
                    self.addrs[c] = values["addr"]
                self.log(f"{AXES[c][0]} wrote " + ", ".join(f"{cmd:02X}:{'ok' if ok else 'FAIL'}" for cmd, ok in results.items()))
        self.submit(job)

    def save(self):
        os.makedirs(DATA_DIR, exist_ok=True)
        path = filedialog.asksaveasfilename(initialdir=DATA_DIR, defaultextension=".json")
        if path:
            data = {AXES[c][0]: {k: self.cells[k, c][0].get() for k, *_ in ROWS} for c in range(6)}
            with open(path, "w") as f:
                json.dump(data, f, indent=1)
            self.log(f"saved {path}")

    def load(self):
        path = filedialog.askopenfilename(initialdir=DATA_DIR, filetypes=[("json", "*.json")])
        if path:
            with open(path) as f:
                data = json.load(f)
            for c, (joint, _, _) in enumerate(AXES):
                for k, text in data.get(joint, {}).items():
                    if (k, c) in self.cells and text != "":
                        self.cells[k, c][0].set(text)
            self.log(f"loaded {path} (yellow = differs from drivers; press Write changed)")

    def stop_all(self):
        if not self.bus:
            return
        while not self.jobs.empty():
            self.jobs.get_nowait()

        def run():  # own thread: must not wait behind queued jobs
            for c, addr in enumerate(self.addrs):
                try:
                    ok = self.bus.stop(addr)
                except (MksError, OSError, termios.error):
                    ok = False
                self.log(f"STOP {AXES[c][0]}: {'confirmed' if ok else 'NOT CONFIRMED'}")
        threading.Thread(target=run, daemon=True).start()

    def simple(self, c, cmd, what, ask=False):
        if ask and not messagebox.askyesno("MKS", f"{AXES[c][0]}: {what}?"):
            return
        self.submit(lambda: self.log(f"{AXES[c][0]} {what}: status {self.bus.status_cmd(self.addrs[c], cmd)}"))

    def restore(self):
        c = self.m_axis.current()
        if not self.armed.get():
            messagebox.showwarning("MKS", "Tick ARM first")
        elif messagebox.askyesno("MKS", f"{AXES[c][0]}: RESTORE FACTORY DEFAULTS?") and \
                messagebox.askyesno("MKS", "Really? Address/baud reset to defaults and the motor must be re-calibrated."):
            self.simple(c, 0x3F, "restore default")

    def motion(self, cmd, data, what, ask=True):
        c = self.m_axis.current()
        if not self.armed.get():
            messagebox.showwarning("MKS", "Tick ARM first")
            return
        if ask and not messagebox.askyesno("MKS", f"{AXES[c][0]} (addr {self.addrs[c]}): {what}?"):
            return
        self.submit(lambda: self.log(f"{AXES[c][0]} {what}: status {self.bus.status_cmd(self.addrs[c], cmd, data)}"))

    def go(self):
        c, kind = self.m_axis.current(), self.m_kind.current()
        try:
            rpm, acc, val = int(self.m_rpm.get()), int(self.m_acc.get()), float(self.m_val.get())
            mode = self.cells["mode", c][2]
            if mode is not None and mode < 3:
                raise MksError(f"{AXES[c][0]} is in {PARAMS[0][5][mode]}; serial motion needs SR_* mode")
            if kind < 2:
                counts = round(val * COUNTS_PER_REV / 360)
                data = speed_bytes(rpm, acc) + be(counts, 4, signed=True)
                self.motion(0xF4 if kind == 0 else 0xF5, data,
                            f"{'move by' if kind == 0 else 'move to'} {val}° motor ({counts} counts) at {rpm} RPM acc {acc}")
            else:
                self.motion(0xF6, speed_bytes(rpm, acc, ccw=kind == 3),
                            f"spin {'CCW' if kind == 3 else 'CW'} at {rpm} RPM until Stop")
        except (ValueError, MksError) as e:
            messagebox.showerror("MKS", str(e))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--mock", action="store_true")
    a = ap.parse_args()
    root = tk.Tk()
    App(root, a.mock)
    root.mainloop()


if __name__ == "__main__":
    main()
