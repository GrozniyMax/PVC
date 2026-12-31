#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Lab work 3, variant 2 "Compass" - client program for the SDK-1.1M stand.

Usage:
    python lab3_client.py COM3          (Windows)
    python lab3_client.py /dev/ttyUSB0  (Linux/macOS)

The COM port name is passed as the first command line argument.
Dependencies: pyserial (pip install pyserial), tkinter is a part of
the standard Python distribution.

The program:
  - opens the port at 38400 baud, sends a PING frame and waits for PONG
    to make sure the stand is connected and responding;
  - continuously receives DATA frames and shows the same information as
    the stand display: magnetic field values by the X/Y/Z axes and the
    compass arrow;
  - allows to set the scale factors (0..200 %) of all three magnetometer
    axes and send them to the stand (the stand applies them until new
    values arrive);
  - logs every frame exchanged with the stand into a time-stamped log
    file (compass_YYYYMMDD_HHMMSS.log in the current directory).

Protocol (identical to the firmware, see Lab3/Core/Inc/protocol.h):
    AA 55 LEN TYPE PAYLOAD CRC8, CRC-8 poly 0x07 init 0x00 over TYPE+PAYLOAD.
    PING 0x01 / PONG 0x02 / SCALE 0x03 / SCALE_OK 0x04 / DATA 0x05 /
    TEXT 0x06 / ERR 0x07. DATA payload: int16 X,Y,Z (mgauss), uint16
    heading (deg x 10), flags (bit0 - sensor ok).
"""

import math
import queue
import struct
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox

try:
    import serial  # pyserial
except ImportError:
    print("pyserial is not installed: run  pip install pyserial")
    sys.exit(1)

BAUDRATE = 38400

SYNC1 = 0xAA
SYNC2 = 0x55
PAYLOAD_MAX = 32

TYPE_PING = 0x01
TYPE_PONG = 0x02
TYPE_SCALE = 0x03
TYPE_SCALE_OK = 0x04
TYPE_DATA = 0x05
TYPE_TEXT = 0x06
TYPE_ERR = 0x07

TYPE_NAMES = {
    TYPE_PING: "PING",
    TYPE_PONG: "PONG",
    TYPE_SCALE: "SCALE",
    TYPE_SCALE_OK: "SCALE_OK",
    TYPE_DATA: "DATA",
    TYPE_TEXT: "TEXT",
    TYPE_ERR: "ERR",
}


def crc8(data):
    """CRC-8, poly 0x07, init 0x00 - must match the firmware exactly."""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def build_frame(frame_type, payload=b""):
    """Serializes one frame: AA 55 LEN TYPE PAYLOAD CRC8."""
    if len(payload) > PAYLOAD_MAX:
        raise ValueError("payload too long")
    body = bytes([frame_type]) + payload
    return bytes([SYNC1, SYNC2, len(payload), frame_type]) + payload + \
        bytes([crc8(body)])


class ProtocolParser:
    """Incremental frame decoder for the byte stream from the stand."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        """Feeds raw bytes, returns the list of (type, payload) frames."""
        self.buf.extend(data)
        frames = []
        while True:
            frame = self._try_parse()
            if frame is None:
                break
            frames.append(frame)
        # keep the buffer bounded if only garbage is coming
        if len(self.buf) > 4096:
            del self.buf[:len(self.buf) - 3]
        return frames

    def _try_parse(self):
        # find the sync sequence
        idx = 0
        while idx + 1 < len(self.buf):
            if self.buf[idx] == SYNC1 and self.buf[idx + 1] == SYNC2:
                break
            idx += 1
        if idx:
            del self.buf[:idx]
        if len(self.buf) < 4:
            return None
        length = self.buf[2]
        if length > PAYLOAD_MAX:
            del self.buf[0]
            return None
        total = 5 + length
        if len(self.buf) < total:
            return None
        frame_type = self.buf[3]
        payload = bytes(self.buf[4:4 + length])
        crc = self.buf[4 + length]
        del self.buf[:total]
        if crc8(bytes([frame_type]) + payload) != crc:
            return None  # damaged frame silently dropped, as on the stand
        return frame_type, payload


class Connection(threading.Thread):
    """Background thread: owns the serial port, receives frames, sends
    frames on request, reports everything to the GUI queue."""

    def __init__(self, port, log, events):
        super().__init__(daemon=True)
        self.port_name = port
        self.log = log
        self.events = events
        self.ser = None
        self.parser = ProtocolParser()
        self.tx_lock = threading.Lock()
        self.running = threading.Event()

    # -- logging ------------------------------------------------------------

    def log_line(self, direction, text, raw=b""):
        stamp = time.strftime("%Y-%m-%d %H:%M:%S") + \
            ".%03d" % (int(time.time() * 1000) % 1000)
        hexpart = " hex=" + raw.hex() if raw else ""
        self.log.write("%s %s %s%s\n" % (stamp, direction, text, hexpart))
        self.log.flush()

    # -- frames -------------------------------------------------------------

    def _emit(self, kind, **kw):
        self.events.put((kind, kw))

    def send_frame(self, frame_type, payload=b""):
        raw = build_frame(frame_type, payload)
        with self.tx_lock:
            if self.ser is None:
                return False
            try:
                self.ser.write(raw)
            except Exception as exc:
                self._emit("error", text="TX failed: %s" % exc)
                return False
        name = TYPE_NAMES.get(frame_type, "0x%02X" % frame_type)
        self.log_line("TX", name + (" " + payload.hex() if payload else ""), raw)
        return True

    def ping(self):
        return self.send_frame(TYPE_PING)

    def send_scale(self, x, y, z):
        payload = struct.pack("<HHH", x, y, z)
        return self.send_frame(TYPE_SCALE, payload)

    # -- thread body ---------------------------------------------------------

    def run(self):
        self.running.set()
        try:
            self.ser = serial.Serial(self.port_name, BAUDRATE, timeout=0.05)
        except Exception as exc:
            if "Отказано" in str(exc) or "PermissionError" in str(exc) or "(5," in str(exc):
                self._emit("port_error", text="port is held by another program - "
                           "close PuTTY/other terminals (check Task Manager for "
                           "putty.exe) and replug the stand USB")
            else:
                self._emit("port_error", text=str(exc))
            return
        self._emit("port_open")
        try:
            while self.running.is_set():
                data = self.ser.read(256)
                if data:
                    for frame_type, payload in self.parser.feed(data):
                        self.handle_frame(frame_type, payload)
        except Exception as exc:
            text = str(exc)
            if "Отказано" in text or "PermissionError" in text or "(5," in text:
                self._emit("error", text="port was taken by another program or the "
                           "stand re-enumerated - press Disconnect, make sure PuTTY "
                           "and other terminals are closed, then Connect again")
            else:
                self._emit("error", text="RX failed: %s" % exc)
        finally:
            self.ser.close()
            self.ser = None
            self._emit("port_closed")

    def handle_frame(self, frame_type, payload):
        name = TYPE_NAMES.get(frame_type, "0x%02X" % frame_type)
        raw = build_frame(frame_type, payload)
        if frame_type == TYPE_DATA:
            x, y, z, heading10, flags = struct.unpack("<hhhHB", payload)
            self.log_line("RX", "DATA x=%d y=%d z=%d h=%.1f ok=%d" %
                          (x, y, z, heading10 / 10.0, flags & 1), raw)
            self._emit("data", x=x, y=y, z=z, heading10=heading10,
                       sensor_ok=bool(flags & 1))
            return
        if frame_type == TYPE_PONG:
            text = payload.decode("ascii", "replace")
            self.log_line("RX", "PONG '%s'" % text, raw)
            self._emit("pong", text=text)
            return
        if frame_type == TYPE_SCALE_OK:
            x, y, z = struct.unpack("<HHH", payload)
            self.log_line("RX", "SCALE_OK %d/%d/%d" % (x, y, z), raw)
            self._emit("scale_ok", x=x, y=y, z=z)
            return
        if frame_type in (TYPE_TEXT, TYPE_ERR):
            text = payload.decode("ascii", "replace")
            self.log_line("RX", name + " '%s'" % text, raw)
            self._emit("text", text=text, is_error=(frame_type == TYPE_ERR))
            return
        self.log_line("RX", name + " len=%d" % len(payload), raw)

    def stop(self):
        self.running.clear()


class ClientGUI:
    """Main window: connection panel, compass picture, values, scale setup."""

    def __init__(self, root, port):
        self.root = root
        self.port_name = port
        self.conn = None
        self.events = queue.Queue()
        self.ping_deadline = None

        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.log = open("compass_%s.log" % stamp, "a", encoding="utf-8")
        self.log_line("SYS", "log started, port=%s" % port)

        root.title("SDK-1.1M Lab3 v2 Compass")
        root.minsize(760, 480)

        top = ttk.Frame(root, padding=6)
        top.pack(fill="x")
        ttk.Label(top, text="Port:").pack(side="left")
        ttk.Label(top, text=port, font=("TkDefaultFont", 10, "bold")).pack(
            side="left", padx=(4, 12))
        self.btn_connect = ttk.Button(top, text="Connect", command=self.connect)
        self.btn_connect.pack(side="left")
        self.btn_disconnect = ttk.Button(top, text="Disconnect",
                                         command=self.disconnect,
                                         state="disabled")
        self.btn_disconnect.pack(side="left", padx=(6, 12))
        self.status = ttk.Label(top, text="disconnected")
        self.status.pack(side="left")

        body = ttk.Frame(root, padding=6)
        body.pack(fill="both", expand=True)

        # --- compass canvas -------------------------------------------------
        left = ttk.LabelFrame(body, text="Magnetic field vector",
                              padding=6)
        left.pack(side="left", fill="both", expand=True)
        self.canvas = tk.Canvas(left, width=340, height=340, bg="white",
                                highlightthickness=0)
        self.canvas.pack()
        self.dial_center = (170, 170)
        self.dial_radius = 140
        self.draw_dial()

        # --- right panel ------------------------------------------------------
        right = ttk.Frame(body, padding=(10, 0))
        right.pack(side="left", fill="y")

        vals = ttk.LabelFrame(right, text="Stand display data", padding=6)
        vals.pack(fill="x")
        self.lbl_x = self._value_row(vals, "X, mgauss:", 0)
        self.lbl_y = self._value_row(vals, "Y, mgauss:", 1)
        self.lbl_z = self._value_row(vals, "Z, mgauss:", 2)
        self.lbl_h = self._value_row(vals, "Heading:", 3)
        self.lbl_sensor = ttk.Label(vals, text="sensor: -")
        self.lbl_sensor.grid(row=4, column=0, columnspan=2, sticky="w", pady=2)

        scale = ttk.LabelFrame(right, text="Scale factors, % (0..200)",
                               padding=6)
        scale.pack(fill="x", pady=(10, 0))
        self.spins = []
        for i, axis in enumerate(("X", "Y", "Z")):
            ttk.Label(scale, text=axis + ":").grid(row=i, column=0, sticky="w")
            spin = tk.Spinbox(scale, from_=0, to=200, width=6,
                              validate="key",
                              vcmd=(self.root.register(self._validate_pct),
                                    "%P"))
            spin.grid(row=i, column=1, sticky="w", pady=2, padx=(6, 0))
            spin.insert(0, "100")
            self.spins.append(spin)
        ttk.Button(scale, text="Send to stand",
                   command=self.send_scale).grid(row=3, column=0,
                                                 columnspan=2, pady=(8, 0))
        self.lbl_scale_ack = ttk.Label(scale, text="applied: -")
        self.lbl_scale_ack.grid(row=4, column=0, columnspan=2, sticky="w")

        msgs = ttk.LabelFrame(right, text="Messages", padding=6)
        msgs.pack(fill="both", expand=True, pady=(10, 0))
        self.msg_list = tk.Listbox(msgs, height=10, width=40)
        self.msg_list.pack(fill="both", expand=True)

        self.root.after(50, self.poll_events)
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

    # --- helpers -------------------------------------------------------------

    def _value_row(self, parent, caption, row):
        ttk.Label(parent, text=caption).grid(row=row, column=0, sticky="w")
        lbl = ttk.Label(parent, text="-", width=14,
                        font=("TkDefaultFont", 10, "bold"))
        lbl.grid(row=row, column=1, sticky="w", padx=(10, 0))
        return lbl

    def _validate_pct(self, newval):
        if newval == "":
            return True
        try:
            return 0 <= int(newval) <= 200
        except ValueError:
            return False

    def log_line(self, direction, text):
        stamp = time.strftime("%Y-%m-%d %H:%M:%S") + \
            ".%03d" % (int(time.time() * 1000) % 1000)
        self.log.write("%s %s %s\n" % (stamp, direction, text))
        self.log.flush()

    # --- connection -----------------------------------------------------------

    def connect(self):
        if self.conn is not None:
            return
        self.conn = Connection(self.port_name, self.log, self.events)
        self.conn.start()
        self.btn_connect.config(state="disabled")
        self.btn_disconnect.config(state="normal")

    def disconnect(self):
        if self.conn is not None:
            self.conn.stop()
            self.conn = None
        self.btn_connect.config(state="normal")
        self.btn_disconnect.config(state="disabled")
        self.status.config(text="disconnected")

    # --- scale ------------------------------------------------------------------

    def send_scale(self):
        if self.conn is None:
            messagebox.showinfo("Not connected",
                                "Connect to the stand first.")
            return
        try:
            values = []
            for spin in self.spins:
                v = int(spin.get())
                if not 0 <= v <= 200:
                    raise ValueError
                values.append(v)
        except ValueError:
            messagebox.showerror("Bad value",
                                 "Scale factors must be integers 0..200.")
            return
        if self.conn.send_scale(*values):
            self.log_line("SYS", "SCALE request %d/%d/%d sent" % tuple(values))

    # --- dial drawing ---------------------------------------------------------

    def draw_dial(self):
        cx, cy = self.dial_center
        r = self.dial_radius
        c = self.canvas
        c.delete("dial")
        c.create_oval(cx - r, cy - r, cx + r, cy + r, outline="black",
                      width=2, tags="dial")
        for i in range(12):  # tick marks every 30 degrees
            ang = i * 30 * math.pi / 180
            x1 = cx + (r - 10) * math.sin(ang)
            y1 = cy - (r - 10) * math.cos(ang)
            x2 = cx + r * math.sin(ang)
            y2 = cy - r * math.cos(ang)
            c.create_line(x1, y1, x2, y2, fill="black", tags="dial")
        c.create_text(cx, cy - r - 12, text="N", tags="dial")
        c.create_text(cx + r + 12, cy, text="E", tags="dial")
        c.create_text(cx, cy + r + 12, text="S", tags="dial")
        c.create_text(cx - r - 12, cy, text="W", tags="dial")

    def draw_arrow(self, heading10, length=None):
        """Arrow identical to the stand display: 0 deg = up, clockwise."""
        cx, cy = self.dial_center
        r = self.dial_radius if length is None else length
        self.canvas.delete("arrow")
        ang = heading10 / 10.0 * math.pi / 180
        tip_x = cx + r * math.sin(ang)
        tip_y = cy - r * math.cos(ang)
        self.canvas.create_line(cx, cy, tip_x, tip_y, fill="red", width=3,
                                tags="arrow")
        # arrow head
        for da in (2.62, -2.62):  # +-150 degrees
            hx = tip_x + 14 * math.sin(ang + da)
            hy = tip_y - 14 * math.cos(ang + da)
            self.canvas.create_line(tip_x, tip_y, hx, hy, fill="red",
                                    width=3, tags="arrow")
        self.canvas.create_oval(cx - 4, cy - 4, cx + 4, cy + 4, fill="black",
                                tags="arrow")

    # --- event loop -------------------------------------------------------------

    def poll_events(self):
        try:
            while True:
                kind, kw = self.events.get_nowait()
                self.handle_event(kind, **kw)
        except queue.Empty:
            pass
        # PING answer timeout
        if self.ping_deadline is not None and time.time() > self.ping_deadline:
            self.ping_deadline = None
            self.status.config(
                text="port open, but no PONG - is the stand program running?")
        self.root.after(50, self.poll_events)

    def handle_event(self, kind, **kw):
        if kind == "data":
            self.lbl_x.config(text=str(kw["x"]))
            self.lbl_y.config(text=str(kw["y"]))
            self.lbl_z.config(text=str(kw["z"]))
            self.lbl_h.config(text="%.1f deg" % (kw["heading10"] / 10.0))
            self.lbl_sensor.config(
                text="sensor: OK" if kw["sensor_ok"] else "sensor: NO DATA")
            if kw["sensor_ok"]:
                self.draw_arrow(kw["heading10"])
        elif kind == "pong":
            self.ping_deadline = None
            self.status.config(text="connected: " + kw["text"])
            self.msg_list.insert("end", "PONG: " + kw["text"])
        elif kind == "scale_ok":
            text = "applied: %d/%d/%d" % (kw["x"], kw["y"], kw["z"])
            self.lbl_scale_ack.config(text=text)
            self.msg_list.insert("end", "SCALE_OK: " + text)
        elif kind == "text":
            self.msg_list.insert("end", kw["text"])
        elif kind == "error":
            self.msg_list.insert("end", "ERROR: " + kw["text"])
            self.log_line("ERR", kw["text"])
        elif kind == "port_open":
            self.status.config(text="port opened, pinging...")
            if self.conn is not None:
                self.conn.ping()
                self.ping_deadline = time.time() + 2.0
        elif kind == "port_error":
            self.status.config(text="cannot open port")
            self.msg_list.insert("end", "Cannot open port: " + kw["text"])
            self.disconnect()
        elif kind == "port_closed":
            self.status.config(text="disconnected")

    def on_close(self):
        self.disconnect()
        self.log_line("SYS", "log finished")
        self.log.close()
        self.root.destroy()


def main():
    if len(sys.argv) < 2:
        print("Usage: python lab3_client.py <COM-port>")
        print("Examples: lab3_client.py COM3  |  lab3_client.py /dev/ttyUSB0")
        sys.exit(1)
    port = sys.argv[1]
    root = tk.Tk()
    ClientGUI(root, port)
    root.mainloop()


if __name__ == "__main__":
    main()
