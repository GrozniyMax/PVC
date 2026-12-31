#!/usr/bin/env python3
"""GUI client for SDK-1.1M laboratory work 3, variant 2 (Compass)."""

from __future__ import annotations

import argparse
import datetime as dt
import math
import queue
import sys
import threading
import tkinter as tk
from pathlib import Path
from tkinter import messagebox, ttk

import serial


BAUD_RATE = 38_400


class UartJournal:
    def __init__(self, path: Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        self._file = path.open("a", encoding="utf-8", buffering=1)
        self._lock = threading.Lock()

    def write(self, direction: str, message: str) -> None:
        timestamp = dt.datetime.now().astimezone().isoformat(timespec="milliseconds")
        with self._lock:
            self._file.write(f"{timestamp} {direction:<2} {message}\n")

    def close(self) -> None:
        with self._lock:
            self._file.close()


class SerialLink:
    def __init__(self, port: str, baud: int, journal: UartJournal) -> None:
        self.events: queue.Queue[tuple[str, object]] = queue.Queue()
        self._journal = journal
        self._serial = serial.Serial(port=port, baudrate=baud, timeout=0.2)
        self._write_lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._reader, daemon=True)

        # The assignment requires PING immediately after opening the port.
        self.send("PING")
        self._thread.start()

    def send(self, line: str) -> None:
        data = (line + "\r\n").encode("ascii")
        with self._write_lock:
            self._serial.write(data)
            self._serial.flush()
        self._journal.write("TX", line)

    def _reader(self) -> None:
        try:
            while not self._stop.is_set():
                raw = self._serial.readline()
                if not raw:
                    continue
                line = raw.decode("ascii", errors="replace").strip("\r\n")
                self._journal.write("RX", line)
                self.events.put(("line", line))
        except serial.SerialException as error:
            if not self._stop.is_set():
                self.events.put(("disconnect", str(error)))

    def close(self) -> None:
        self._stop.set()
        try:
            self._serial.cancel_read()
        except (AttributeError, serial.SerialException):
            pass
        self._thread.join(timeout=1.0)
        self._serial.close()


class CompassApplication:
    def __init__(self, root: tk.Tk, link: SerialLink, port: str,
                 log_path: Path) -> None:
        self.root = root
        self.link = link
        self.heading = 0.0
        self.values = [tk.StringVar(value="—"), tk.StringVar(value="—"),
                       tk.StringVar(value="—")]
        self.heading_text = tk.StringVar(value="—")
        self.status = tk.StringVar(value=f"Ожидание PONG от {port}…")
        self.scale_vars = [tk.StringVar(value="100") for _ in range(3)]

        root.title("SDK-1.1M — Компас")
        root.minsize(760, 500)
        root.protocol("WM_DELETE_WINDOW", self.close)

        outer = ttk.Frame(root, padding=16)
        outer.grid(sticky="nsew")
        root.rowconfigure(0, weight=1)
        root.columnconfigure(0, weight=1)
        outer.rowconfigure(1, weight=1)
        outer.columnconfigure(1, weight=1)

        status_frame = ttk.Frame(outer)
        status_frame.grid(row=0, column=0, columnspan=2, sticky="ew", pady=(0, 12))
        ttk.Label(status_frame, textvariable=self.status).pack(side="left")
        ttk.Button(status_frame, text="Пинг", command=self.ping).pack(side="right")

        values_frame = ttk.LabelFrame(outer, text="Магнитное поле", padding=14)
        values_frame.grid(row=1, column=0, sticky="nsw", padx=(0, 14))
        for row, axis in enumerate("XYZ"):
            ttk.Label(values_frame, text=f"{axis}:", font=("TkDefaultFont", 16)).grid(
                row=row, column=0, sticky="e", padx=(0, 8), pady=6)
            ttk.Label(values_frame, textvariable=self.values[row],
                      font=("TkFixedFont", 18, "bold"), width=10).grid(
                row=row, column=1, sticky="e", pady=6)
            ttk.Label(values_frame, text="мкТл").grid(row=row, column=2, sticky="w")

        ttk.Separator(values_frame).grid(row=3, column=0, columnspan=3,
                                         sticky="ew", pady=10)
        ttk.Label(values_frame, text="Азимут:").grid(row=4, column=0, sticky="e")
        ttk.Label(values_frame, textvariable=self.heading_text,
                  font=("TkFixedFont", 16, "bold")).grid(row=4, column=1, sticky="e")
        ttk.Label(values_frame, text="°").grid(row=4, column=2, sticky="w")

        scale_frame = ttk.LabelFrame(values_frame, text="Масштаб, %", padding=10)
        scale_frame.grid(row=5, column=0, columnspan=3, sticky="ew", pady=(18, 0))
        for column, axis in enumerate("XYZ"):
            ttk.Label(scale_frame, text=axis).grid(row=0, column=column, pady=(0, 4))
            ttk.Spinbox(scale_frame, from_=0, to=200, increment=1,
                        textvariable=self.scale_vars[column], width=6).grid(
                row=1, column=column, padx=4)
        ttk.Button(scale_frame, text="Отправить на стенд",
                   command=self.send_scales).grid(row=2, column=0, columnspan=3,
                                                  sticky="ew", pady=(10, 0))

        compass_frame = ttk.LabelFrame(outer, text="Направление на север", padding=8)
        compass_frame.grid(row=1, column=1, sticky="nsew")
        compass_frame.rowconfigure(0, weight=1)
        compass_frame.columnconfigure(0, weight=1)
        self.canvas = tk.Canvas(compass_frame, width=380, height=380,
                                background="#101820", highlightthickness=0)
        self.canvas.grid(sticky="nsew")
        self.canvas.bind("<Configure>", lambda _event: self.draw_compass())

        ttk.Label(outer, text=f"Журнал UART: {log_path}",
                  foreground="#666666").grid(row=2, column=0, columnspan=2,
                                               sticky="w", pady=(12, 0))

        self.root.after(50, self.process_events)
        self.root.after(2000, self.check_initial_ping)

    def ping(self) -> None:
        try:
            self.status.set("PING отправлен, ожидание ответа…")
            self.link.send("PING")
        except serial.SerialException as error:
            self.status.set(f"Ошибка UART: {error}")

    def check_initial_ping(self) -> None:
        if self.status.get().startswith("Ожидание PONG"):
            self.status.set("Стенд не ответил на PING")

    def send_scales(self) -> None:
        try:
            scales = [int(item.get()) for item in self.scale_vars]
        except ValueError:
            messagebox.showerror("Масштаб", "Введите целые значения от 0 до 200.")
            return
        if any(value < 0 or value > 200 for value in scales):
            messagebox.showerror("Масштаб", "Допустимый диапазон: от 0 до 200 %.")
            return
        try:
            self.link.send(f"SET_SCALE,{scales[0]},{scales[1]},{scales[2]}")
            self.status.set("Масштабы отправлены, ожидание подтверждения…")
        except serial.SerialException as error:
            self.status.set(f"Ошибка UART: {error}")

    def process_events(self) -> None:
        try:
            while True:
                event, payload = self.link.events.get_nowait()
                if event == "line":
                    self.handle_line(str(payload))
                elif event == "disconnect":
                    self.status.set(f"Соединение потеряно: {payload}")
        except queue.Empty:
            pass
        self.root.after(50, self.process_events)

    def handle_line(self, line: str) -> None:
        fields = line.split(",")
        try:
            if len(fields) == 6 and fields[0] == "MAG":
                x, y, z = (int(fields[index]) / 100.0 for index in range(2, 5))
                self.heading = float(fields[5]) % 360.0
                for variable, value in zip(self.values, (x, y, z)):
                    variable.set(f"{value:+8.2f}")
                self.heading_text.set(f"{self.heading:05.1f}")
                self.draw_compass()
            elif fields[0] == "PONG":
                self.status.set("Стенд подключён и отвечает")
                self.link.send("GET_SCALE")
            elif len(fields) == 4 and fields[0] == "SCALE":
                for variable, value in zip(self.scale_vars, fields[1:]):
                    variable.set(value)
                self.status.set("Получены текущие масштабные коэффициенты")
            elif (len(fields) == 5 and fields[0] == "ACK" and
                  fields[1] == "SCALE"):
                for variable, value in zip(self.scale_vars, fields[2:]):
                    variable.set(value)
                self.status.set("Масштабные коэффициенты приняты стендом")
            elif fields[0] == "ERR":
                self.status.set("Ошибка стенда: " + ", ".join(fields[1:]))
            elif fields[0] == "BOOT":
                self.status.set("Стенд перезапущен; проверка связи…")
                self.link.send("PING")
            elif fields[0] == "SENSOR":
                self.status.set(f"LSM9DS1 найден по адресу {fields[-1]}")
            elif len(fields) == 8 and fields[0] in {"ALIVE", "STATUS"}:
                age = int(fields[3])
                sensor_ok = fields[4] == "1"
                oled_ok = fields[5] == "1"
                if age == 4_294_967_295:
                    age_text = "данных ещё нет"
                else:
                    age_text = f"возраст MAG {age} мс"
                self.status.set(
                    f"Связь есть; MAG #{fields[2]}, {age_text}; "
                    f"датчик {'OK' if sensor_ok else 'ERR'}, "
                    f"OLED {'OK' if oled_ok else 'ERR'}")
        except (ValueError, IndexError):
            self.status.set(f"Некорректное сообщение: {line}")

    def draw_compass(self) -> None:
        canvas = self.canvas
        width = max(canvas.winfo_width(), 100)
        height = max(canvas.winfo_height(), 100)
        cx, cy = width / 2.0, height / 2.0
        radius = max(35.0, min(width, height) / 2.0 - 36.0)
        canvas.delete("all")
        canvas.create_oval(cx - radius, cy - radius, cx + radius, cy + radius,
                           outline="#8aa4b0", width=3)
        for angle, label in ((0, "N"), (90, "E"), (180, "S"), (270, "W")):
            radians = math.radians(angle)
            x = cx + math.sin(radians) * (radius - 17)
            y = cy - math.cos(radians) * (radius - 17)
            canvas.create_text(x, y, text=label, fill="#d7e4e8",
                               font=("TkDefaultFont", 14, "bold"))

        radians = math.radians(self.heading)
        tip_x = cx + math.sin(radians) * (radius - 38)
        tip_y = cy - math.cos(radians) * (radius - 38)
        canvas.create_line(cx, cy, tip_x, tip_y, fill="#ff5252", width=6,
                           arrow=tk.LAST, arrowshape=(18, 22, 8))
        canvas.create_oval(cx - 7, cy - 7, cx + 7, cy + 7,
                           fill="#f2f2f2", outline="")

    def close(self) -> None:
        self.link.close()
        self.root.destroy()


def parse_arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="GUI-клиент компаса SDK-1.1M (лабораторная работа 3)")
    parser.add_argument("port", help="имя COM-порта, например COM5 или /dev/cu.usbserial-…")
    parser.add_argument("--baud", type=int, default=BAUD_RATE,
                        help=f"скорость UART (по умолчанию {BAUD_RATE})")
    parser.add_argument("--log", type=Path,
                        help="файл журнала (по умолчанию создаётся в текущем каталоге)")
    return parser.parse_args()


def main() -> int:
    args = parse_arguments()
    timestamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    log_path = args.log or Path.cwd() / f"compass_uart_{timestamp}.log"
    journal = UartJournal(log_path)
    root = tk.Tk()
    try:
        link = SerialLink(args.port, args.baud, journal)
    except serial.SerialException as error:
        journal.write("ER", f"OPEN {error}")
        journal.close()
        root.withdraw()
        messagebox.showerror("UART", f"Не удалось открыть {args.port}:\n{error}")
        root.destroy()
        return 2

    app = CompassApplication(root, link, args.port, log_path.resolve())
    try:
        root.mainloop()
    finally:
        try:
            link.close()
        except serial.SerialException:
            pass
        journal.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
