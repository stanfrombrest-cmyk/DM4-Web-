#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
 MODBUS RTU SNIFFER + ПРОТОКОЛ XYE - пассивный прослушиватель шины RS-485
================================================================================

Назначение:
    Открывает последовательный порт (USB/COM адаптер RS-485) и:
    * Modbus RTU: пассивно прослушивает шину (границы кадров - по тишине
      3,5 символа), проверяет CRC16 и расшифровывает запросы/ответы.
    * XYE (Midea, 4800 8N1 - кондиционеры/VRF): пассивный приём кадров
      16/32 байта с CRC=255-сумма, разбор статусов устройств;
      активный режим (эмуляция мастера CCM: опрос/запись/блокировка)
      и ЭМУЛЯТОР устройства (адаптация Erlang-эмулятора vl4d/xye).
    Переключение протоколов - выпадающим списком в панели "Порт" (GUI)
    или ключом --proto (консоль). Ничего не передаёт в шину без явного
    включения активного режима.

Подключение:
    * Адаптер RS-485 подключается к шине линиями A и B (для XYE: X=A, Y=B,
      E=GND).
    * Снифер НЕ передаёт данные, поэтому конфликтов на шине не будет,
      ЕСЛИ у адаптера передатчик по умолчанию отключён (авт. направление).
      Дешёвые адаптеры с постоянно включённым передатчиком могут "глушить"
      шину - в этом случае подключайте только приёмные линии.
    * Общая земля (GND) желательна.

Примеры запуска:
    python modbus_sniffer.py --gui        # графический интерфейс (PySide6)
    python modbus_sniffer.py --list
    python modbus_sniffer.py -p COM3
    python modbus_sniffer.py -p /dev/ttyUSB0 -b 115200 --parity E
    python modbus_sniffer.py -p COM3 --log bus.log --csv bus.csv
    python modbus_sniffer.py -p /dev/ttyUSB0 -b 9600 --gap 10 --raw

Протокол XYE (Midea):
    python modbus_sniffer.py --proto xye -p COM3            # пассивный приём
    python modbus_sniffer.py --proto xye -p COM3 --poll 2   # активный опрос id 2
    python modbus_sniffer.py --proto xye -p COM3 --scan     # скан id 0..0x3F
    python modbus_sniffer.py --proto xye -p COM3 --xye-emu  # эмулятор устройства
    python modbus_sniffer.py --proto xye -p COM3 --xye-emu --unit-id 2,5

Активный режим (программа сама передаёт запросы - эмуляция мастера):
    python modbus_sniffer.py -p COM3 --poll 2             # опрос slave 2 (FC03)
    python modbus_sniffer.py -p COM3 --scan               # скан адресов 1..247
    python modbus_sniffer.py -p COM3 --poll 2 --fc 3 --qty 5   # 5 рег. с 0

Вкладка "Регистры" (в GUI):
    значения регистров и катушек, накопленные из наблюдаемого обмена,
    выводятся списком как в Modbus Poll: адрес (протокол / PLC-стиль 40001 /
    hex), значение (dec), hex, двоичное, время и счётчик обновлений,
    источник (какая функция обновила). Адрес берётся из запроса мастера
    (или из команды записи), значения - из ответа ведомого либо
    подтверждения записи. Ответы без пары не заносятся: неизвестен адрес.
    Экспорт списка в CSV. Строку можно заморозить кнопкой "||" справа
    (пауза обновления) - повторное нажатие ("▶") возобновляет обновление.

Список заданий опроса (в GUI):
    из формы активного опроса добавляются задания (slave, FC, диапазон,
    интервал) - все они опрашиваются по кругу одновременно. Добавлять,
    удалять и ставить на паузу (кнопки "||"/"▶" справа) можно на ходу,
    без остановки опроса. Кол-во > 1 читает диапазон регистров сразу -
    все регистры ответа попадают в список значений.

Зависимости:
    pip install pyserial
    pip install PySide6          # только для режима GUI (--gui)

Примечания:
    * Параметры линии по умолчанию 8N1. Спецификация Modbus рекомендует
      8E1 - задайте --parity E, если устройства настроены на чётность.
    * Граница кадра определяется по тишине на линии. По умолчанию порог
      тишины рассчитывается из скорости (правило 3,5 символа, минимум 4 мс).
      Если кадры "дробятся" (ошибки CRC на кусках) - увеличьте порог: --gap 10.
      Если запрос склеивается с ответом - уменьшите: --gap 3.
    * Направление (запрос/ответ) определяется автоматически: первый кадр
      обмена считается запросом мастера, парный ему - ответом ведомого.
      Кадры без пары помечаются знаком "?".
    * Активный режим (--poll/--scan или галочка "Активный опрос" в GUI):
      программа сама передаёт запросы в шину. Используйте на стенде или
      когда мастер молчит; на живой шине с реальным мастером возможны
      конфликты передачи. Кадры помечаются достоверно: ЗАПРОС - то, что
      мы передали, ОТВЕТ - то, что пришло в ответ.
================================================================================
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import os
import queue
import struct
import sys
import threading
import time
import traceback
from collections import Counter, deque

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.stderr.write("Не найден модуль pyserial.\nУстановите его командой:  pip install pyserial\n")
    sys.exit(1)

VERSION = "1.5"

PAIR_TIMEOUT = 2.0     # сек - сколько ждём ответ после запроса
MAX_BUF = 300          # байт - аварийный предел буфера кадра
MAX_BITS_SHOW = 120    # бит - максимум бит в строке вывода
MAX_VALS_SHOW = 30     # значений - максимум регистров в строке вывода


# ------------------------------------------------------------------------------
# CRC-16 Modbus
# ------------------------------------------------------------------------------

def crc16(data: bytes) -> int:
    """CRC-16/MODBUS: полином 0xA001, начальное значение 0xFFFF."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def crc_frame_ok(frame: bytes) -> bool:
    """Проверка CRC кадра (CRC передаётся младшим байтом вперёд)."""
    if len(frame) < 4:
        return False
    calc = crc16(frame[:-2])
    return frame[-2] == (calc & 0xFF) and frame[-1] == (calc >> 8)


# ------------------------------------------------------------------------------
# Справочники
# ------------------------------------------------------------------------------

FC_NAMES = {
    0x01: "Чтение катушек (Read Coils)",
    0x02: "Чтение дискретных входов (Read Discrete Inputs)",
    0x03: "Чтение регистров хранения (Read Holding Registers)",
    0x04: "Чтение регистров ввода (Read Input Registers)",
    0x05: "Запись одной катушки (Write Single Coil)",
    0x06: "Запись одного регистра (Write Single Register)",
    0x07: "Чтение статуса (Read Exception Status)",
    0x08: "Диагностика (Diagnostics)",
    0x0B: "Отчёт о состоянии (Report Slave ID)",
    0x0F: "Запись нескольких катушек (Write Multiple Coils)",
    0x10: "Запись нескольких регистров (Write Multiple Registers)",
    0x11: "Отчёт об идентификации (Report Slave ID)",
    0x16: "Маскирующая запись регистра (Mask Write Register)",
    0x17: "Чтение/запись регистров (Read/Write Multiple Registers)",
    0x18: "Чтение FIFO (Read FIFO Queue)",
    0x2B: "Инкапсулированный интерфейс (MEI / Device ID)",
}

EXCEPTIONS = {
    0x01: "ILLEGAL FUNCTION (недопустимая функция)",
    0x02: "ILLEGAL DATA ADDRESS (недопустимый адрес данных)",
    0x03: "ILLEGAL DATA VALUE (недопустимое значение данных)",
    0x04: "SERVER DEVICE FAILURE (сбой ведомого устройства)",
    0x05: "ACKNOWLEDGE (принято, обработка продолжается)",
    0x06: "SERVER DEVICE BUSY (устройство занято)",
    0x08: "MEMORY PARITY ERROR (ошибка чётности памяти)",
    0x0A: "GATEWAY PATH UNAVAILABLE (шлюз недоступен)",
    0x0B: "GATEWAY TARGET FAILED TO RESPOND (цель шлюза не отвечает)",
}

# Полная длина кадра-запроса для функций с фиксированной структурой
REQ_LEN = {
    0x01: 8, 0x02: 8, 0x03: 8, 0x04: 8,   # чтения: адрес+функция+старт(2)+кол-во(2)+CRC
    0x05: 8, 0x06: 8,                      # одиночные записи
    0x08: 8,                               # диагностика (базовая)
    0x07: 4, 0x0B: 4, 0x11: 4, 0x18: 4,   # запросы без параметров
    0x16: 8,                               # маскирующая запись
    0x2B: 7,                               # MEI 14 (Device ID)
}

# Минимальная длина кадра-запроса для функций с переменной длиной
REQ_MIN_LEN = {
    0x0F: 10,   # запись N катушек: 7 фикс. + байты данных + CRC
    0x10: 11,   # запись N регистров: 7 фикс. + >=2 байт + CRC
    0x17: 15,   # чтение/запись: 11 фикс. + >=2 байт + CRC
}

# Функции, ответ которых повторяет запрос байт в байт
ECHO_FCS = {0x05, 0x06, 0x08, 0x16}

DIR_TAG = {
    "ЗАПРОС":       "ЗАПРОС →",
    "ЗАПРОС (ШИР)": "ШИРОКОВЕЩ.→",
    "ОТВЕТ":        "ОТВЕТ  ←",
    "ОТВЕТ?":       "ОТВЕТ? ←",
    "КАДР ?":       "КАДР ? ",
}

DIR_COLOR = {
    "ЗАПРОС":       "\033[1;96m",   # ярко-голубой
    "ЗАПРОС (ШИР)": "\033[1;96m",
    "ОТВЕТ":        "\033[1;92m",   # ярко-зелёный
    "ОТВЕТ?":       "\033[1;93m",   # жёлтый
    "КАДР ?":       "\033[1;93m",
}


# ------------------------------------------------------------------------------
# Помощники разбора
# ------------------------------------------------------------------------------

def u16(b: bytes, o: int) -> int:
    """Big-endian 16-бит слово из байтового буфера."""
    return (b[o] << 8) | b[o + 1]


def s16(v: int) -> int:
    """Трактовка беззнакового 16-бит слова как int16."""
    return v - 0x10000 if v & 0x8000 else v


def hexs(b: bytes) -> str:
    return " ".join(f"{x:02X}" for x in b)


def bits_list(data: bytes, limit: int | None = None) -> list[int]:
    """Список битов из упакованных байтов, младший бит первым (как в Modbus)."""
    bits = [(byte >> i) & 1 for byte in data for i in range(8)]
    if limit is not None:
        bits = bits[:limit]
    return bits


def bits_str(data: bytes, limit: int | None = None) -> str:
    """Биты из упакованных байтов строкой ("1011...")."""
    s = "".join("1" if b else "0" for b in bits_list(data, limit))
    if len(s) > MAX_BITS_SHOW:
        s = s[:MAX_BITS_SHOW] + "…"
    return s


def vals_str(vals: list[int], signed: bool) -> str:
    """Строка списка регистров с ограничением длины вывода."""
    f = s16 if signed else (lambda v: v)
    shown = [str(f(v)) for v in vals[:MAX_VALS_SHOW]]
    s = "[" + ", ".join(shown) + "]"
    if len(vals) > MAX_VALS_SHOW:
        s = s[:-1] + f", … всего {len(vals)}]"
    return s


def request_ctx(fcp: int, d: bytes) -> dict:
    """Извлечение контекста запроса (адреса и количества) для расшифровки ответа."""
    try:
        if fcp in (0x01, 0x02, 0x03, 0x04, 0x0F, 0x10, 0x17):
            return {"start": u16(d, 0), "qty": u16(d, 2)}
        if fcp in (0x05, 0x06):
            return {"start": u16(d, 0), "qty": 1}
    except IndexError:
        pass
    return {}


# ------------------------------------------------------------------------------
# Декодеры содержимого (d = байты между полем функции и CRC)
# ------------------------------------------------------------------------------

def decode_request(fcp: int, d: bytes) -> str:
    try:
        if fcp in (0x01, 0x02, 0x03, 0x04):
            return f"старт={u16(d, 0)}  кол-во={u16(d, 2)}"
        if fcp == 0x05:
            v = u16(d, 2)
            state = "ВКЛ" if v == 0xFF00 else ("ВЫКЛ" if v == 0x0000 else f"0x{v:04X}!")
            return f"катушка {u16(d, 0)} = {state}"
        if fcp == 0x06:
            v = u16(d, 2)
            return f"регистр {u16(d, 0)} = {v} (0x{v:04X}; int16={s16(v)})"
        if fcp in (0x07, 0x0B, 0x11):
            return ""
        if fcp == 0x08:
            return f"подфункция={u16(d, 0)}  данные={hexs(d[2:4])}"
        if fcp == 0x0F:
            start, qty, bc = u16(d, 0), u16(d, 2), d[4]
            return f"старт={start}  кол-во={qty}  биты={bits_str(d[5:5 + bc], qty)}"
        if fcp == 0x10:
            start, qty, bc = u16(d, 0), u16(d, 2), d[4]
            vals = [u16(d, 5 + 2 * i) for i in range(min(qty, bc // 2))]
            return f"старт={start}  кол-во={qty}  значения={vals_str(vals, False)}"
        if fcp == 0x16:
            return f"регистр={u16(d, 0)}  ИЛИ=0x{u16(d, 2):04X}  И=0x{u16(d, 4):04X}"
        if fcp == 0x17:
            return (f"чтение: старт={u16(d, 0)} кол-во={u16(d, 2)}; "
                    f"запись: старт={u16(d, 4)} кол-во={u16(d, 6)}")
        if fcp == 0x18:
            return f"FIFO-указатель={u16(d, 0)}"
        if fcp == 0x2B:
            if d and d[0] == 0x0E and len(d) >= 3:
                return f"MEI тип=14  код={d[1]}  объект={d[2]}"
            return f"MEI тип={d[0] if d else '?'}"
    except IndexError:
        return "структура нестандартная"
    return ""


def decode_response(fcp: int, d: bytes, ctx: dict | None, signed: bool) -> str:
    ctx = ctx or {}
    try:
        if fcp in (0x01, 0x02):
            bc = d[0]
            qty = ctx.get("qty", bc * 8)
            return f"биты[{qty}]={bits_str(d[1:1 + bc], qty)}"
        if fcp in (0x03, 0x04, 0x17):
            bc = d[0]
            vals = [u16(d, 1 + 2 * i) for i in range(bc // 2)]
            start = ctx.get("start")
            pre = f"рег.{start}..{start + len(vals) - 1}: " if start is not None else "значения: "
            return pre + vals_str(vals, signed)
        if fcp in (0x05, 0x06):
            return decode_request(fcp, d) + "  (подтверждение)"
        if fcp == 0x07:
            return f"статус=0x{d[0]:02X}"
        if fcp == 0x08:
            return f"подфункция={u16(d, 0)}  данные={hexs(d[2:])}"
        if fcp == 0x0B:
            return "данные: " + hexs(d[1:1 + d[0]])
        if fcp in (0x0F, 0x10):
            return f"старт={u16(d, 0)}  кол-во={u16(d, 2)}  (подтверждение)"
        if fcp == 0x11:
            payload = d[1:1 + d[0]]
            ascii_part = "".join(chr(b) if 32 <= b < 127 else "." for b in payload)
            return f"данные: {hexs(payload)}  ASCII: \"{ascii_part}\""
        if fcp == 0x16:
            return decode_request(fcp, d) + "  (подтверждение)"
        if fcp == 0x18:
            cnt = u16(d, 1)
            if len(d) >= 3 + 2 * cnt:
                vals = [u16(d, 3 + 2 * i) for i in range(cnt)]
                return f"FIFO кол-во={cnt}  значения={vals_str(vals, signed)}"
            return f"FIFO кол-во={cnt}"
        if fcp == 0x2B:
            if len(d) >= 6 and d[0] == 0x0E:
                n, i, objs = d[5], 6, []
                for _ in range(n):
                    oid, olen = d[i], d[i + 1]
                    objs.append((oid, d[i + 2:i + 2 + olen].decode("ascii", "replace")))
                    i += 2 + olen
                return "Device ID: " + "; ".join(f"[{oid}]={val!r}" for oid, val in objs)
            return "данные: " + hexs(d)
    except IndexError:
        return "структура нестандартная"
    return ""


# ------------------------------------------------------------------------------
# Порог тишины между кадрами
# ------------------------------------------------------------------------------

def default_gap(baud: int) -> float:
    """Пауза-разделитель кадров в секундах (правило 3,5 символа, минимум 4 мс)."""
    t = 0.00175 if baud > 19200 else 3.5 * 11.0 / baud
    return max(t, 0.004)


# ------------------------------------------------------------------------------
# Накопитель значений регистров (вкладка "Регистры" в GUI, вид как в Modbus Poll)
# ------------------------------------------------------------------------------

AREA_NAME = {"hr": "4x удержание", "ir": "3x ввод",
             "coil": "0x катушки", "di": "1x дискрет."}
AREA_ORDER = {"hr": 0, "ir": 1, "coil": 2, "di": 3}
PLC_BASE = {"hr": 40001, "ir": 30001, "coil": 1, "di": 10001}
REG_FRESH_SEC = 1.5          # сек - подсветка свежеобновлённых строк


class RegisterStore:
    """Значения регистров и катушек, накопленные из обмена на шине.

    Адрес регистра берётся из запроса мастера (или из самой команды
    записи), значения - из ответа ведомого либо из подтверждения записи.
    Ответы без пары (ОТВЕТ?) пропускаются: начальный адрес неизвестен.
    """

    def __init__(self):
        self.cells = {}        # (slave, area, addr) -> {value, ts, count, src, updated}
        self._last_read = {}   # (slave, fcp) -> (start, qty) последнего запроса чтения
        self.version = 0       # счётчик изменений - сигнал перерисовки для GUI

    def reset(self):
        self.cells.clear()
        self._last_read.clear()
        self.version += 1

    # ---------- внутреннее ----------

    def _put(self, slave, area, addr, value, src):
        key = (slave, area, addr)
        cell = self.cells.get(key)
        if cell is None:
            cell = {"value": value, "ts": "", "count": 0, "src": src, "updated": 0.0}
            self.cells[key] = cell
        cell["value"] = value
        cell["count"] += 1
        cell["src"] = src
        cell["updated"] = time.monotonic()
        cell["ts"] = dt.datetime.now().strftime("%H:%M:%S")
        self.version += 1

    # ---------- приём кадров ----------

    def feed(self, frame: bytes, dirn: str, ctx: dict | None = None,
             crc_ok: bool = True):
        """Обновить накопитель одним кадром (вызывается для каждого кадра)."""
        if not crc_ok or len(frame) < 4 or dirn in ("КАДР ?", "ОТВЕТ?"):
            return
        slave, fc = frame[0], frame[1]
        if fc & 0x80:
            return                       # ответ-исключение: значений нет
        fcp = fc & 0x7F
        d = frame[2:-2]
        try:
            if dirn.startswith("ЗАПРОС"):
                self._from_request(slave, fcp, d)
            elif dirn.startswith("ОТВЕТ"):
                self._from_response(slave, fcp, d)
        except (IndexError, ValueError):
            pass                         # нештатная структура - просто пропускаем

    def _from_request(self, slave, fcp, d):
        if fcp in (0x01, 0x02, 0x03, 0x04, 0x17):
            self._last_read[(slave, fcp)] = (u16(d, 0), u16(d, 2))
        elif fcp == 0x05:
            self._put(slave, "coil", u16(d, 0), 1 if u16(d, 2) else 0, "FC05")
        elif fcp == 0x06:
            self._put(slave, "hr", u16(d, 0), u16(d, 2), "FC06")
        elif fcp == 0x0F:
            start, qty, bc = u16(d, 0), u16(d, 2), d[4]
            for k, v in enumerate(bits_list(d[5:5 + bc], qty)):
                self._put(slave, "coil", start + k, v, "FC0F")
        elif fcp == 0x10:
            start, qty, bc = u16(d, 0), u16(d, 2), d[4]
            for k in range(min(qty, bc // 2)):
                self._put(slave, "hr", start + k, u16(d, 5 + 2 * k), "FC10")

    def _from_response(self, slave, fcp, d):
        if fcp in (0x01, 0x02, 0x03, 0x04, 0x17):
            prev = self._last_read.get((slave, fcp))
            if prev is None:
                return                   # запрос не видели - адрес неизвестен
            start, qty = prev
            bc = d[0]
            if fcp in (0x01, 0x02):
                area = "coil" if fcp == 0x01 else "di"
                for k, v in enumerate(bits_list(d[1:1 + bc], qty)):
                    self._put(slave, area, start + k, v, f"FC{fcp:02X}")
            else:
                area = "ir" if fcp == 0x04 else "hr"
                for k in range(bc // 2):
                    self._put(slave, area, start + k, u16(d, 1 + 2 * k),
                              "FC17" if fcp == 0x17 else f"FC{fcp:02X}")

    # ---------- выдача ----------

    def snapshot(self) -> list[dict]:
        """Список ячеек, отсортированный по slave/области/адресу."""
        rows = []
        for (slave, area, addr), cell in self.cells.items():
            row = {"slave": slave, "area": area, "addr": addr}
            row.update(cell)
            rows.append(row)
        rows.sort(key=lambda r: (r["slave"], AREA_ORDER[r["area"]], r["addr"]))
        return rows


# ------------------------------------------------------------------------------
# Снифер
# ------------------------------------------------------------------------------

class ModbusSniffer:
    def __init__(self, args):
        self.args = args
        self.use_colors = (not args.no_colors) and sys.stdout.isatty()
        self.gap = (args.gap / 1000.0) if args.gap else default_gap(args.baud)
        self.pending = {}      # (addr, fc) -> (monotonic, frame, ctx)
        self.stats = Counter()
        self.slaves = Counter()
        self.funcs = Counter()
        self.crc_errors = 0
        self.running = False
        self.ser = None
        self._log = None
        self._csv = None
        self.silent = False        # True - не печатать в консоль (режим GUI)
        self.on_event = None       # колбэк GUI: on_event(rec_dict)
        self._buf = bytearray()    # накопитель неполного кадра

    # ---------- цвет ----------

    def _c(self, s: str, *codes: str) -> str:
        if not self.use_colors:
            return s
        return "".join(codes) + s + "\033[0m"

    # ---------- журналы ----------

    def open_logs(self):
        if self.args.log:
            self._log = open(self.args.log, "a", encoding="utf-8", buffering=1)
        if self.args.csv:
            new = (not os.path.exists(self.args.csv)) or os.path.getsize(self.args.csv) == 0
            f = open(self.args.csv, "a", encoding="utf-8", newline="")
            self._csv = csv.writer(f, delimiter=";")
            if new:
                self._csv.writerow(["время", "направление", "slave", "функция",
                                    "имя", "детали", "байт", "crc_ok", "hex"])

    def close_logs(self):
        for f in (self._log, getattr(self._csv, "file", None)):
            if f:
                try:
                    f.close()
                except Exception:
                    pass
        self._log, self._csv = None, None

    def _to_logs(self, line1: str, line2: str, rec: dict):
        if self._log:
            self._log.write(line1 + "\n" + line2 + "\n")
        if self._csv:
            self._csv.writerow([rec["ts"], rec["dir"], rec["addr"], f"0x{rec['fc']:02X}",
                                rec["name"], rec["detail"], rec["n"], rec["crc_ok"], rec["hex"]])

    # ---------- классификация направления ----------

    def classify(self, frame: bytes, crc_ok: bool):
        """Возвращает (направление, контекст запроса). Обновляет таблицу пар."""
        addr, fc = frame[0], frame[1]
        fcp = fc & 0x7F
        now = time.monotonic()
        pend = self.pending.get((addr, fcp))
        fresh = bool(pend and (now - pend[0]) <= PAIR_TIMEOUT)
        ctx = pend[2] if pend else None

        if not crc_ok:
            return "КАДР ?", None           # битый кадр в пары не записываем
        if fc & 0x80:
            self.pending.pop((addr, fcp), None)
            return "ОТВЕТ", ctx             # ответ-исключение закрывает запрос
        if addr == 0:
            return "ЗАПРОС (ШИР)", None     # широковещательный запрос, ответа не будет
        d = frame[2:-2]
        rl = REQ_LEN.get(fcp)
        mrl = REQ_MIN_LEN.get(fcp)

        if fresh:
            # ответ повторяет запрос байт в байт (FC 05/06/08/16)
            if fcp in ECHO_FCS and frame == pend[1]:
                self.pending.pop((addr, fcp), None)
                return "ОТВЕТ", ctx
            # у чтений (01-04) запрос всегда 8 байт, ответ - другой длины
            if fcp in (0x01, 0x02, 0x03, 0x04) and len(frame) != 8:
                self.pending.pop((addr, fcp), None)
                return "ОТВЕТ", ctx
            # подтверждения записи N объектов всегда 8 байт
            if fcp in (0x0F, 0x10) and len(frame) == 8:
                self.pending.pop((addr, fcp), None)
                return "ОТВЕТ", ctx
            # ответ FC23: 5 + 2 * (число читаемых регистров из запроса)
            if fcp == 0x17 and ctx and len(frame) == 5 + 2 * ctx.get("qty", -1):
                self.pending.pop((addr, fcp), None)
                return "ОТВЕТ", ctx
            # функции с фиксированным запросом: другая длина = ответ
            if fcp in (0x07, 0x0B, 0x11, 0x18, 0x2B) and rl and len(frame) != rl:
                self.pending.pop((addr, fcp), None)
                return "ОТВЕТ", ctx
            # иначе это новый (или повторный) запрос
            nctx = request_ctx(fcp, d)
            self.pending[(addr, fcp)] = (now, frame, nctx)
            return "ЗАПРОС", nctx

        # свежего запроса нет - судим по длине
        if rl is not None:
            if len(frame) == rl:
                nctx = request_ctx(fcp, d)
                self.pending[(addr, fcp)] = (now, frame, nctx)
                return "ЗАПРОС", nctx
            return "ОТВЕТ?", None
        if mrl is not None:
            if len(frame) >= mrl:
                nctx = request_ctx(fcp, d)
                self.pending[(addr, fcp)] = (now, frame, nctx)
                return "ЗАПРОС", nctx
            return "ОТВЕТ?", None
        nctx = request_ctx(fcp, d)
        self.pending[(addr, fcp)] = (now, frame, nctx)
        return "ЗАПРОС", nctx

    # ---------- обработка одного кадра ----------

    def handle_frame(self, frame: bytes, force_dir: str | None = None):
        self.stats["frames"] += 1
        ts = dt.datetime.now().strftime("%H:%M:%S.%f")[:-3]
        crc_ok = crc_frame_ok(frame)
        overflow = len(frame) > MAX_BUF

        if len(frame) < 4:
            dirn, ctx = "КАДР ?", None
        elif force_dir:
            # активный режим: направление известно достоверно - кадр передан
            # или принят самой программой в ответ на её запрос
            a_, f_ = frame[0], frame[1] & 0x7F
            dirn, ctx = force_dir, None
            if crc_ok and not (frame[1] & 0x80):
                if force_dir == "ЗАПРОС":
                    if a_ == 0:
                        dirn = "ЗАПРОС (ШИР)"
                    else:
                        ctx = request_ctx(f_, frame[2:-2])
                        self.pending[(a_, f_)] = (time.monotonic(), frame, ctx)
                elif force_dir == "ОТВЕТ":
                    pend = self.pending.get((a_, f_))
                    if pend and time.monotonic() - pend[0] <= PAIR_TIMEOUT:
                        ctx = pend[2]
                    self.pending.pop((a_, f_), None)
        else:
            dirn, ctx = self.classify(frame, crc_ok)

        if len(frame) >= 4:
            addr, fc = frame[0], frame[1]
            fcp = fc & 0x7F
            d = frame[2:-2]
        else:
            addr, fc, fcp, d = frame[0] if frame else -1, 0, 0, b""

        if not crc_ok:
            self.crc_errors += 1
        else:
            self.stats[dirn] += 1
            if addr >= 0:
                self.slaves[addr] += 1
            self.funcs[fcp] += 1

        # -- режим RAW: только hex
        if self.args.raw:
            line = f"{ts}  {hexs(frame)}"
            print(line)
            if self._log:
                self._log.write(line + "\n")
            return

        # -- детали
        detail, name = "", ""
        if len(frame) < 4:
            name = "фрагмент/мусор (короче кадра)"
        elif overflow:
            name = "ПЕРЕПОЛНЕНИЕ БУФЕРА (нет тишины на линии?)"
        else:
            name = FC_NAMES.get(fcp, f"нестандартная функция 0x{fcp:02X}")
            try:
                if fc & 0x80:
                    code = d[0] if d else 0
                    detail = (f"ИСКЛЮЧЕНИЕ {code:02X}: "
                              f"{EXCEPTIONS.get(code, 'неизвестный код')}")
                elif dirn in ("ОТВЕТ", "ОТВЕТ?"):
                    detail = decode_response(fcp, d, ctx, self.args.signed)
                else:
                    detail = decode_request(fcp, d)
                    if not detail and dirn == "КАДР ?":
                        detail = decode_response(fcp, d, ctx, self.args.signed)
            except Exception as e:                      # защита от любых нештатных структур
                detail = f"разбор не удался ({e.__class__.__name__})"

        # -- строки вывода
        tag = DIR_TAG.get(dirn, dirn)
        line1 = f"{ts}  {tag}  slave {addr}  FC {fcp:02X} {name}"
        if detail:
            line1 += f"  |  {detail}"
        line2 = f"{'':<{len(ts)}}  {len(frame):>3} б: {hexs(frame)}  CRC {'ok' if crc_ok else 'ОШИБКА!'}"

        rec = {"ts": ts, "dir": dirn, "addr": addr, "fc": fcp, "name": name,
               "detail": detail, "n": len(frame), "crc_ok": crc_ok,
               "hex": hexs(frame), "frame": bytes(frame),
               "ctx": ctx if isinstance(ctx, dict) else None}

        # -- уведомление GUI (если подключён колбэк)
        if self.on_event is not None:
            try:
                self.on_event(rec)
            except Exception:
                pass

        # -- консоль с цветами (в режиме GUI silent=True и печать отключена)
        if not self.silent:
            color = DIR_COLOR.get(dirn, "")
            exc = detail.startswith("ИСКЛЮЧЕНИЕ")
            print(self._c(ts, "\033[90m"),
                  self._c(tag, *(color or "\033[1;93m",)),
                  self._c(f"slave {addr}", "\033[1;95m"),
                  self._c(f"FC {fcp:02X}", "\033[96m"),
                  self._c(name, "\033[2m" if not exc else "\033[0m"),
                  self._c(detail, "\033[1;91m" if exc else "\033[93m") if detail else "")
            print(self._c(line2, "\033[90m") if crc_ok else self._c(line2, "\033[1;91m"))

        self._to_logs(line1, line2, rec)

    # ---------- чтение порта ----------

    def open_port(self) -> bool:
        try:
            self.ser = serial.Serial(
                port=self.args.port,
                baudrate=self.args.baud,
                bytesize=self.args.bytesize,
                parity={"N": serial.PARITY_NONE,
                        "E": serial.PARITY_EVEN,
                        "O": serial.PARITY_ODD}[self.args.parity],
                stopbits=self.args.stopbits,
                timeout=self.gap,          # пауза-разделитель кадров
            )
            return True
        except serial.SerialException as e:
            sys.stderr.write(f"Не удалось открыть порт {self.args.port}: {e}\n"
                             f"Проверьте подключение и имя порта (--list).\n")
            return False

    def stop(self):
        self.running = False

    def read_frame(self):
        """Читает один полный кадр из порта (граница - тишина >= gap).
        Возвращает байты кадра или None, если шина молчит."""
        if self.ser is None:
            return None
        data = self.ser.read(self.ser.in_waiting or 1)
        if not data:
            if self._buf:
                frame = bytes(self._buf)
                self._buf.clear()
                return frame
            return None
        self._buf += data
        # вычитываем всё, что идёт без паузы >= gap
        while True:
            more = self.ser.read(self.ser.in_waiting or 1)
            if not more:
                if self._buf:
                    frame = bytes(self._buf)
                    self._buf.clear()
                    return frame
                return None
            self._buf += more
            if len(self._buf) > MAX_BUF:
                frame = bytes(self._buf)
                self._buf.clear()
                return frame

    def run(self):
        self.running = True
        if not self.open_port():
            return
        self.open_logs()
        print(self._c(
            f"Прослушиваю {self.args.port} @ {self.args.baud} бод, "
            f"{self.args.bytesize}{self.args.parity}{int(self.args.stopbits)}, "
            f"порог тишины {self.gap * 1000:.1f} мс. Остановка - Ctrl+C.",
            "\033[1;97m"))
        try:
            while self.running:
                frame = self.read_frame()
                if frame:
                    self.handle_frame(frame)
        except KeyboardInterrupt:
            pass
        except serial.SerialException as e:
            sys.stderr.write(f"Ошибка порта: {e}\n")
        finally:
            if self.ser:
                self.ser.close()
            self.close_logs()
            self.print_stats()

    def run_active(self, slaves, fc, start, qty, interval_s, timeout_s,
                   scan=False):
        """Активный режим: сами передаём запросы (эмуляция мастера)."""
        self.running = True
        if not self.open_port():
            return
        self.open_logs()
        am = ActiveMaster(self, fc=fc, start=start, qty=qty,
                          interval_s=interval_s, timeout_s=timeout_s)
        print(self._c(
            f"Активный опрос {self.args.port} @ {self.args.baud} бод: "
            f"FC {fc:02X}, старт {start}, кол-во {qty}, пауза {interval_s:.2f} с. "
            f"Остановка - Ctrl+C.", "\033[1;97m"))
        try:
            if scan:
                found = am.scan_once()
                print(self._c(
                    "\nСкан завершён. Отвечают адреса: "
                    + (", ".join(map(str, found)) or "никто"), "\033[1;97m"))
            else:
                am.run(slaves)
        except KeyboardInterrupt:
            pass
        except serial.SerialException as e:
            sys.stderr.write(f"Ошибка порта: {e}\n")
        finally:
            if self.ser:
                self.ser.close()
            self.close_logs()
            self.print_stats()

    # ---------- статистика ----------

    def print_stats(self):
        if not self.stats.get("frames"):
            return
        print("\n" + self._c("=============== ИТОГИ ===============", "\033[1;97m"))
        print(f"Всего кадров: {self.stats['frames']}, ошибок CRC: {self.crc_errors}")
        for base in ("ЗАПРОС", "ЗАПРОС (ШИР)", "ОТВЕТ", "ОТВЕТ?", "КАДР ?"):
            if self.stats.get(base):
                print(f"  {DIR_TAG[base].strip()}: {self.stats[base]}")
        if self.slaves:
            print("По ведомым: " + ", ".join(
                f"slave {a}: {n}" for a, n in self.slaves.most_common(12)))
        if self.funcs:
            print("По функциям: " + ", ".join(
                f"0x{fc:02X}: {n}" for fc, n in self.funcs.most_common(12)))


# ------------------------------------------------------------------------------
# Активный режим: эмуляция мастера (--poll/--scan, галочка в GUI)
# ------------------------------------------------------------------------------

WRITE_FCS = (0x05, 0x06, 0x0F, 0x10)        # ответ == запрос (эхо-подтверждение)
ACTIVE_FCS = (0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x0F, 0x10)


def build_request(addr: int, fc: int, start: int, qty: int) -> bytes:
    """Запрос мастера Modbus RTU с CRC (для активного режима)."""
    if fc == 0x05:
        data = struct.pack(">HH", start, 0xFF00 if qty else 0x0000)
    elif fc in (0x01, 0x02, 0x03, 0x04, 0x06, 0x0F, 0x10):
        data = struct.pack(">HH", start, qty)
    else:
        raise ValueError(f"FC 0x{fc:02X} не поддерживается в активном режиме")
    body = bytes([addr & 0xFF, fc]) + data
    c = crc16(body)
    return body + bytes([c & 0xFF, (c >> 8) & 0xFF])


def expected_response_len(fc: int, qty: int) -> int:
    """Ожидаемая длина нормального ответа в байтах (с CRC)."""
    if fc in (0x01, 0x02):
        return 5 + (qty + 7) // 8
    if fc in (0x03, 0x04):
        return 5 + 2 * qty
    if fc in WRITE_FCS:
        return 8
    return 0


class ActiveMaster:
    """Передаёт запросы в шину и принимает ответы (эмуляция мастера).

    Большинство USB-RS485 адаптеров слышат собственную передачу (эхо):
    _read_answer отбрасывает эхо запроса и возвращает только ответ ведомого.
    """

    def __init__(self, sn: "ModbusSniffer", fc: int = 0x03, start: int = 0,
                 qty: int = 1, interval_s: float = 0.3, timeout_s: float = 0.5):
        self.sn = sn
        self.fc = fc
        self.start = start
        self.qty = qty
        self.interval_s = interval_s
        self.timeout_s = timeout_s
        self.on_status = None        # колбэк строки статуса (GUI)
        self.tag = ""                # префикс статуса (номер задания в GUI)

    # ---------- служебное ----------

    def _status(self, msg: str):
        if self.tag:
            msg = f"{self.tag}{msg}"
        if self.on_status:
            try:
                self.on_status(msg)
            except Exception:
                pass

    def _sleep(self, seconds: float):
        """Пауза, которую можно прервать остановкой."""
        end = time.monotonic() + max(0.0, seconds)
        while self.sn.running and time.monotonic() < end:
            time.sleep(min(0.05, max(0.0, end - time.monotonic())))

    # ---------- приём ответа ----------

    def _read_answer(self, ser, req: bytes):
        """Читает ответ, отбрасывая эхо собственного запроса.
        Возвращает байты ответа или None (тишина на линии)."""
        fcp = req[1] & 0x7F
        exp = expected_response_len(fcp, self.qty)
        deadline = time.monotonic() + self.timeout_s
        quiet = max(self.sn.gap, 0.10)           # тишина = конец приёма
        buf = bytearray()
        last_byte = None
        while time.monotonic() < deadline and self.sn.running:
            chunk = ser.read(ser.in_waiting or 1)
            if chunk:
                buf += chunk
                last_byte = time.monotonic()
            if not buf:
                continue
            b = bytes(buf)
            echo = b.startswith(req)
            partial_echo = echo or req.startswith(b[:min(len(b), len(req))])
            if echo:
                if fcp in WRITE_FCS:
                    if len(b) >= 2 * len(req):        # эхо + подтверждение
                        return b[len(req):2 * len(req)]
                elif len(b) >= len(req) + exp:        # эхо + ответ
                    return b[len(req):len(req) + exp]
            elif not partial_echo and fcp not in WRITE_FCS:
                if len(b) >= 5 and (b[1] & 0x80):     # ответ-исключение
                    return b[:5]
                if len(b) >= exp:
                    return b[:exp]
            # пауза в приёме достаточной длины - считаем приём завершённым
            eff = max(quiet, 0.20) if (echo and fcp not in WRITE_FCS
                                       and len(b) == len(req)) else quiet
            if last_byte is not None and time.monotonic() - last_byte >= eff:
                break
        b = bytes(buf)
        if not b:
            return None
        if b.startswith(req):
            rest = b[len(req):]
            if fcp in WRITE_FCS:
                # подтверждение записи байт в байт равно запросу
                return (b[len(req):2 * len(req)] if len(b) >= 2 * len(req)
                        else b[:len(req)])
            return rest or None
        return b

    # ---------- опрос ----------

    def poll_one(self, addr: int):
        """Один цикл: передать запрос, принять ответ. Ответ или None."""
        sn = self.sn
        req = build_request(addr, self.fc, self.start, self.qty)
        try:
            sn.ser.reset_input_buffer()
            sn.ser.write(req)
            sn.ser.flush()
        except (serial.SerialException, OSError, ValueError) as e:
            sn.running = False
            self._status(f"Ошибка порта: {e}")
            return None
        sn.handle_frame(req, force_dir="ЗАПРОС")
        resp = self._read_answer(sn.ser, req)
        if resp:
            sn.handle_frame(resp, force_dir="ОТВЕТ")
            self._status(f"slave {addr}: ответ {len(resp)} б")
            return resp
        self._status(f"slave {addr}: нет ответа")
        return None

    def poll_params(self, addr: int, fc: int, start: int, qty: int,
                    timeout_s: float | None = None):
        """Один опрос с параметрами, заданными при вызове (список заданий GUI)."""
        old = (self.fc, self.start, self.qty, self.timeout_s)
        self.fc, self.start, self.qty = fc, start, qty
        if timeout_s is not None:
            self.timeout_s = timeout_s
        try:
            return self.poll_one(addr)
        finally:
            self.fc, self.start, self.qty, self.timeout_s = old

    def run(self, slaves):
        """Непрерывный опрос списка адресов по кругу до остановки."""
        while self.sn.running:
            for addr in slaves:
                if not self.sn.running:
                    break
                self.poll_one(addr)
                self._sleep(self.interval_s)

    def scan_once(self, addr_to: int = 247):
        """Однократный скан адресов 1..addr_to. Список отвечающих."""
        found = []
        for addr in range(1, addr_to + 1):
            if not self.sn.running:
                break
            if self.poll_one(addr):
                found.append(addr)
            self._status(f"Скан адресов: {addr}/{addr_to}"
                         + (" - отвечает" if addr in found else ""))
            self._sleep(self.interval_s)
        return found


# ------------------------------------------------------------------------------
# CLI
# ------------------------------------------------------------------------------

EXAMPLES = """\
примеры:
  python modbus_sniffer.py --list
  python modbus_sniffer.py -p COM3
  python modbus_sniffer.py -p /dev/ttyUSB0 -b 115200 --parity E
  python modbus_sniffer.py -p COM3 --log bus.log --csv bus.csv
  python modbus_sniffer.py -p /dev/ttyUSB0 -b 9600 --gap 10 --raw

активный режим (сами передаём запросы - эмуляция мастера):
  python modbus_sniffer.py -p COM3 --scan
  python modbus_sniffer.py -p COM3 --poll 2 --fc 3 --start 0 --qty 5

подбор --gap:
  кадры дробятся (ошибки CRC на кусках)   -> увеличить: --gap 10
  запрос склеивается с ответом            -> уменьшить: --gap 3
"""


# ------------------------------------------------------------------------------
# Протокол XYE (Midea и перепродаваемые клоны: FrigoLine, Mundo Clima, ...)
# ------------------------------------------------------------------------------
# Шина RS-485 (X=A, Y=B, E=GND), 4800 бод, 8N1, модель master/slave.
# Мастер (термостат CCM / линейный контроллер) опрашивает до 64 устройств
# (id 0x00..0x3F), на каждое - временной слайс 130 мс (30 мс передача +
# 100 мс ожидание ответа).  Кадр мастера = 16 байт, кадр устройства = 32 байта.
# Формат: 0xAA <поля> CRC 0x55.  CRC = 255 - (сумма байтов тела) % 256,
# где тело - кадр БЕЗ байта CRC (включая 0xAA и 0x55); проверка целого кадра:
# сумма ВСЕХ его байт % 256 == 255.
# Разбор протокола и эталонный эмулятор (Erlang): https://codeberg.org/vl4d/xye
# Формулы и раскладка сверены на примерах кадров с реальной шины из исходников.
# ------------------------------------------------------------------------------

XYE_BAUD = 4800
XYE_QLEN = 16            # кадр мастера (запрос/команда)
XYE_ALEN = 32            # кадр устройства (статус-отчёт)
XYE_PREAMBLE = 0xAA
XYE_PROLOGUE = 0x55
XYE_C_QUERY = 0xC0       # опрос статуса
XYE_C_SET = 0xC3         # запись настроек
XYE_C_LOCK = 0xCC        # блокировка
XYE_C_UNLOCK = 0xCD      # разблокировка
XYE_CMDS = (0xC0, 0xC3, 0xCC, 0xCD)
XYE_BROADCAST = 0xFF
XYE_MAX_IDS = 0x3F
XYE_SLICE_MS = 130       # слайс на устройство: 30 мс передача + 100 мс ответ
XYE_DEFAULT_SRC = 0x0E   # типичный id мастера/CCM (из примеров реальной шины)

XYE_OPER_NAMES = {
    0x00: "выкл", 0x80: "авто", 0x88: "охлаждение",
    0x82: "осушение", 0x84: "нагрев", 0x81: "вентиляция",
}
XYE_FAN_NAMES = {
    0x80: "авто", 0x01: "высокий", 0x02: "средний", 0x03: "низкий", 0x04: "низкий",
}
XYE_CMD_NAMES = {
    0xC0: "опрос статуса", 0xC3: "запись настроек",
    0xCC: "блокировка", 0xCD: "разблокировка",
}
XYE_OPER_WORDS = {"off": 0x00, "auto": 0x80, "cool": 0x88, "dry": 0x82,
                  "heat": 0x84, "fan": 0x81}
XYE_FAN_WORDS = {"auto": 0x80, "high": 0x01, "medium": 0x02, "low": 0x04}
XYE_MODE_WORDS = {"normal": 0x00, "eco": 0x01, "turbo": 0x02, "swing": 0x04,
                  "vent": 0x88}


def xye_crc(body: bytes) -> int:
    """CRC кадра XYE: 255 - (сумма байтов тела) % 256.
    Тело - кадр БЕЗ байта CRC (включая 0xAA ... 0x55)."""
    return (255 - (sum(body) % 256)) & 0xFF


def xye_frame_ok(f: bytes) -> bool:
    """Проверка целого кадра: длина 16/32, преамбула/пролог, сумма всех
    байт % 256 == 255."""
    return (len(f) in (XYE_QLEN, XYE_ALEN) and f[0] == XYE_PREAMBLE
            and f[-1] == XYE_PROLOGUE and (sum(f) % 256) == 255)


def xye_build_query(cmd: int, unit_id: int, src: int, dst: int,
                    payload: bytes = b"\x00" * 7) -> bytes:
    """Кадр мастера (16 байт): AA cmd id src 0x80 dst payload(7) (255-cmd) CRC 55."""
    core = bytearray([XYE_PREAMBLE, cmd & 0xFF, unit_id & 0xFF, src & 0xFF,
                      0x80, dst & 0xFF])
    core += bytes(payload[:7]).ljust(7, b"\x00")
    core.append((255 - (cmd & 0xFF)) & 0xFF)          # command check
    crc = xye_crc(bytes(core) + bytes([XYE_PROLOGUE]))
    return bytes(core) + bytes([crc, XYE_PROLOGUE])


def xye_build_set(unit_id: int, src: int, dst: int, oper: int, fan: int,
                  temp: int, flags: int = 0, on: int = 0, off: int = 0) -> bytes:
    """Команда записи 0xC3: режим, вентилятор, уставка, таймеры, флаги."""
    payload = bytes([oper & 0xFF, fan & 0xFF, temp & 0xFF, on & 0xFF,
                     off & 0xFF, flags & 0xFF, 0x00])
    return xye_build_query(XYE_C_SET, unit_id, src, dst, payload)


def xye_build_answer(cmd: int, unit_id: int, src: int, dst: int,
                     state24: bytes) -> bytes:
    """Кадр устройства (32 байт): AA cmd 0x80 dst id src статус(24) CRC 55."""
    core = bytearray([XYE_PREAMBLE, cmd & 0xFF, 0x80, dst & 0xFF,
                      unit_id & 0xFF, src & 0xFF])
    core += bytes(state24[:24]).ljust(24, b"\x00")
    crc = xye_crc(bytes(core) + bytes([XYE_PROLOGUE]))
    return bytes(core) + bytes([crc, XYE_PROLOGUE])


def xye_oper_name(v: int) -> str:
    return XYE_OPER_NAMES.get(v & 0xFF, f"0x{v & 0xFF:02X}")


def xye_fan_name(v: int) -> str:
    return XYE_FAN_NAMES.get(v & 0xFF, f"0x{v & 0xFF:02X}")


def xye_temp_name(v: int) -> str:
    """Уставка: байт = °C, 0xFF - не задано."""
    return "—" if v == 0xFF else f"{v}°C"


def xye_half_temp(raw: int) -> str:
    """Температуры T1/T2A/T2B/T3: 0.5°C - 0x30 (по Erlang: (x-40)/2), вне
    диапазона 40..238 - нет данных."""
    return "—" if raw < 40 or raw > 238 else f"{(raw - 40) / 2:.1f}°C"


def xye_flags_name(v: int) -> str:
    """Флаги режима: 0x01 ECO, 0x02 turbo, 0x04 swing, 0x88 vent."""
    v &= 0xFF
    if v == 0:
        return ""
    parts = []
    if v & 0x01:
        parts.append("ECO")
    if v & 0x02:
        parts.append("turbo")
    if v & 0x04:
        parts.append("swing")
    if (v & 0x88) == 0x88:
        parts.append("vent")
    elif v & 0x80:
        parts.append(f"0x{v:02X}")
    return "+".join(parts) or f"0x{v:02X}"


def xye_timer_name(v: int) -> str:
    """Таймер: биты 15мин/30мин/1ч/2ч/4ч/8ч/16ч, 0x80 - недействителен."""
    v &= 0xFF
    if v & 0x80:
        return "недейств."
    if v == 0:
        return "—"
    names = ((0x01, "15мин"), (0x02, "30мин"), (0x04, "1ч"), (0x08, "2ч"),
             (0x10, "4ч"), (0x20, "8ч"), (0x40, "16ч"))
    parts = [nm for bit, nm in names if v & bit]
    return "+".join(parts) or f"0x{v:02X}"


def xye_bits_codes(prefix: str, val: int) -> str:
    """Коды ошибок/защит: каждый установленный бит -> E<позиция>/P<позиция>."""
    return ",".join(f"{prefix}{i}" for i in range(16) if val & (1 << i))


def xye_decode_set(payload: bytes) -> str:
    """Расшифровка полезной нагрузки команды записи 0xC3 (7 байт)."""
    p = bytes(payload)[:7].ljust(7, b"\x00")
    parts = [f"режим={xye_oper_name(p[0])}", f"вент.={xye_fan_name(p[1])}",
             f"уставка={xye_temp_name(p[2])}"]
    fl = xye_flags_name(p[5])
    if fl:
        parts.append(f"флаги={fl}")
    if p[3]:
        parts.append(f"таймер вкл={xye_timer_name(p[3])}")
    if p[4]:
        parts.append(f"таймер выкл={xye_timer_name(p[4])}")
    return ", ".join(parts)


def xye_status_summary(st: "XyeState") -> str:
    """Краткая строка статуса устройства для журнала/таблицы кадров."""
    parts = [xye_oper_name(st.oper)]
    fl = xye_flags_name(st.mode)
    if fl:
        parts.append(fl)
    parts.append(f"вент. {xye_fan_name(st.fan)}")
    parts.append(f"уставка {xye_temp_name(st.temp)}")
    parts.append(f"T1 {xye_half_temp(st.t1)}")
    if st.current != 0xFF:
        parts.append(f"ток {st.current}А")
    if st.err:
        parts.append(f"ошибки {xye_bits_codes('E', st.err)}")
    if st.protect:
        parts.append(f"защиты {xye_bits_codes('P', st.protect)}")
    if st.locked:
        parts.append("замок")
    return ", ".join(parts)


class XyeState:
    """Состояние устройства XYE - адаптация записи #xye{} Erlang-эмулятора
    (include/xye.hrl из vl4d/xye). Значения по умолчанию - как в оригинале."""

    DEFAULTS = {
        "cap1": 0x30, "cap2": 0x10, "oper": 0x88, "fan": 0x80, "temp": 20,
        "t1": 0x5F, "t2a": 0x4C, "t2b": 0xFF, "t3": 0x64, "current": 0xFF,
        "ff03": 0xFF, "on": 0, "off": 0, "run": 1, "mode": 0x00,
        "water": 0x04, "err": 0, "protect": 0, "ccm": 0,
        "l1": 0, "l2": 0, "l3": 0, "locked": False,
    }

    def __init__(self, unit_id: int, **kw):
        self.id = unit_id
        for k, v in self.DEFAULTS.items():
            setattr(self, k, v)
        for k, v in kw.items():
            if k in self.DEFAULTS:
                setattr(self, k, v)

    def serialize(self) -> bytes:
        """24 байта статуса (порядок байт как в serialize_state/1 Erlang)."""
        b = bytearray([self.cap1 & 0xFF, self.cap2 & 0xFF, self.oper & 0xFF,
                       self.fan & 0xFF, self.temp & 0xFF, self.t1 & 0xFF,
                       self.t2a & 0xFF, self.t2b & 0xFF, self.t3 & 0xFF,
                       self.current & 0xFF, self.ff03 & 0xFF, self.on & 0xFF,
                       self.off & 0xFF, self.run & 0xFF, self.mode & 0xFF,
                       (self.water & 0x7F) | (0x80 if self.locked else 0)])
        b += struct.pack("<HH", self.err & 0xFFFF, self.protect & 0xFFFF)
        b += bytes([self.ccm & 0xFF, self.l1 & 0xFF, self.l2 & 0xFF,
                    self.l3 & 0xFF])
        return bytes(b)

    @classmethod
    def parse(cls, unit_id: int, report: bytes) -> "XyeState":
        """Обратная сборка из 24 байт статуса."""
        r = bytes(report)[:24].ljust(24, b"\x00")
        st = cls(unit_id)
        (st.cap1, st.cap2, st.oper, st.fan, st.temp, st.t1, st.t2a, st.t2b,
         st.t3, st.current, st.ff03, st.on, st.off, st.run, st.mode) = r[:15]
        st.water = r[15] & 0x7F
        st.locked = bool(r[15] & 0x80)
        st.err, st.protect = struct.unpack("<HH", r[16:20])
        st.ccm, st.l1, st.l2, st.l3 = r[20:24]
        return st

    def apply_set(self, payload: bytes):
        """Применение команды записи 0xC3: oper, fan, temp, on, off, mode."""
        p = bytes(payload)[:7].ljust(7, b"\x00")
        self.oper, self.fan, self.temp, self.on, self.off, self.mode = p[:6]

    def set_field(self, field: str, value) -> bool:
        """Правка одного поля на ходу (аналог xye:t1(40) в Erlang)."""
        if field == "lock":
            self.locked = bool(value)
            return True
        if field in self.DEFAULTS and isinstance(value, int) \
                and 0 <= value <= 0xFFFF:
            setattr(self, field, value)
            return True
        return False

    def rows(self) -> list:
        """Строки для таблицы параметров: (имя, значение, raw)."""
        half = xye_half_temp
        return [
            ("Режим работы", xye_oper_name(self.oper), f"0x{self.oper:02X}"),
            ("Вентилятор", xye_fan_name(self.fan), f"0x{self.fan:02X}"),
            ("Уставка, °C", xye_temp_name(self.temp), f"0x{self.temp:02X}"),
            ("T1, °C", half(self.t1), f"0x{self.t1:02X}"),
            ("T2A, °C", half(self.t2a), f"0x{self.t2a:02X}"),
            ("T2B, °C", half(self.t2b), f"0x{self.t2b:02X}"),
            ("T3, °C", half(self.t3), f"0x{self.t3:02X}"),
            ("Ток, А", "—" if self.current == 0xFF else str(self.current),
             f"0x{self.current:02X}"),
            ("Частота (ff03)", "—" if self.ff03 == 0xFF else str(self.ff03),
             f"0x{self.ff03:02X}"),
            ("Флаги режима", xye_flags_name(self.mode) or "норм",
             f"0x{self.mode:02X}"),
            ("Таймер вкл", xye_timer_name(self.on), f"0x{self.on:02X}"),
            ("Таймер выкл", xye_timer_name(self.off), f"0x{self.off:02X}"),
            ("Признак работы", "работает" if self.run == 1 else str(self.run),
             f"0x{self.run:02X}"),
            ("Водяной насос", "работает" if self.water & 0x04 else "нет",
             f"0x{self.water:02X}"),
            ("Блокировка", "да" if self.locked else "нет",
             "0x80" if self.locked else "0x00"),
            ("Ошибки (E)", xye_bits_codes("E", self.err) or "—",
             f"0x{self.err:04X}"),
            ("Защиты (P)", xye_bits_codes("P", self.protect) or "—",
             f"0x{self.protect:04X}"),
            ("Связь CCM", str(self.ccm), f"0x{self.ccm:02X}"),
            ("Возможности (cap)", f"{self.cap1:02X}/{self.cap2:02X}",
             f"0x{self.cap1:02X} 0x{self.cap2:02X}"),
            ("Резерв L1/L2/L3", f"{self.l1:02X} {self.l2:02X} {self.l3:02X}",
             "—"),
        ]


class XyeDecoder:
    """Синхронизация по преамбуле 0xAA и разбор кадров XYE из потока байтов.
    Кадр распознаётся по структуре (длина 16/32, контрольные байты и CRC),
    поэтому паузы тишины не требуются."""

    def __init__(self):
        self.buf = bytearray()

    def _valid_query(self, f: bytes) -> bool:
        return (len(f) == XYE_QLEN and f[0] == XYE_PREAMBLE
                and f[4] == 0x80 and f[1] in XYE_CMDS
                and f[13] == ((255 - f[1]) & 0xFF)
                and (f[2] <= XYE_MAX_IDS or f[2] == XYE_BROADCAST)
                and f[3] <= XYE_MAX_IDS and f[5] <= XYE_MAX_IDS
                and xye_frame_ok(f))

    def _valid_answer(self, f: bytes) -> bool:
        return (len(f) == XYE_ALEN and f[0] == XYE_PREAMBLE
                and f[2] == 0x80 and f[1] in XYE_CMDS
                and f[3] <= XYE_MAX_IDS and f[4] <= XYE_MAX_IDS
                and f[5] <= XYE_MAX_IDS and xye_frame_ok(f))

    def _scan(self, final: bool) -> list:
        out = []
        while True:
            if self.buf and self.buf[0] != XYE_PREAMBLE:
                i = self.buf.find(XYE_PREAMBLE)
                del self.buf[:i if i >= 0 else len(self.buf)]
                if not self.buf:
                    break
                continue
            if len(self.buf) < XYE_QLEN:
                break
            if len(self.buf) >= XYE_ALEN \
                    and self._valid_answer(bytes(self.buf[:XYE_ALEN])):
                out.append(bytes(self.buf[:XYE_ALEN]))
                del self.buf[:XYE_ALEN]
                continue
            if self._valid_query(bytes(self.buf[:XYE_QLEN])):
                out.append(bytes(self.buf[:XYE_QLEN]))
                del self.buf[:XYE_QLEN]
                continue
            if len(self.buf) >= XYE_ALEN:
                del self.buf[0]          # рассинхрон - ищем следующую преамбулу
                continue
            break                        # 16..31 байт - ждём продолжение
        return out

    def feed(self, data: bytes) -> list:
        self.buf += bytes(data)
        return self._scan(final=False)

    def flush(self) -> list:
        """Тишина на линии: последняя попытка разбора, затем сброс недокадра."""
        out = self._scan(final=True)
        self.buf.clear()
        return out


class XyeSniffer:
    """Пассивный снифер XYE: приём кадров, классификация запрос/ответ,
    статистика. Интерфейс повторяет ModbusSniffer (порт, логи, on_event)."""

    def __init__(self, args):
        self.args = args
        self.use_colors = (not args.no_colors) and sys.stdout.isatty()
        self.pending = {}          # (id, cmd) -> (monotonic, ctx)
        self.stats = Counter()
        self.slaves = Counter()    # id устройств
        self.funcs = Counter()     # команды 0xC0/0xC3/...
        self.crc_errors = 0
        self.running = False
        self.ser = None
        self._log = None
        self._csv = None
        self.silent = False
        self.on_event = None
        self.decoder = XyeDecoder()
        self.ready = deque()       # разобранные кадры, ожидающие обработки

    def _c(self, s: str, *codes: str) -> str:
        if not self.use_colors:
            return s
        return "".join(codes) + s + "\033[0m"

    def open_logs(self):
        if self.args.log:
            self._log = open(self.args.log, "a", encoding="utf-8", buffering=1)
        if self.args.csv:
            new = (not os.path.exists(self.args.csv)) \
                or os.path.getsize(self.args.csv) == 0
            f = open(self.args.csv, "a", encoding="utf-8", newline="")
            self._csv = csv.writer(f, delimiter=";")
            if new:
                self._csv.writerow(["время", "направление", "id", "команда",
                                    "имя", "детали", "байт", "crc_ok", "hex"])

    def close_logs(self):
        for f in (self._log, getattr(self._csv, "file", None)):
            if f:
                try:
                    f.close()
                except Exception:
                    pass
        self._log, self._csv = None, None

    def _to_logs(self, line1: str, line2: str, rec: dict):
        if self._log:
            self._log.write(line1 + "\n" + line2 + "\n")
        if self._csv:
            self._csv.writerow([rec["ts"], rec["dir"], rec["addr"],
                                f"0x{rec['fc']:02X}", rec["name"], rec["detail"],
                                rec["n"], rec["crc_ok"], rec["hex"]])

    def open_port(self) -> bool:
        try:
            self.ser = serial.Serial(
                port=self.args.port, baudrate=XYE_BAUD, bytesize=8,
                parity=serial.PARITY_NONE, stopbits=1, timeout=0.02)
            return True
        except serial.SerialException as e:
            sys.stderr.write(f"Не удалось открыть порт {self.args.port}: {e}\n"
                             f"Проверьте подключение и имя порта (--list).\n")
            return False

    def stop(self):
        self.running = False

    def read_frame(self):
        """Очередной разобранный кадр XYE или None, если шина молчит."""
        if self.ser is None:
            return None
        while not self.ready:
            data = self.ser.read(self.ser.in_waiting or 32)
            if data:
                self.ready.extend(self.decoder.feed(data))
                continue
            for f in self.decoder.flush():     # тишина: сброс недокадра
                self.ready.append(f)
            if not self.ready:
                return None
        return self.ready.popleft()

    def handle_frame(self, frame: bytes, force_dir: str | None = None):
        self.stats["frames"] += 1
        ts = dt.datetime.now().strftime("%H:%M:%S.%f")[:-3]
        f = bytes(frame)
        crc_ok = xye_frame_ok(f)
        ctx, state, addr, cmd = None, None, -1, 0

        if not crc_ok or len(f) < 4:
            dirn = "КАДР ?"
            if len(f) >= 3:
                addr = f[2] if f[2] <= XYE_MAX_IDS else -1
            cmd = f[1] if len(f) > 1 else 0
        elif f[4] == 0x80 and len(f) == XYE_QLEN:
            # кадр мастера: cmd, id(адресат), master, 0x80, dst
            cmd = f[1]
            addr = f[2]
            ctx = {"cmd": cmd, "id": addr, "master": f[3], "dst": f[5],
                   "payload": f[6:13]}
            if addr == XYE_BROADCAST:
                dirn = "ЗАПРОС (ШИР)"
            else:
                dirn = "ЗАПРОС"
                self.pending[(addr, cmd)] = (time.monotonic(), ctx)
        elif f[2] == 0x80 and len(f) == XYE_ALEN:
            # кадр устройства: cmd, 0x80, dst(мастер), id, src(мастер)
            cmd = f[1]
            addr = f[4]
            pend = self.pending.get((addr, cmd))
            if pend and time.monotonic() - pend[0] <= PAIR_TIMEOUT:
                ctx = pend[1]
            self.pending.pop((addr, cmd), None)
            dirn = "ОТВЕТ"
            state = XyeState.parse(addr, f[6:30])
        else:
            dirn = "КАДР ?"

        if force_dir == "ОТВЕТ" and dirn == "КАДР ?":
            dirn = "ОТВЕТ"                     # передано нами как ответ (эмулятор)
        if not crc_ok:
            self.crc_errors += 1
        else:
            self.stats[dirn] += 1
            if addr >= 0:
                self.slaves[addr] += 1
            self.funcs[cmd] += 1

        if self.args.raw:
            line = f"{ts}  {hexs(f)}"
            print(line)
            if self._log:
                self._log.write(line + "\n")
            return

        name = XYE_CMD_NAMES.get(cmd, f"XYE команда 0x{cmd:02X}") \
            if crc_ok else "битый/чужой кадр"
        detail = ""
        if crc_ok and dirn.startswith("ЗАПРОС"):
            detail = f"мастер 0x{f[3]:02X}"
            if cmd == XYE_C_SET and ctx:
                detail += " | " + xye_decode_set(ctx["payload"])
        elif crc_ok and dirn == "ОТВЕТ" and state is not None:
            detail = xye_status_summary(state)
            if ctx is None:
                detail += " (без парного запроса)"

        tag = DIR_TAG.get(dirn, dirn)
        line1 = f"{ts}  {tag}  id {addr}  CMD {cmd:02X} {name}"
        if detail:
            line1 += f"  |  {detail}"
        line2 = f"{'':<{len(ts)}}  {len(f):>3} б: {hexs(f)}  " \
                f"CRC {'ok' if crc_ok else 'ОШИБКА!'}"

        rec = {"ts": ts, "dir": dirn, "addr": addr, "fc": cmd, "name": name,
               "detail": detail, "n": len(f), "crc_ok": crc_ok,
               "hex": hexs(f), "frame": f, "ctx": ctx, "state": state}

        if self.on_event is not None:
            try:
                self.on_event(rec)
            except Exception:
                pass

        if not self.silent:
            color = DIR_COLOR.get(dirn, "")
            print(self._c(ts, "\033[90m"),
                  self._c(tag, *(color or "\033[1;93m",)),
                  self._c(f"id {addr}", "\033[1;95m"),
                  self._c(f"CMD {cmd:02X}", "\033[96m"),
                  self._c(name, "\033[2m"),
                  self._c(detail, "\033[93m") if detail else "")
            print(self._c(line2, "\033[90m") if crc_ok
                  else self._c(line2, "\033[1;91m"))

        self._to_logs(line1, line2, rec)

    def run(self):
        """Консольный пассивный режим."""
        self.running = True
        if not self.open_port():
            return
        self.open_logs()
        print(self._c(
            f"Прослушиваю {self.args.port} @ {XYE_BAUD} 8N1 (XYE). "
            f"Остановка - Ctrl+C.", "\033[1;97m"))
        try:
            while self.running:
                frame = self.read_frame()
                if frame:
                    self.handle_frame(frame)
        except KeyboardInterrupt:
            pass
        except serial.SerialException as e:
            sys.stderr.write(f"Ошибка порта: {e}\n")
        finally:
            if self.ser:
                self.ser.close()
            self.close_logs()
            self.print_stats()

    def print_stats(self):
        total = self.stats.get("frames", 0)
        req = self.stats.get("ЗАПРОС", 0) + self.stats.get("ЗАПРОС (ШИР)", 0)
        resp = self.stats.get("ОТВЕТ", 0)
        print(f"Итог: кадров {total}, запросов {req}, ответов {resp}, "
              f"ошибок CRC {self.crc_errors}")
        if self.slaves:
            print("Устройства: " + ", ".join(
                f"id {a}: {n}" for a, n in self.slaves.most_common(16)))


class XyeStore:
    """Накопитель статусов устройств XYE (аналог RegisterStore для Modbus).
    Хранит последний статус каждого id; snapshot() разворачивает статусы
    в построчный список параметров для таблицы GUI."""

    def __init__(self):
        self.units = {}            # id -> dict(state, updated, ts, count, src)
        self.version = 0

    def reset(self):
        self.units.clear()
        self.version += 1

    def feed(self, rec: dict):
        st = rec.get("state")
        if st is None:
            return
        u = self.units.get(st.id)
        if u is None:
            u = {"count": 0}
            self.units[st.id] = u
        u["state"] = st
        u["updated"] = time.monotonic()
        u["ts"] = rec.get("ts", "")
        u["src"] = f"0x{rec.get('fc', 0):02X}"
        u["count"] = u["count"] + 1
        self.version += 1

    def fresh_recently(self) -> bool:
        return any(time.monotonic() - u["updated"] < REG_FRESH_SEC
                   for u in self.units.values())

    def snapshot(self) -> list:
        rows = []
        for unit_id in sorted(self.units):
            u = self.units[unit_id]
            for param, value, raw in u["state"].rows():
                rows.append({"id": unit_id, "param": param, "value": value,
                             "raw": raw, "ts": u["ts"], "count": u["count"],
                             "src": u["src"], "updated": u["updated"]})
        return rows


class XyeMaster:
    """Активный режим XYE: опрос/запись устройств (эмуляция мастера CCM).
    Как и ActiveMaster, отбрасывает эхо собственной передачи (большинство
    USB-RS485 адаптеров слышат себя)."""

    def __init__(self, sn: XyeSniffer, src: int = XYE_DEFAULT_SRC,
                 timeout_s: float = 0.1):
        self.sn = sn
        self.src = src & XYE_MAX_IDS
        self.timeout_s = timeout_s
        self.on_status = None
        self.tag = ""

    def _status(self, msg: str):
        if self.tag:
            msg = f"{self.tag}{msg}"
        if self.on_status:
            try:
                self.on_status(msg)
            except Exception:
                pass

    def _sleep(self, seconds: float):
        end = time.monotonic() + max(0.0, seconds)
        while self.sn.running and time.monotonic() < end:
            time.sleep(min(0.05, max(0.0, end - time.monotonic())))

    def _exchange(self, frame: bytes) -> bytes | None:
        ser = self.sn.ser
        if ser is None:
            return None
        try:
            ser.reset_input_buffer()
            ser.write(frame)
            ser.flush()
        except (serial.SerialException, OSError, ValueError) as e:
            self.sn.running = False
            self._status(f"Ошибка порта: {e}")
            return None
        self.sn.handle_frame(frame, force_dir="ЗАПРОС")
        deadline = time.monotonic() + self.timeout_s
        buf = bytearray()
        while time.monotonic() < deadline and self.sn.running:
            chunk = ser.read(ser.in_waiting or 1)
            if chunk:
                buf += chunk
            b = bytes(buf)
            if b.startswith(frame):            # эхо собственного запроса
                del buf[:len(frame)]
                continue
            if len(buf) >= XYE_ALEN:
                cand = bytes(buf[:XYE_ALEN])
                if (cand[2] == 0x80 and cand[1] == frame[1]
                        and cand[4] == frame[2] and xye_frame_ok(cand)):
                    return cand
                del buf[0]                     # мусор - ищем дальше
        return None

    def poll_one(self, unit_id: int) -> bytes | None:
        """Один опрос: передать 0xC0, принять статус. Ответ или None."""
        req = xye_build_query(XYE_C_QUERY, unit_id, self.src, self.src)
        resp = self._exchange(req)
        if resp is not None:
            self.sn.handle_frame(resp, force_dir="ОТВЕТ")
        return resp

    def send_cmd(self, cmd: int, unit_id: int,
                 payload: bytes = b"\x00" * 7) -> bytes | None:
        """Передать команду (0xC3/0xCC/0xCD), вернуть ответ или None."""
        req = xye_build_query(cmd, unit_id, self.src, self.src, payload)
        resp = self._exchange(req)
        if resp is not None:
            self.sn.handle_frame(resp, force_dir="ОТВЕТ")
        return resp

    def set_unit(self, unit_id: int, oper: int, fan: int, temp: int,
                 flags: int = 0, on: int = 0, off: int = 0) -> bytes | None:
        return self.send_cmd(XYE_C_SET, unit_id,
                             bytes([oper & 0xFF, fan & 0xFF, temp & 0xFF,
                                    on & 0xFF, off & 0xFF, flags & 0xFF, 0]))

    def scan_once(self, timeout_s: float = 0.08) -> list:
        """Скан id 0x00..0x3F: список ответивших устройств."""
        found = []
        old_timeout = self.timeout_s
        self.timeout_s = timeout_s
        for unit_id in range(0, XYE_MAX_IDS + 1):
            if not self.sn.running:
                break
            if self.poll_one(unit_id) is not None:
                found.append(unit_id)
        self.timeout_s = old_timeout
        return found


class XyeEmulator:
    """Эмуляция устройства (внутреннего блока) XYE - адаптация Erlang
    эмулятора vl4d/xye (src/xye.erl): отвечает на опрос 0xC0 кадром статуса
    (32 байта), применяет команды 0xC3/0xCC/0xCD и подтверждает их.
    Широковещательную запись (id 0xFF) применяет ко всем устройствам без
    ответа. Если на шине слышен ответ РЕАЛЬНОГО устройства с данным id -
    эмулятор замолкает для этого id (режим наблюдения, monitor=true)."""

    def __init__(self, sn: XyeSniffer, unit_ids=(2,),
                 src: int = XYE_DEFAULT_SRC):
        self.sn = sn
        self.src = src & XYE_MAX_IDS
        self.units = {uid: XyeState(uid) for uid in unit_ids}
        self.monitored = set()     # id реальных устройств - не отвечаем
        self.on_log = None         # колбэк строки журнала (GUI/консоль)
        self.running = False
        self._last_sent = b""
        self._last_sent_t = 0.0
        self._answered_t = {}      # id -> время последнего собственного ответа

    def _log(self, msg: str):
        if self.on_log:
            try:
                self.on_log(msg)
            except Exception:
                pass

    def set_param(self, field: str, value, unit_id: int | None = None) -> bool:
        """Правка состояния на ходу. unit_id=None - всем нашим устройствам."""
        ids = [unit_id] if unit_id is not None else sorted(self.units)
        ok = False
        for uid in ids:
            st = self.units.get(uid)
            if st is None:
                continue
            if st.set_field(field, value):
                ok = True
                self._log(f"id {uid}: {field} = {value!r}")
            else:
                self._log(f"id {uid}: неизвестное поле {field!r}")
        return ok

    def dump(self) -> str:
        lines = []
        for uid in sorted(self.units):
            st = self.units[uid]
            lines.append(f"id {uid} ({'наблюдение' if uid in self.monitored else 'отвечает'}): "
                         + xye_status_summary(st))
        return "\n".join(lines)

    def _send_answer(self, cmd: int, unit_id: int, master_id: int,
                     st: XyeState):
        frame = xye_build_answer(cmd, unit_id, self.src, master_id,
                                 st.serialize())
        try:
            self.sn.ser.write(frame)
            self.sn.ser.flush()
        except (serial.SerialException, OSError, ValueError, AttributeError) as e:
            self._log(f"Ошибка передачи: {e}")
            self.sn.running = False
            return
        self._last_sent = frame
        self._last_sent_t = time.monotonic()
        self._answered_t[unit_id] = time.monotonic()
        self.sn.handle_frame(frame, force_dir="ОТВЕТ")

    def run(self):
        """Блокирующий цикл эмулятора (open_port() должен быть вызван ранее)."""
        self.running = True
        self.sn.running = True
        sn = self.sn
        while sn.running and self.running:
            try:
                frame = sn.read_frame()
            except serial.SerialException as e:
                self._log(f"Ошибка порта: {e}")
                break
            if not frame:
                continue
            if frame == self._last_sent \
                    and time.monotonic() - self._last_sent_t < 0.5:
                continue                       # собственное эхо
            sn.handle_frame(frame)             # лог/статистика/GUI
            try:
                self._dispatch(frame)
            except Exception as e:
                self._log(f"Ошибка обработки: {e.__class__.__name__}: {e}")
        self.running = False

    def _dispatch(self, frame: bytes):
        if len(frame) == XYE_ALEN and frame[2] == 0x80:
            uid = frame[4]
            if uid in self.units \
                    and time.monotonic() - self._answered_t.get(uid, 0.0) > 2.0:
                self.monitored.add(uid)
                self._log(f"id {uid}: слышен ответ реального устройства - "
                          f"перехожу в наблюдение (не отвечаю)")
            elif uid not in self.units and uid not in self.monitored:
                self.monitored.add(uid)
                self._log(f"id {uid}: чужое устройство на шине (наблюдаю)")
            return
        if len(frame) != XYE_QLEN or frame[4] != 0x80:
            return
        cmd, dst_unit, master_id = frame[1], frame[2], frame[3]
        if dst_unit == XYE_BROADCAST:
            if cmd == XYE_C_SET:
                applied = 0
                for uid, st in self.units.items():
                    if uid not in self.monitored:
                        st.apply_set(frame[6:13])
                        applied += 1
                self._log(f"широковещательная запись применена "
                          f"к {applied} устройствам")
            return
        st = self.units.get(dst_unit)
        if st is None or dst_unit in self.monitored:
            return
        if cmd == XYE_C_QUERY:
            self._send_answer(XYE_C_QUERY, dst_unit, master_id, st)
        elif cmd == XYE_C_SET:
            st.apply_set(frame[6:13])
            self._log(f"id {dst_unit}: запись применена "
                      f"({xye_decode_set(frame[6:13])})")
            self._send_answer(XYE_C_SET, dst_unit, master_id, st)
        elif cmd == XYE_C_LOCK:
            st.locked = True
            self._log(f"id {dst_unit}: заблокирован пультом")
            self._send_answer(XYE_C_LOCK, dst_unit, master_id, st)
        elif cmd == XYE_C_UNLOCK:
            st.locked = False
            self._log(f"id {dst_unit}: разблокирован")
            self._send_answer(XYE_C_UNLOCK, dst_unit, master_id, st)


def _xye_parse_val(field: str, s: str):
    """Разбор значения команды консольного эмулятора (имя или число 0x..)."""
    s = s.strip().lower()
    if field == "oper":
        return XYE_OPER_WORDS.get(s)
    if field == "fan":
        return XYE_FAN_WORDS.get(s)
    if field == "mode":
        return XYE_MODE_WORDS.get(s)
    if field in ("lock", "unlock"):
        return True
    try:
        v = int(s, 0)
    except ValueError:
        return None
    return v


def _xye_emu_stdin(emu: XyeEmulator):
    """Интерактивные команды консольного эмулятора (аналог вызовов
    xye:t1(40) и т.п. из Erlang)."""
    fields = {"oper", "fan", "temp", "t1", "t2a", "t2b", "t3", "current",
              "ff03", "run", "mode", "water", "err", "error", "protect",
              "ccm", "l1", "l2", "l3"}
    while True:
        try:
            line = input()
        except (EOFError, KeyboardInterrupt):
            return
        line = line.strip()
        if not line:
            continue
        low = line.lower()
        if low in ("quit", "exit", "q", "стоп"):
            emu.sn.running = False
            emu.running = False
            return
        if low in ("dump", "состояние"):
            print(emu.dump())
            continue
        if low in ("help", "?", "помощь"):
            print("Команды: oper cool|auto|heat|dry|fan|off|0x.., "
                  "fan auto|high|medium|low, temp 16..32, t1/t2a/t2b/t3 <raw>, "
                  "current N, run 0|1, mode normal|eco|turbo|swing|vent, "
                  "water 0|4, err N, protect N, ccm N, lock, unlock, dump, quit")
            continue
        parts = line.split(None, 1)
        field = parts[0].lower()
        if field == "lock":
            emu.set_param("lock", True)
            continue
        if field == "unlock":
            emu.set_param("lock", False)
            continue
        if field == "error":
            field = "err"
        if field not in fields or len(parts) < 2:
            print("Не понял. Помощь: help")
            continue
        val = _xye_parse_val(field, parts[1])
        if field == "err":
            field = "err"
        if val is None:
            print(f"Неверное значение для {field}. Пример: help")
            continue
        emu.set_param(field, val)


def run_xye_passive(args) -> int:
    """Консольный пассивный режим XYE."""
    XyeSniffer(args).run()
    return 0


def run_xye_master(args) -> int:
    """Консольный активный режим XYE: --scan (скан 0..0x3F) или --poll id."""
    if args.scan:
        ids = [0]
    else:
        try:
            ids = [int(x, 0) for x in str(args.poll).split(",") if x.strip()]
        except ValueError:
            print("Неверный список id --poll (пример: 2 или 1,2,5)")
            return 2
        if not ids or any(not (0 <= a <= XYE_MAX_IDS) for a in ids):
            print(f"id XYE должны быть в диапазоне 0..{XYE_MAX_IDS} "
                  f"(0 - скан всех)")
            return 2
    sn = XyeSniffer(args)
    if not sn.open_port():
        return 1
    sn.running = True
    sn.open_logs()
    xm = XyeMaster(sn, src=getattr(args, "xye_src", XYE_DEFAULT_SRC),
                   timeout_s=max(0.08, min(args.rtimeout, 1.0)))
    print(f"Активный опрос XYE {args.port} @ {XYE_BAUD} 8N1: "
          f"id {', '.join(map(str, ids))}. Остановка - Ctrl+C.")
    try:
        while sn.running:
            for uid in ids:
                if not sn.running:
                    break
                if uid == 0:
                    found = xm.scan_once(timeout_s=max(0.08, args.rtimeout))
                    print("Скан XYE 0..0x3F завершён. Отвечают: "
                          + (", ".join(map(str, found)) or "никто"))
                else:
                    xm.poll_one(uid)
                end = time.monotonic() + args.interval
                while sn.running and time.monotonic() < end:
                    time.sleep(min(0.05, max(0.0, end - time.monotonic())))
    except KeyboardInterrupt:
        pass
    except serial.SerialException as e:
        sys.stderr.write(f"Ошибка порта: {e}\n")
    finally:
        sn.running = False
        if sn.ser:
            sn.ser.close()
        sn.close_logs()
        sn.print_stats()
    return 0


def run_xye_emulator(args) -> int:
    """Консольный эмулятор устройства XYE (адаптация Erlang-эмулятора)."""
    sn = XyeSniffer(args)
    try:
        unit_ids = [int(x, 0) for x in str(args.unit_id).split(",") if x.strip()]
    except ValueError:
        print("Неверный --unit-id (пример: 2 или 2,5)")
        return 2
    if not unit_ids or any(not (0 <= a <= XYE_MAX_IDS) for a in unit_ids):
        print(f"id устройств XYE должны быть 0..{XYE_MAX_IDS}")
        return 2
    if not sn.open_port():
        return 1
    emu = XyeEmulator(sn, unit_ids=unit_ids,
                      src=getattr(args, "xye_src", XYE_DEFAULT_SRC))
    emu.on_log = lambda m: print(f"  [эмулятор] {m}")
    print(f"Эмулятор устройства XYE @ {args.port} 4800 8N1, "
          f"id: {', '.join(map(str, unit_ids))}. Остановка - Ctrl+C или quit.")
    print("Команды изменения состояния: oper cool, fan auto, temp 24, "
          "t1 95, current 40, err 8, lock, unlock, dump, help, quit")
    threading.Thread(target=_xye_emu_stdin, args=(emu,), daemon=True).start()
    try:
        emu.run()
    except KeyboardInterrupt:
        pass
    finally:
        emu.running = False
        sn.running = False
        if sn.ser:
            sn.ser.close()
        sn.close_logs()
    print("Эмулятор остановлен.")
    return 0


def parse_args(argv=None):
    p = argparse.ArgumentParser(
        prog="modbus_sniffer",
        description=f"Пассивный снифер Modbus RTU на шине RS-485 (v{VERSION})",
        epilog=EXAMPLES,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("-p", "--port",
                   help="имя порта: COM3, /dev/ttyUSB0 ... (по умолчанию автоопределение)")
    p.add_argument("-b", "--baud", type=int, default=9600,
                   help="скорость, бод (по умолчанию 9600)")
    p.add_argument("--parity", choices=["N", "E", "O"], default="N",
                   help="чётность (по умолчанию N; спецификация Modbus рекомендует E)")
    p.add_argument("--stopbits", type=int, choices=[1, 2], default=1,
                   help="стоповые биты (по умолчанию 1)")
    p.add_argument("--bytesize", type=int, choices=[7, 8], default=8,
                   help="бит данных (по умолчанию 8)")
    p.add_argument("--gap", type=float, default=None, metavar="МС",
                   help="пауза тишины, мс, разделяющая кадры (по умолчанию из скорости)")
    p.add_argument("--log", metavar="ФАЙЛ", help="текстовый журнал кадров")
    p.add_argument("--csv", metavar="ФАЙЛ", help="журнал в CSV (разделитель ';')")
    p.add_argument("--raw", action="store_true", help="выводить только hex-кадры")
    p.add_argument("--signed", action="store_true",
                   help="трактовать регистры ответов как int16 со знаком")
    p.add_argument("--no-colors", action="store_true", help="отключить цвета вывода")
    p.add_argument("--list", action="store_true", help="показать доступные порты и выйти")
    p.add_argument("--gui", action="store_true",
                   help="графический интерфейс (нужен PySide6: pip install PySide6)")
    g_act = p.add_argument_group(
        "активный режим (программа сама передаёт запросы - эмуляция мастера)")
    g_act.add_argument("--poll", metavar="АДР",
                       help="непрерывный опрос адреса или списка: 2  /  1,2,5")
    g_act.add_argument("--scan", action="store_true",
                       help="однократный скан адресов 1..247, затем итог и выход")
    g_act.add_argument("--fc", type=lambda s: int(s, 0), default=3,
                       help="функция опроса: 01,02,03,04,05,06,0F,10 (по умолчанию 03)")
    g_act.add_argument("--start", type=int, default=0, metavar="АДР",
                       help="стартовый адрес регистра/катушки (по умолчанию 0)")
    g_act.add_argument("--qty", type=int, default=1, metavar="N",
                       help="кол-во регистров/катушек; для FC 06 - значение; "
                            "для FC 05 - 0/1 (по умолчанию 1)")
    g_act.add_argument("--interval", type=float, default=0.3, metavar="СЕК",
                       help="пауза между запросами (по умолчанию 0.3)")
    g_act.add_argument("--rtimeout", type=float, default=0.5, metavar="СЕК",
                       help="таймаут ожидания ответа (по умолчанию 0.5)")
    p.add_argument("--proto", choices=["modbus", "xye"], default="modbus",
                   help="протокол шины: modbus (по умолчанию) или xye "
                        "(Midea, 4800 8N1 - кондиционеры/VRF)")
    g_x = p.add_argument_group(
        "протокол XYE (Midea): пассив, мастер и эмулятор устройства")
    g_x.add_argument("--xye-src", type=lambda s: int(s, 0),
                     default=XYE_DEFAULT_SRC, metavar="ID",
                     help="id мастера/CCM для XYE (по умолчанию 0x0E)")
    g_x.add_argument("--unit-id", type=str, default="2", metavar="ID[,ID...]",
                     help="id эмулируемых устройств XYE для --xye-emu "
                          "(по умолчанию 2; можно список: 2,3,4)")
    g_x.add_argument("--xye-emu", action="store_true",
                     help="режим ЭМУЛЯТОРА устройства XYE (адаптация Erlang-"
                          "эмулятора vl4d/xye): отвечает на опрос и команды")
    return p.parse_args(argv)


def show_ports():
    ports = list_ports.comports()
    if not ports:
        print("Последовательные порты не найдены.")
    else:
        print("Доступные порты:")
        for p in ports:
            print(f"  {p.device:<16} {p.description}")


def _ensure_port(args) -> bool:
    """Автоопределение порта, если он не указан. False - портов нет/много."""
    if args.port:
        return True
    ports = list_ports.comports()
    if len(ports) == 1:
        args.port = ports[0].device
        print(f"Порт не указан - использую единственный найденный: {args.port}")
        return True
    print("Укажите порт ключом -p. " + ("Найденные порты:" if ports
                                        else "Порты не найдены."))
    for p in ports:
        print(f"  {p.device:<16} {p.description}")
    return False


def main(argv=None):
    if os.name == "nt":
        os.system("")            # включает обработку ANSI-цветов в терминале Windows 10+
    args = parse_args(argv)

    if args.gui:
        return launch_gui()

    if args.list:
        show_ports()
        return 0

    if args.proto == "xye":
        if args.baud != XYE_BAUD:
            print(f"Протокол XYE работает на фиксированной линии 4800 8N1 - "
                  f"скорость {args.baud} игнорируется.")
        args.baud = XYE_BAUD
        if not _ensure_port(args):
            return 2
        if args.xye_emu:
            return run_xye_emulator(args)
        if args.scan or args.poll:
            return run_xye_master(args)
        return run_xye_passive(args)

    if args.scan or args.poll:
        if args.fc not in ACTIVE_FCS:
            print("В активном режиме поддерживаются FC: 01,02,03,04,05,06,0F,10")
            return 2
        if args.fc in (0x03, 0x04) and not (1 <= args.qty <= 125):
            print("Для FC 03/04 количество регистров должно быть 1..125")
            return 2
        if args.fc in (0x01, 0x02) and not (1 <= args.qty <= 2000):
            print("Для FC 01/02 количество катушек должно быть 1..2000")
            return 2
        sn = ModbusSniffer(args)
        if args.scan:
            sn.run_active([], args.fc, args.start, args.qty,
                          args.interval, args.rtimeout, scan=True)
        else:
            try:
                slaves = [int(x) for x in str(args.poll).split(",") if x.strip()]
            except ValueError:
                print("Неверный список адресов --poll (пример: 2 или 1,2,5)")
                return 2
            if not slaves or any(not (0 <= a <= 247) for a in slaves):
                print("Адреса --poll должны быть в диапазоне 0..247")
                return 2
            sn.run_active(slaves, args.fc, args.start, args.qty,
                          args.interval, args.rtimeout)
        return 0

    if not _ensure_port(args):
        return 2

    sn = ModbusSniffer(args)
    sn.run()
    return 0


# ------------------------------------------------------------------------------
# Графический интерфейс (PySide6):  python modbus_sniffer.py --gui
# ------------------------------------------------------------------------------

GUI_NOTE = "Для режима GUI требуется PySide6. Установите:  pip install PySide6"


def _apply_light_theme(app, QtGui):
    """Светлая тема Fusion - одинаково выглядит в Windows и Linux."""
    app.setStyle("Fusion")
    pal = QtGui.QPalette()
    c = QtGui.QColor
    pal.setColor(QtGui.QPalette.Window, c("#eef1f4"))
    pal.setColor(QtGui.QPalette.WindowText, c("#1e2227"))
    pal.setColor(QtGui.QPalette.Base, c("#ffffff"))
    pal.setColor(QtGui.QPalette.AlternateBase, c("#f3f5f7"))
    pal.setColor(QtGui.QPalette.Text, c("#1e2227"))
    pal.setColor(QtGui.QPalette.Button, c("#e4e8ec"))
    pal.setColor(QtGui.QPalette.ButtonText, c("#1e2227"))
    pal.setColor(QtGui.QPalette.Highlight, c("#2b7cff"))
    pal.setColor(QtGui.QPalette.HighlightedText, c("#ffffff"))
    pal.setColor(QtGui.QPalette.ToolTipBase, c("#fffbe6"))
    pal.setColor(QtGui.QPalette.ToolTipText, c("#1e2227"))
    pal.setColor(QtGui.QPalette.PlaceholderText, c("#8a939b"))
    app.setPalette(pal)
    app.setStyleSheet(
        "QSplitter::handle { background: #dfe4e9; }"
        "QSplitter::handle:hover { background: #b8d4fb; }")


def _build_gui(QtCore, QtGui, QtWidgets):
    """Создаёт классы GUI (вынесено для тестируемости без дисплея)."""

    ROW_BG = {                                  # фон строки по направлению
        "ЗАПРОС": "#e3f2fd", "ЗАПРОС (ШИР)": "#e3f2fd",
        "ОТВЕТ": "#e8f5e9", "ОТВЕТ?": "#fff8e1",
        "КАДР ?": "#fff8e1",
    }
    ROW_FG = {
        "ЗАПРОС": "#1565c0", "ЗАПРОС (ШИР)": "#0277bd",
        "ОТВЕТ": "#2e7d32", "ОТВЕТ?": "#b26a00",
        "КАДР ?": "#b26a00",
    }
    ERR_BG, ERR_FG = "#ffebee", "#c62828"       # ошибки CRC / исключения
    COLUMNS = ["Время", "Направление", "Slave", "FC", "Информация", "Hex", "Байт", "CRC"]
    REG_COLUMNS = ["Slave", "Область", "Адрес", "Значение", "Hex", "Двоичное",
                   "Обновлён", "Обновлений", "Источник", "Пауза"]
    XYE_REG_COLUMNS = ["ID", "Параметр", "Значение", "Raw", "Обновлён",
                       "Обновлений", "Источник", "Пауза"]
    TASK_COLUMNS_MB = ["Состояние", "Slave", "FC", "Адрес", "Кол-во",
                       "Интервал, мс", "Таймаут, мс", "Запросов",
                       "Ответов", "Ошибки", "Управление"]
    TASK_COLUMNS_XYE = ["Состояние", "ID", "Интервал, мс", "Таймаут, мс",
                        "Запросов", "Ответов", "Ошибки", "Управление"]
    MAX_ROWS = 5000                             # максимум строк в таблице
    MAX_RECORDS = 20000                         # максимум кадров в памяти

    class Bridge(QtCore.QObject):
        frame_received = QtCore.Signal(dict)
        status = QtCore.Signal(str)

    class SnifferWindow(QtWidgets.QMainWindow):
        def __init__(self):
            super().__init__()
            self.setWindowTitle(f"Modbus RTU Sniffer - RS-485 (v{VERSION})")
            self.resize(1200, 800)
            self.bridge = Bridge()
            self.bridge.frame_received.connect(self.on_frame)
            self.bridge.status.connect(self.set_status)
            self.sn = None
            self.thread = None
            self.records = deque(maxlen=MAX_RECORDS)
            self.pending = []
            self.regstore = RegisterStore()
            self.xstore = XyeStore()           # статусы устройств XYE
            self.cmdq = queue.Queue()          # команды передачи из GUI в поток порта (XYE)
            self._xm = None                    # XyeMaster активного режима
            self._regs_drawn = -1
            self._reg_keys = []                # текущий состав строк вкладки "Регистры"
            self._reg_style = {}               # оформление строки (свежесть/заморозка)
            self._split_done = False           # начальные размеры сплиттера ещё не заданы
            self.paused = False
            self.tasks = []                    # задания активного опроса
            self.tasks_lock = threading.Lock()
            self._frozen = {}                  # замороженные строки регистров
            self._build_ui()
            self._refresh_ports()
            self.cb_proto.currentIndexChanged.connect(self._switch_proto)

            self.t_rows = QtCore.QTimer(self)
            self.t_rows.timeout.connect(self._flush_rows)
            self.t_rows.start(120)
            self.t_stats = QtCore.QTimer(self)
            self.t_stats.timeout.connect(self._update_stats)
            self.t_stats.start(500)

        # ---------- построение интерфейса ----------

        def _build_ui(self):
            central = QtWidgets.QWidget()
            self.setCentralWidget(central)
            root = QtWidgets.QVBoxLayout(central)
            root.setContentsMargins(8, 8, 8, 8)
            root.setSpacing(6)

            # --- панель порта
            g1 = QtWidgets.QGroupBox("Порт")
            lay1 = QtWidgets.QHBoxLayout(g1)
            lay1.addWidget(QtWidgets.QLabel("Протокол:"))
            self.cb_proto = QtWidgets.QComboBox()
            self.cb_proto.addItem("Modbus RTU", "modbus")
            self.cb_proto.addItem("XYE (Midea), 4800 8N1", "xye")
            self.cb_proto.setToolTip(
                "Modbus RTU - промышленная шина (скорость настраивается).\n"
                "XYE - протокол внутренних блоков кондиционеров/VRF Midea и "
                "клонов\n(FrigoLine, Mundo Clima...): 4800 8N1, кадры 16/32 байта, "
                "до 64 устройств.\nПереключение останавливает опрос и сбрасывает "
                "списки кадров/значений.")
            lay1.addWidget(self.cb_proto)
            lay1.addSpacing(10)
            lay1.addWidget(QtWidgets.QLabel("Порт:"))
            self.cb_port = QtWidgets.QComboBox()
            self.cb_port.setMinimumWidth(180)
            lay1.addWidget(self.cb_port)
            b_refresh = QtWidgets.QPushButton("Обновить")
            b_refresh.clicked.connect(self._refresh_ports)
            lay1.addWidget(b_refresh)
            lay1.addSpacing(10)
            lay1.addWidget(QtWidgets.QLabel("Скорость:"))
            self.cb_baud = QtWidgets.QComboBox()
            self.cb_baud.setEditable(True)
            self.cb_baud.addItems(["1200", "2400", "4800", "9600", "19200",
                                   "38400", "57600", "115200"])
            self.cb_baud.setCurrentText("9600")
            lay1.addWidget(self.cb_baud)
            lay1.addWidget(QtWidgets.QLabel("Чётность:"))
            self.cb_parity = QtWidgets.QComboBox()
            self.cb_parity.addItems(["N - нет", "E - чётная", "O - нечётная"])
            lay1.addWidget(self.cb_parity)
            lay1.addWidget(QtWidgets.QLabel("Стоп-биты:"))
            self.cb_stop = QtWidgets.QComboBox()
            self.cb_stop.addItems(["1", "2"])
            lay1.addWidget(self.cb_stop)
            self.lbl_gap = QtWidgets.QLabel("Тишина, мс:")
            lay1.addWidget(self.lbl_gap)
            self.cb_gap = QtWidgets.QComboBox()
            self.cb_gap.addItems(["авто", "1", "3", "5", "10", "20", "50"])
            self.cb_gap.setToolTip(
                "Пауза тишины между кадрами.\nКадры дробятся (ошибки CRC на кусках) - "
                "увеличьте.\nЗапрос склеивается с ответом - уменьшите.")
            lay1.addWidget(self.cb_gap)
            self.chk_signed = QtWidgets.QCheckBox("int16")
            self.chk_signed.setToolTip("Трактовать регистры ответов как знаковые")
            lay1.addWidget(self.chk_signed)
            lay1.addStretch(1)
            root.addWidget(g1)

            # --- активный опрос (эмуляция мастера)
            g2 = QtWidgets.QGroupBox("Активный опрос (эмуляция мастера)")
            lay2a = QtWidgets.QHBoxLayout(g2)
            self.chk_active = QtWidgets.QCheckBox("Включить")
            self.chk_active.setToolTip(
                "Старт запустит активный опрос вместо пассивного прослушивания.\n"
                "ВНИМАНИЕ: кадры передаются в шину! На живой шине с реальным\n"
                "мастером возможны конфликты - активный режим предназначен для стенда.\n"
                "Если список заданий не пуст - опрашиваются задания из списка.")
            lay2a.addWidget(self.chk_active)
            lay2a.addSpacing(8)
            lay2a.addWidget(QtWidgets.QLabel("Slave:"))
            self.lbl_slave = lay2a.itemAt(lay2a.count() - 1).widget()
            self.spin_slave = QtWidgets.QSpinBox()
            self.spin_slave.setRange(0, 247)
            self.spin_slave.setValue(1)
            self.spin_slave.setToolTip("Адрес ведомого. 0 = скан адресов 1..247 по кругу")
            lay2a.addWidget(self.spin_slave)
            lay2a.addWidget(QtWidgets.QLabel("FC:"))
            self.lbl_fc = lay2a.itemAt(lay2a.count() - 1).widget()
            self.cb_fc_active = QtWidgets.QComboBox()
            for code, txt in ((0x03, "0x03 - чтение регистров"),
                              (0x04, "0x04 - чтение входных рег."),
                              (0x01, "0x01 - чтение катушек"),
                              (0x02, "0x02 - дискретные входы"),
                              (0x06, "0x06 - запись регистра"),
                              (0x05, "0x05 - катушка вкл/выкл")):
                self.cb_fc_active.addItem(txt, code)
            lay2a.addWidget(self.cb_fc_active)
            lay2a.addWidget(QtWidgets.QLabel("Адрес:"))
            self.lbl_start = lay2a.itemAt(lay2a.count() - 1).widget()
            self.spin_start = QtWidgets.QSpinBox()
            self.spin_start.setRange(0, 65535)
            self.spin_start.setToolTip("Стартовый адрес регистра/катушки")
            lay2a.addWidget(self.spin_start)
            lay2a.addWidget(QtWidgets.QLabel("Кол-во/знач.:"))
            self.lbl_qty = lay2a.itemAt(lay2a.count() - 1).widget()
            self.spin_qty = QtWidgets.QSpinBox()
            self.spin_qty.setRange(0, 65535)
            self.spin_qty.setValue(1)
            self.spin_qty.setToolTip(
                "Чтение (01-04): сколько регистров/катушек.\n"
                "FC 06: значение регистра.  FC 05: 0/1 (вкл/выкл).")
            lay2a.addWidget(self.spin_qty)
            lay2a.addWidget(QtWidgets.QLabel("Пауза, мс:"))
            self.spin_interval = QtWidgets.QSpinBox()
            self.spin_interval.setRange(50, 10000)
            self.spin_interval.setSingleStep(50)
            self.spin_interval.setValue(300)
            self.spin_interval.setToolTip("Пауза между запросами")
            lay2a.addWidget(self.spin_interval)
            lay2a.addWidget(QtWidgets.QLabel("Таймаут, мс:"))
            self.spin_rtimeout = QtWidgets.QSpinBox()
            self.spin_rtimeout.setRange(100, 5000)
            self.spin_rtimeout.setSingleStep(100)
            self.spin_rtimeout.setValue(500)
            self.spin_rtimeout.setToolTip("Сколько ждать ответа ведомого")
            lay2a.addWidget(self.spin_rtimeout)
            self.b_add_task = QtWidgets.QPushButton("+ Добавить задание")
            self.b_add_task.setToolTip(
                "Добавить задание в список опроса (ниже).\n"
                "Задания опрашиваются по кругу одновременно;\n"
                "добавлять/удалять/ставить на паузу можно на ходу.")
            self.b_add_task.clicked.connect(lambda _checked: self.add_task())
            lay2a.addWidget(self.b_add_task)

            # --- XYE: однократные команды (видны только в протоколе XYE)
            lay2a.addSpacing(8)
            self.lbl_xye_oper = QtWidgets.QLabel("Режим:")
            lay2a.addWidget(self.lbl_xye_oper)
            self.cb_xye_oper = QtWidgets.QComboBox()
            for code, txt in ((0x00, "выкл"), (0x80, "авто"), (0x88, "охлаждение"),
                              (0x82, "осушение"), (0x84, "нагрев"),
                              (0x81, "вентиляция")):
                self.cb_xye_oper.addItem(txt, code)
            self.cb_xye_oper.setCurrentIndex(2)
            lay2a.addWidget(self.cb_xye_oper)
            self.lbl_xye_fan = QtWidgets.QLabel("Вентилятор:")
            lay2a.addWidget(self.lbl_xye_fan)
            self.cb_xye_fan = QtWidgets.QComboBox()
            for code, txt in ((0x80, "авто"), (0x01, "высокий"),
                              (0x02, "средний"), (0x04, "низкий")):
                self.cb_xye_fan.addItem(txt, code)
            lay2a.addWidget(self.cb_xye_fan)
            self.lbl_xye_temp = QtWidgets.QLabel("Уставка:")
            lay2a.addWidget(self.lbl_xye_temp)
            self.spin_xye_temp = QtWidgets.QSpinBox()
            self.spin_xye_temp.setRange(16, 32)
            self.spin_xye_temp.setValue(24)
            self.spin_xye_temp.setSuffix(" °C")
            self.spin_xye_temp.setToolTip("Уставка температуры для команды записи 0xC3")
            lay2a.addWidget(self.spin_xye_temp)
            self.lbl_xye_flags = QtWidgets.QLabel("Флаги:")
            lay2a.addWidget(self.lbl_xye_flags)
            self.cb_xye_flags = QtWidgets.QComboBox()
            for code, txt in ((0x00, "нет"), (0x01, "ECO (сон)"),
                              (0x02, "turbo"), (0x04, "swing")):
                self.cb_xye_flags.addItem(txt, code)
            lay2a.addWidget(self.cb_xye_flags)
            self.b_xye_set = QtWidgets.QPushButton("Записать (C3)")
            self.b_xye_set.setToolTip(
                "Отправить команду записи 0xC3 устройству (ID из поля Slave;\n"
                "ID 0 = широковещательная запись всем). Требуется запущенный Старт")
            self.b_xye_set.clicked.connect(self._xye_send_set)
            lay2a.addWidget(self.b_xye_set)
            self.b_xye_query = QtWidgets.QPushButton("Опросить (C0)")
            self.b_xye_query.setToolTip(
                "Разовый опрос статуса устройства 0xC0 (ID из поля Slave).\n"
                "Требуется запущенный Старт")
            self.b_xye_query.clicked.connect(self._xye_query_once)
            lay2a.addWidget(self.b_xye_query)
            self.b_xye_lock = QtWidgets.QPushButton("Замок")
            self.b_xye_lock.setToolTip("Команда 0xCC - блокировка пульта устройства")
            self.b_xye_lock.clicked.connect(lambda: self._xye_cmd_once(XYE_C_LOCK))
            lay2a.addWidget(self.b_xye_lock)
            self.b_xye_unlock = QtWidgets.QPushButton("Открыть замок")
            self.b_xye_unlock.setToolTip("Команда 0xCD - разблокировка пульта")
            self.b_xye_unlock.clicked.connect(
                lambda: self._xye_cmd_once(XYE_C_UNLOCK))
            lay2a.addWidget(self.b_xye_unlock)
            self.b_xye_emu = QtWidgets.QPushButton("Эмулятор устройства...")
            self.b_xye_emu.setToolTip(
                "Открыть окно эмулятора устройства XYE (адаптация Erlang-"
                "эмулятора vl4d/xye).\nЭмулятору нужен ОТДЕЛЬНЫЙ порт - он "
                "отвечает как реальный блок. Для стенда:\nмастер на одном порте, "
                "эмулятор на другом (или pty-пара).")
            self.b_xye_emu.clicked.connect(self._open_xye_emulator)
            lay2a.addWidget(self.b_xye_emu)
            self._xye_widgets = (self.lbl_xye_oper, self.cb_xye_oper,
                                 self.lbl_xye_fan, self.cb_xye_fan,
                                 self.lbl_xye_temp, self.spin_xye_temp,
                                 self.lbl_xye_flags, self.cb_xye_flags,
                                 self.b_xye_set, self.b_xye_query,
                                 self.b_xye_lock, self.b_xye_unlock,
                                 self.b_xye_emu)
            self._mb_widgets = (self.lbl_fc, self.cb_fc_active,
                                self.lbl_start, self.spin_start,
                                self.lbl_qty, self.spin_qty)
            for w in self._xye_widgets:
                w.setVisible(False)
            lay2a.addStretch(1)
            root.addWidget(g2)
            self._active_widgets = (self.spin_slave, self.cb_fc_active,
                                    self.spin_start, self.spin_qty,
                                    self.spin_interval, self.spin_rtimeout)
            for w in self._active_widgets:
                w.setEnabled(False)
            self.chk_active.toggled.connect(self._toggle_active)

            # --- список заданий опроса (несколько диапазонов одновременно)
            g_tasks = QtWidgets.QGroupBox(
                "Задания опроса - все диапазоны опрашиваются одновременно")
            layt = QtWidgets.QVBoxLayout(g_tasks)
            layt.setContentsMargins(6, 4, 6, 6)
            bar_t = QtWidgets.QHBoxLayout()
            self.b_del_tasks = QtWidgets.QPushButton("Удалить все задания")
            self.b_del_tasks.clicked.connect(self.clear_tasks)
            bar_t.addWidget(self.b_del_tasks)
            self.lbl_tasks = QtWidgets.QLabel("заданий: 0")
            bar_t.addSpacing(10)
            bar_t.addWidget(self.lbl_tasks)
            bar_t.addStretch(1)
            layt.addLayout(bar_t)
            TASK_COLUMNS = ["Состояние", "Slave", "FC", "Адрес", "Кол-во",
                            "Интервал, мс", "Таймаут, мс", "Запросов",
                            "Ответов", "Ошибки", "Управление"]
            self.ttable = QtWidgets.QTableWidget(0, len(TASK_COLUMNS))
            self.ttable.setHorizontalHeaderLabels(TASK_COLUMNS)
            self.ttable.verticalHeader().setVisible(False)
            self.ttable.setEditTriggers(
                QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
            self.ttable.setSelectionBehavior(
                QtWidgets.QAbstractItemView.SelectionBehavior.SelectRows)
            self.ttable.setMaximumHeight(148)
            htt = self.ttable.horizontalHeader()
            htt.setStretchLastSection(True)
            for col, w in {0: 100, 1: 46, 2: 56, 3: 56, 4: 56, 5: 82, 6: 82,
                           7: 66, 8: 66, 9: 56, 10: 104}.items():
                self.ttable.setColumnWidth(col, w)
            layt.addWidget(self.ttable)
            root.addWidget(g_tasks)

            # --- кнопки управления
            lay2 = QtWidgets.QHBoxLayout()
            self.b_start = QtWidgets.QPushButton("▶  Старт")
            self.b_stop = QtWidgets.QPushButton("■  Стоп")
            self.b_pause = QtWidgets.QPushButton("Пауза экрана")
            self.b_clear = QtWidgets.QPushButton("Очистить")
            self.b_stop.setEnabled(False)
            self.b_start.clicked.connect(self.start)
            self.b_stop.clicked.connect(self.stop)
            self.b_pause.clicked.connect(self.toggle_pause)
            self.b_clear.clicked.connect(self.clear_all)
            for b in (self.b_start, self.b_stop, self.b_pause, self.b_clear):
                lay2.addWidget(b)
            self.status = QtWidgets.QLabel("Остановлен")
            f = self.status.font()
            f.setBold(True)
            self.status.setFont(f)
            lay2.addSpacing(16)
            lay2.addWidget(self.status, 1)
            root.addLayout(lay2)

            # --- фильтры
            g3 = QtWidgets.QGroupBox("Фильтры (применяются живо, включая уже показанные кадры)")
            lay3 = QtWidgets.QHBoxLayout(g3)
            lay3.addWidget(QtWidgets.QLabel("Slave:"))
            self.f_slave = QtWidgets.QLineEdit()
            self.f_slave.setPlaceholderText("напр. 5")
            self.f_slave.setFixedWidth(70)
            lay3.addWidget(self.f_slave)
            lay3.addWidget(QtWidgets.QLabel("FC (hex):"))
            self.f_fc = QtWidgets.QLineEdit()
            self.f_fc.setPlaceholderText("напр. 03")
            self.f_fc.setFixedWidth(70)
            lay3.addWidget(self.f_fc)
            lay3.addWidget(QtWidgets.QLabel("Направление:"))
            self.f_dir = QtWidgets.QComboBox()
            self.f_dir.addItems(["Все", "Запросы", "Ответы", "Без пары"])
            lay3.addWidget(self.f_dir)
            self.f_crc = QtWidgets.QCheckBox("Только ошибки CRC / исключения")
            lay3.addWidget(self.f_crc)
            b_rst = QtWidgets.QPushButton("Сбросить")
            b_rst.clicked.connect(self._reset_filters)
            lay3.addWidget(b_rst)
            lay3.addStretch(1)
            root.addWidget(g3)

            # --- таблица кадров
            self.table = QtWidgets.QTableWidget(0, len(COLUMNS))
            self.table.setHorizontalHeaderLabels(COLUMNS)
            self.table.verticalHeader().setVisible(False)
            self.table.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
            self.table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectionBehavior.SelectRows)
            self.table.setAlternatingRowColors(False)
            mono = QtGui.QFont("Consolas")
            mono.setStyleHint(QtGui.QFont.StyleHint.Monospace)
            mono.setPointSize(9)
            self.table.setFont(mono)
            hh = self.table.horizontalHeader()
            hh.setSectionResizeMode(4, QtWidgets.QHeaderView.ResizeMode.Stretch)
            for col, w in {0: 88, 1: 112, 2: 52, 3: 52, 5: 280, 6: 46, 7: 76}.items():
                self.table.setColumnWidth(col, w)
            # плавная прокрутка списков (не "прыгает" по строкам)
            self.table.setVerticalScrollMode(
                QtWidgets.QAbstractItemView.ScrollMode.ScrollPerPixel)
            self.table.verticalHeader().setDefaultSectionSize(20)
            self.table.verticalScrollBar().setSingleStep(24)
            # --- вкладки: кадры + регистры (вид значений как в Modbus Poll)
            self.tabs = QtWidgets.QTabWidget()

            page_frames = QtWidgets.QWidget()
            vf = QtWidgets.QVBoxLayout(page_frames)
            vf.setContentsMargins(0, 0, 0, 0)
            vf.addWidget(self.table)

            page_regs = QtWidgets.QWidget()
            vr = QtWidgets.QVBoxLayout(page_regs)
            vr.setContentsMargins(0, 4, 0, 0)
            vr.setSpacing(6)
            bar = QtWidgets.QHBoxLayout()
            bar.addWidget(QtWidgets.QLabel("Slave:"))
            self.lbl_slave_r = bar.itemAt(bar.count() - 1).widget()
            self.f_slave_r = QtWidgets.QLineEdit()
            self.f_slave_r.setPlaceholderText("напр. 1")
            self.f_slave_r.setFixedWidth(70)
            self.f_slave_r.setToolTip("Показать значения только указанного ведомого")
            bar.addWidget(self.f_slave_r)
            bar.addSpacing(10)
            bar.addWidget(QtWidgets.QLabel("Адреса:"))
            self.lbl_addr_mode = bar.itemAt(bar.count() - 1).widget()
            self.cb_addr_mode = QtWidgets.QComboBox()
            self.cb_addr_mode.addItems(["Протокол (0...)", "PLC (40001...)", "Hex"])
            self.cb_addr_mode.setToolTip(
                "Как показывать адрес:\n"
                "  Протокол - адрес из кадра (0-based)\n"
                "  PLC - стиль Modbus Poll: регистр 0 области 4x = 40001\n"
                "  Hex - шестнадцатеричный адрес")
            bar.addWidget(self.cb_addr_mode)
            bar.addSpacing(10)
            b_rexport = QtWidgets.QPushButton("Экспорт CSV")
            b_rexport.clicked.connect(self._export_regs_csv)
            bar.addWidget(b_rexport)
            b_rclear = QtWidgets.QPushButton("Очистить")
            b_rclear.clicked.connect(self._clear_regs)
            bar.addWidget(b_rclear)
            bar.addStretch(1)
            self.lbl_regs = QtWidgets.QLabel("регистров: 0")
            bar.addWidget(self.lbl_regs)
            vr.addLayout(bar)

            self.rtable = QtWidgets.QTableWidget(0, len(REG_COLUMNS))
            self.rtable.setHorizontalHeaderLabels(REG_COLUMNS)
            self.rtable.verticalHeader().setVisible(False)
            self.rtable.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
            self.rtable.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectionBehavior.SelectRows)
            self.rtable.setFont(mono)
            rh = self.rtable.horizontalHeader()
            rh.setSectionResizeMode(5, QtWidgets.QHeaderView.ResizeMode.Stretch)
            for col, w in {0: 52, 1: 96, 2: 72, 3: 90, 4: 84, 6: 74, 7: 84,
                           8: 62, 9: 46}.items():
                self.rtable.setColumnWidth(col, w)
            self.rtable.setVerticalScrollMode(
                QtWidgets.QAbstractItemView.ScrollMode.ScrollPerPixel)
            self.rtable.verticalHeader().setDefaultSectionSize(20)
            self.rtable.verticalScrollBar().setSingleStep(24)
            vr.addWidget(self.rtable, 1)

            self.tabs.addTab(page_frames, "Кадры")
            self.tabs.addTab(page_regs, "Регистры")
            self.f_slave_r.textChanged.connect(self._regs_view_changed)
            self.cb_addr_mode.currentIndexChanged.connect(self._regs_view_changed)
            self.chk_signed.toggled.connect(self._regs_view_changed)

            # --- статистика: компактные две строки вместо большой панели
            w_stats = QtWidgets.QWidget()
            lay4 = QtWidgets.QVBoxLayout(w_stats)
            lay4.setContentsMargins(12, 2, 12, 3)
            lay4.setSpacing(1)
            row_a = QtWidgets.QHBoxLayout()
            row_a.setSpacing(3)
            self.lbl_total = QtWidgets.QLabel("0")
            self.lbl_req = QtWidgets.QLabel("0")
            self.lbl_resp = QtWidgets.QLabel("0")
            self.lbl_unp = QtWidgets.QLabel("0")
            self.lbl_crc = QtWidgets.QLabel("0")
            stat_font = self.lbl_total.font()
            stat_font.setPointSize(max(stat_font.pointSize() - 1, 8))
            for txt, w in [("Кадров:", self.lbl_total),
                           ("Запросов:", self.lbl_req),
                           ("Ответов:", self.lbl_resp),
                           ("Без пары:", self.lbl_unp),
                           ("Ошибок CRC:", self.lbl_crc)]:
                cap = QtWidgets.QLabel(txt)
                cap.setFont(stat_font)
                row_a.addWidget(cap)
                w.setFont(stat_font)
                row_a.addWidget(w)
                row_a.addSpacing(12)
            row_b = QtWidgets.QHBoxLayout()
            row_b.setSpacing(12)
            self.lbl_slaves = QtWidgets.QLabel("По ведомым: -")
            self.lbl_funcs = QtWidgets.QLabel("По функциям: -")
            self.lbl_slaves.setFont(stat_font)
            self.lbl_funcs.setFont(stat_font)
            row_b.addWidget(self.lbl_slaves)
            row_b.addWidget(self.lbl_funcs)
            row_b.addStretch(1)
            row_a.addStretch(1)
            lay4.addLayout(row_a)
            lay4.addLayout(row_b)
            self.w_stats = w_stats

            # --- вертикальный разделитель: таблицы сверху, статистика снизу.
            # Границу можно тащить мышью - таблице регистров можно отдать
            # любую высоту (статистика схлопывается в две строки).
            self.splitter = QtWidgets.QSplitter(QtCore.Qt.Orientation.Vertical)
            self.splitter.setChildrenCollapsible(False)
            self.splitter.setHandleWidth(5)
            self.splitter.addWidget(self.tabs)
            self.splitter.addWidget(w_stats)
            self.splitter.setStretchFactor(0, 1)
            self.splitter.setStretchFactor(1, 0)
            root.addWidget(self.splitter, 1)

            # --- меню
            m_file = self.menuBar().addMenu("&Файл")
            act_csv = QtGui.QAction("Экспорт &CSV...", self)
            act_csv.triggered.connect(self._export_csv)
            act_txt = QtGui.QAction("Экспорт &TXT...", self)
            act_txt.triggered.connect(self._export_txt)
            act_regcsv = QtGui.QAction("Экспорт CSV (&регистры)...", self)
            act_regcsv.triggered.connect(self._export_regs_csv)
            act_exit = QtGui.QAction("&Выход", self)
            act_exit.triggered.connect(self.close)
            for a in (act_csv, act_txt, act_regcsv):
                m_file.addAction(a)
            act_emu = QtGui.QAction("XYE &эмулятор устройства...", self)
            act_emu.triggered.connect(self._open_xye_emulator)
            m_file.addAction(act_emu)
            m_file.addSeparator()
            m_file.addAction(act_exit)
            m_help = self.menuBar().addMenu("&Справка")
            act_about = QtGui.QAction("&О программе", self)
            act_about.triggered.connect(self._about)
            m_help.addAction(act_about)

            self.statusBar().showMessage(
                "Пассивный режим: только приём (A/B + GND).  'Активный опрос' + задания "
                "- программа опрашивает все диапазоны из списка заданий (для стенда).  "
                "Протокол XYE: переключение в панели 'Порт', эмулятор - кнопкой в панели "
                "'Активный опрос'.")

        # ---------- служебное ----------

        def set_status(self, text: str):
            self.status.setText(text)
            self.status.setStyleSheet(
                "color: #c62828;" if text.startswith("Ошибка") else "color: #1e2227;")

        def _about(self):
            QtWidgets.QMessageBox.about(
                self, "О программе",
                "<b>Modbus RTU Sniffer</b> v" + VERSION + "<br>"
                "Пассивный прослушиватель шины RS-485 + активный опрос "
                "(эмуляция мастера).<br><br>"
                "Ядро декодирования общее с консольной версией "
                "(modbus_sniffer.py).")

        def closeEvent(self, event):
            self.stop()
            event.accept()

        def showEvent(self, event):
            super().showEvent(event)
            if not self._split_done:
                self._split_done = True
                QtCore.QTimer.singleShot(0, self._apply_split_sizes)

        def _apply_split_sizes(self):
            """Начальная пропорция: таблицам - всё свободное место."""
            total = self.splitter.height()
            stats_h = max(self.w_stats.sizeHint().height(), 24)
            if total > stats_h + 120:
                self.splitter.setSizes([total - stats_h, stats_h])

        # ---------- порт ----------

        def _refresh_ports(self):
            cur = self.cb_port.currentData()
            self.cb_port.clear()
            for p in list_ports.comports():
                self.cb_port.addItem(f"{p.device} — {p.description}", p.device)
            if cur is not None:
                i = self.cb_port.findData(cur)
                if i >= 0:
                    self.cb_port.setCurrentIndex(i)
            if self.cb_port.count() == 0:
                self.cb_port.addItem("порты не найдены", None)

        def _toggle_active(self, on):
            for w in self._active_widgets:
                w.setEnabled(on)

        # ---------- переключение протокола Modbus / XYE ----------

        def _is_xye(self) -> bool:
            return self.cb_proto.currentData() == "xye"

        def _fill_fc_combo(self):
            """Содержимое списка FC зависит от протокола."""
            self.cb_fc_active.blockSignals(True)
            self.cb_fc_active.clear()
            if self._is_xye():
                for code, txt in ((XYE_C_QUERY, "0xC0 - опрос статуса"),
                                  (XYE_C_SET, "0xC3 - запись настроек"),
                                  (XYE_C_LOCK, "0xCC - блокировка"),
                                  (XYE_C_UNLOCK, "0xCD - разблокировка")):
                    self.cb_fc_active.addItem(txt, code)
            else:
                for code, txt in ((0x03, "0x03 - чтение регистров"),
                                  (0x04, "0x04 - чтение входных рег."),
                                  (0x01, "0x01 - чтение катушек"),
                                  (0x02, "0x02 - дискретные входы"),
                                  (0x06, "0x06 - запись регистра"),
                                  (0x05, "0x05 - катушка вкл/выкл")):
                    self.cb_fc_active.addItem(txt, code)
            self.cb_fc_active.setCurrentIndex(0)
            self.cb_fc_active.blockSignals(False)

        def _reconfigure_tables(self):
            """Колонки таблиц заданий и значений зависят от протокола."""
            xye = self._is_xye()
            tcols = TASK_COLUMNS_XYE if xye else TASK_COLUMNS_MB
            self.ttable.clear()
            self.ttable.setColumnCount(len(tcols))
            self.ttable.setHorizontalHeaderLabels(tcols)
            if xye:
                widths = {0: 96, 1: 44, 2: 86, 3: 86, 4: 70, 5: 70, 6: 60, 7: 104}
            else:
                widths = {0: 100, 1: 46, 2: 56, 3: 56, 4: 56, 5: 82, 6: 82,
                          7: 66, 8: 66, 9: 56, 10: 104}
            for col, w in widths.items():
                self.ttable.setColumnWidth(col, w)
            self._task_ctrl_col = len(tcols) - 1
            self.ttable.setRowCount(0)
            self.lbl_tasks.setText("заданий: 0")

            rcols = XYE_REG_COLUMNS if xye else REG_COLUMNS
            self.rtable.clear()
            self.rtable.setColumnCount(len(rcols))
            self.rtable.setHorizontalHeaderLabels(rcols)
            if xye:
                rwidths = {0: 44, 1: 180, 2: 150, 3: 110, 5: 78, 6: 88, 7: 52}
                # снять stretch Modbus-колонки "Двоичное" (5) и растянуть "Значение"
                self.rtable.horizontalHeader().setSectionResizeMode(
                    5, QtWidgets.QHeaderView.ResizeMode.Interactive)
                self.rtable.horizontalHeader().setSectionResizeMode(
                    2, QtWidgets.QHeaderView.ResizeMode.Stretch)
            else:
                rwidths = {0: 52, 1: 96, 2: 72, 3: 90, 4: 84, 6: 74, 7: 84,
                           8: 62, 9: 46}
                self.rtable.horizontalHeader().setSectionResizeMode(
                    2, QtWidgets.QHeaderView.ResizeMode.Interactive)
                self.rtable.horizontalHeader().setSectionResizeMode(
                    5, QtWidgets.QHeaderView.ResizeMode.Stretch)
            for col, w in rwidths.items():
                self.rtable.setColumnWidth(col, w)
            self.rtable.setRowCount(0)
            self.lbl_regs.setText("параметров: 0" if xye else "регистров: 0")

        def _switch_proto(self, *_):
            """Переключение Modbus <-> XYE: остановка движка, перенастройка
            панелей и таблиц, сброс накопителей."""
            xye = self._is_xye()
            self.stop()
            # панель порта: у XYE фиксированная линия 4800 8N1, тишина не нужна
            self.lbl_gap.setVisible(not xye)
            self.cb_gap.setVisible(not xye)
            self.chk_signed.setVisible(not xye)
            if xye:
                self.cb_baud.setCurrentText(str(XYE_BAUD))
                self.cb_parity.setCurrentIndex(0)
                self.cb_stop.setCurrentIndex(0)
                for w in (self.spin_slave, self.spin_interval, self.spin_rtimeout):
                    w.setEnabled(True)
            else:
                self._toggle_active(self.chk_active.isChecked())
            # панель активного опроса
            self.lbl_slave.setText("ID устройства:" if xye else "Slave:")
            self.spin_slave.setToolTip(
                "XYE: id устройства 0..0x3F; 0 - скан 1..0x3F"
                if xye else "Адрес ведомого. 0 = скан адресов 1..247 по кругу")
            self.b_add_task.setToolTip(
                "XYE: добавить задание опроса (id, интервал, таймаут);\n"
                "добавлять/удалять/пауза - на ходу"
                if xye else
                "Добавить задание в список опроса (ниже).\n"
                "Задания опрашиваются по кругу одновременно;\n"
                "добавлять/удалять/ставить на паузу можно на ходу.")
            for w in self._mb_widgets:
                w.setVisible(not xye)
            for w in self._xye_widgets:
                w.setVisible(xye)
            self._fill_fc_combo()
            # вкладка значений
            self.lbl_slave_r.setText("ID:" if xye else "Slave:")
            self.lbl_addr_mode.setVisible(not xye)
            self.cb_addr_mode.setVisible(not xye)
            self.tabs.setTabText(1, "Параметры XYE" if xye else "Регистры")
            self._reconfigure_tables()
            # сброс накопителей и заморозок
            with self.tasks_lock:
                self.tasks.clear()
            self.regstore.reset()
            self.xstore.reset()
            self._frozen.clear()
            self._regs_drawn = -1
            self._reg_keys = []
            self._reg_style = {}
            self._refresh_regs()
            self.statusBar().showMessage(
                "XYE (Midea): 4800 8N1, до 64 устройств, слайс 130 мс. "
                "Старт: пассивный приём, список заданий - активный опрос, "
                "кнопки C0/C3/CC/CD - однократные команды. "
                "Эмулятор устройства - отдельным окном."
                if xye else
                "Пассивный режим: только приём (A/B + GND).  'Активный опрос' + задания "
                "- программа опрашивает все диапазоны из списка заданий (для стенда).")
            self.set_status("Протокол: "
                            + ("XYE (Midea) - 4800 8N1" if xye else "Modbus RTU"))

        def start(self):
            if self.thread is not None:      # уже работает
                return
            port = self.cb_port.currentData()
            if not port:
                self.set_status("Ошибка: порт не выбран")
                return
            if self._is_xye():
                self._start_xye(port)
                return
            try:
                baud = int(self.cb_baud.currentText())
            except ValueError:
                self.set_status("Ошибка: неверная скорость")
                return
            gap_text = self.cb_gap.currentText()
            gap = None if gap_text == "авто" else float(gap_text)
            args = argparse.Namespace(
                port=port, baud=baud,
                parity=("N", "E", "O")[self.cb_parity.currentIndex()],
                stopbits=(1, 2)[self.cb_stop.currentIndex()],
                bytesize=8, gap=gap, log=None, csv=None, raw=False,
                signed=self.chk_signed.isChecked(),
                no_colors=True, list=False, gui=False)
            with self.tasks_lock:
                have_tasks = bool(self.tasks)
            if have_tasks:                   # список заданий - главный режим
                self._start_with_args(args, "tasks")
                return
            if self.chk_active.isChecked():  # одиночное задание из формы
                fc = self.cb_fc_active.currentData()
                qty = self.spin_qty.value()
                if fc in (0x01, 0x02) and not (1 <= qty <= 2000):
                    self.set_status("Ошибка: для FC 01/02 количество 1..2000")
                    return
                if fc in (0x03, 0x04) and not (1 <= qty <= 125):
                    self.set_status("Ошибка: для FC 03/04 количество 1..125")
                    return
                if self.spin_slave.value() == 0:      # скан адресов 1..247
                    active = dict(slave=0, fc=fc,
                                  start=self.spin_start.value(), qty=qty,
                                  interval_ms=self.spin_interval.value(),
                                  timeout_ms=self.spin_rtimeout.value())
                    self._start_with_args(args, active)
                    return
                task, err = self._task_from_form()    # одиночный опрос -> в список
                if err:
                    self.set_status("Ошибка: " + err)
                    return
                self.add_task(task)
                self._start_with_args(args, "tasks")
                return
            self._start_with_args(args, None)

        def _start_xye(self, port):
            """Запуск XYE-движка: список заданий - активный опрос, иначе приём."""
            args = argparse.Namespace(
                port=port, baud=XYE_BAUD, parity="N", stopbits=1, bytesize=8,
                gap=None, log=None, csv=None, raw=False, signed=False,
                no_colors=True, list=False, gui=False, proto="xye",
                xye_src=XYE_DEFAULT_SRC, unit_id="2", xye_emu=False)
            with self.tasks_lock:
                have_tasks = bool(self.tasks)
            self._start_with_args(args, "xye_tasks" if have_tasks else None)

        def _start_with_args(self, args, active=None):
            if self.thread is not None:      # уже работает
                return
            if getattr(args, "proto", "modbus") == "xye":
                sn = XyeSniffer(args)
            else:
                sn = ModbusSniffer(args)
            sn.silent = True
            sn.on_event = self.bridge.frame_received.emit
            sn.running = True
            self.sn = sn
            if active == "tasks":
                with self.tasks_lock:
                    n_tasks = len(self.tasks)
                self.thread = threading.Thread(
                    target=self._tasks_loop, args=(sn,), daemon=True)
                status = (f"Активный опрос: заданий {n_tasks} @ "
                          f"{args.port} {args.baud}")
            elif active == "xye_tasks":
                with self.tasks_lock:
                    n_tasks = len(self.tasks)
                self.thread = threading.Thread(
                    target=self._xye_tasks_loop, args=(sn,), daemon=True)
                status = f"XYE опрос: заданий {n_tasks} @ {args.port} 4800 8N1"
            elif isinstance(active, dict):
                self.thread = threading.Thread(
                    target=self._active_loop, args=(sn, active), daemon=True)
                mode = ("Скан адресов 1..247" if active["slave"] == 0
                        else f"Активный опрос slave {active['slave']}")
                status = (f"{mode}: FC {active['fc']:02X}, рег. {active['start']}, "
                          f"кол-во {active['qty']} @ {args.port} {args.baud}")
            else:
                if getattr(args, "proto", "modbus") == "xye":
                    self.thread = threading.Thread(
                        target=self._xye_reader_loop, args=(sn,), daemon=True)
                    status = f"Слушаю {args.port} @ 4800 8N1 (XYE)"
                else:
                    self.thread = threading.Thread(
                        target=self._reader_loop, args=(sn,), daemon=True)
                    status = f"Слушаю {args.port} @ {args.baud} 8{args.parity}{args.stopbits}"
            self.thread.start()
            self._set_running(True)
            self._update_stats()        # сразу показать нули новой сессии
            self.set_status(status)

        def _reader_loop(self, sn):
            try:
                if not sn.open_port():
                    self.sn = None
                    self.bridge.status.emit(
                        f"Ошибка: не удалось открыть порт {sn.args.port}")
                    return
                sn.open_logs()
                while sn.running:
                    try:
                        frame = sn.read_frame()
                    except serial.SerialException as e:
                        self.bridge.status.emit(f"Ошибка порта: {e}")
                        break
                    if frame:
                        sn.handle_frame(frame)
            finally:
                if sn.ser is not None:
                    try:
                        sn.ser.close()
                    except Exception:
                        pass
                sn.close_logs()
                sn.running = False
            self.bridge.status.emit("Остановлен")

        def _active_loop(self, sn, cfg):
            am = ActiveMaster(sn, fc=cfg["fc"], start=cfg["start"], qty=cfg["qty"],
                              interval_s=cfg["interval_ms"] / 1000.0,
                              timeout_s=cfg["timeout_ms"] / 1000.0)
            am.on_status = self.bridge.status.emit
            try:
                if not sn.open_port():
                    self.sn = None
                    self.bridge.status.emit(
                        f"Ошибка: не удалось открыть порт {sn.args.port}")
                    return
                sn.open_logs()
                if cfg["slave"] == 0:
                    while sn.running:
                        found = am.scan_once()
                        self.bridge.status.emit(
                            "Скан 1..247 завершён. Отвечают: "
                            + (", ".join(map(str, found)) or "никто"))
                else:
                    am.run([cfg["slave"]])
            except serial.SerialException as e:
                self.bridge.status.emit(f"Ошибка порта: {e}")
            finally:
                if sn.ser is not None:
                    try:
                        sn.ser.close()
                    except Exception:
                        pass
                sn.close_logs()
                sn.running = False
            self.bridge.status.emit("Остановлен")

        def _tasks_loop(self, sn):
            """Опрос списка заданий по кругу (добавление/пауза - на ходу)."""
            am = ActiveMaster(sn)
            am.on_status = self.bridge.status.emit
            try:
                if not sn.open_port():
                    self.sn = None
                    self.bridge.status.emit(
                        f"Ошибка: не удалось открыть порт {sn.args.port}")
                    return
                sn.open_logs()
                next_due = {}            # id(задания) -> время следующего запроса
                while sn.running:
                    with self.tasks_lock:
                        tasks = list(self.tasks)
                    live = {id(t) for t in tasks}
                    for k in [k for k in next_due if k not in live]:
                        next_due.pop(k, None)
                    todo = [t for t in tasks if not t.get("paused")]
                    if not todo:
                        am._sleep(0.1)
                        continue
                    now = time.monotonic()
                    t = min(todo, key=lambda x: next_due.get(id(x), 0.0))
                    due = next_due.get(id(t), 0.0)
                    if now < due:
                        am._sleep(min(due - now, 0.2))
                        continue
                    try:
                        idx = tasks.index(t) + 1
                    except ValueError:
                        idx = 0
                    am.tag = f"[{idx}/{len(tasks)}] "
                    resp = am.poll_params(t["slave"], t["fc"], t["start"],
                                          t["qty"],
                                          timeout_s=t["timeout_ms"] / 1000.0)
                    am.tag = ""
                    with self.tasks_lock:
                        t["req"] += 1
                        if resp is None:
                            t["err"] += 1
                        else:
                            t["ok"] += 1
                    next_due[id(t)] = time.monotonic() + t["interval_ms"] / 1000.0
            except serial.SerialException as e:
                self.bridge.status.emit(f"Ошибка порта: {e}")
            finally:
                if sn.ser is not None:
                    try:
                        sn.ser.close()
                    except Exception:
                        pass
                sn.close_logs()
                sn.running = False
            self.bridge.status.emit("Остановлен")

        # ---------- XYE: движки приёма/опроса и однократные команды ----------

        def _xye_reader_loop(self, sn):
            """Пассивный приём XYE + исполнение команд из очереди GUI."""
            try:
                if not sn.open_port():
                    self.sn = None
                    self.bridge.status.emit(
                        f"Ошибка: не удалось открыть порт {sn.args.port}")
                    return
                sn.open_logs()
                while sn.running:
                    if not self.cmdq.empty():
                        self._exec_cmdq(sn)
                        continue
                    frame = sn.read_frame()
                    if frame:
                        sn.handle_frame(frame)
            except serial.SerialException as e:
                self.bridge.status.emit(f"Ошибка порта: {e}")
            finally:
                if sn.ser is not None:
                    try:
                        sn.ser.close()
                    except Exception:
                        pass
                sn.close_logs()
                sn.running = False
            self.bridge.status.emit("Остановлен")

        def _xye_tasks_loop(self, sn):
            """Опрос списка XYE-заданий по кругу (id 0 = скан 1..0x3F).
            Добавление/пауза/удаление заданий и однократные команды - на ходу."""
            xm = XyeMaster(sn, src=XYE_DEFAULT_SRC)
            xm.on_status = self.bridge.status.emit
            self._xm = xm
            try:
                if not sn.open_port():
                    self.sn = None
                    self.bridge.status.emit(
                        f"Ошибка: не удалось открыть порт {sn.args.port}")
                    return
                sn.open_logs()
                next_due = {}
                while sn.running:
                    if not self.cmdq.empty():
                        self._exec_cmdq(sn)
                        continue
                    with self.tasks_lock:
                        tasks = list(self.tasks)
                    live = {id(t) for t in tasks}
                    for k in [k for k in next_due if k not in live]:
                        next_due.pop(k, None)
                    todo = [t for t in tasks if not t.get("paused")]
                    if not todo:
                        xm._sleep(0.1)
                        continue
                    now = time.monotonic()
                    t = min(todo, key=lambda x: next_due.get(id(x), 0.0))
                    due = next_due.get(id(t), 0.0)
                    if now < due:
                        xm._sleep(min(due - now, 0.2))
                        continue
                    try:
                        idx = tasks.index(t) + 1
                    except ValueError:
                        idx = 0
                    xm.tag = f"[{idx}/{len(tasks)}] "
                    with self.tasks_lock:
                        t["req"] += 1
                    if t["id"] == 0:                    # скан 1..0x3F
                        found = xm.scan_once(
                            timeout_s=max(0.08, t["timeout_ms"] / 1000.0))
                        xm.tag = ""
                        with self.tasks_lock:
                            if found:
                                t["ok"] += 1
                            else:
                                t["err"] += 1
                    else:
                        resp = xm.poll_one(t["id"])
                        xm.tag = ""
                        with self.tasks_lock:
                            if resp is None:
                                t["err"] += 1
                            else:
                                t["ok"] += 1
                    next_due[id(t)] = time.monotonic() + t["interval_ms"] / 1000.0
            except serial.SerialException as e:
                self.bridge.status.emit(f"Ошибка порта: {e}")
            finally:
                if sn.ser is not None:
                    try:
                        sn.ser.close()
                    except Exception:
                        pass
                sn.close_logs()
                sn.running = False
            self.bridge.status.emit("Остановлен")

        def _xye_ensure_engine(self) -> bool:
            """Движок должен работать, чтобы передавать команды C0/C3/CC/CD."""
            if self.thread is not None:
                return True
            self.start()          # пассивный приём XYE (или список заданий)
            return self.thread is not None

        def _xye_once(self, item):
            """Поставить команду передачи в очередь потока порта."""
            port = self.cb_port.currentData()
            if not port:
                self.set_status("Ошибка: порт не выбран")
                return
            if not self._xye_ensure_engine():
                return
            self.cmdq.put(item)

        def _xye_send_set(self):
            uid = self.spin_slave.value()
            uid = XYE_BROADCAST if uid == 0 else uid
            self._xye_once(("set", uid, self.cb_xye_oper.currentData(),
                            self.cb_xye_fan.currentData(),
                            self.spin_xye_temp.value(),
                            self.cb_xye_flags.currentData()))
            self.set_status(f"Команда 0xC3 поставлена в очередь "
                            f"(id {uid if uid != XYE_BROADCAST else '0xFF (всем)'})")

        def _xye_query_once(self):
            uid = self.spin_slave.value()
            if uid == 0:
                self.set_status("Ошибка: для опроса укажите ID устройства 1..63")
                return
            self._xye_once(("query", uid))
            self.set_status(f"Опрос 0xC0 id {uid} поставлен в очередь")

        def _xye_cmd_once(self, cmd):
            uid = self.spin_slave.value()
            uid = XYE_BROADCAST if uid == 0 else uid
            self._xye_once(("cmd", cmd, uid))
            self.set_status(f"Команда 0x{cmd:02X} id "
                            f"{uid if uid != XYE_BROADCAST else '0xFF (всем)'} "
                            f"поставлена в очередь")

        def _exec_cmdq(self, sn):
            """Исполнение команд передачи (только в потоке порта!)."""
            try:
                item = self.cmdq.get_nowait()
            except queue.Empty:
                return
            xm = self._xm
            if xm is None:
                xm = XyeMaster(sn, src=XYE_DEFAULT_SRC, timeout_s=0.3)
                self._xm = xm
            kind = item[0]
            if kind == "query":
                uid = item[1]
                resp = xm.poll_one(uid)
                self.bridge.status.emit(
                    f"Опрос id {uid}: "
                    + ("ответ получен" if resp is not None else "нет ответа"))
            elif kind == "set":
                _, uid, oper, fan, temp, flags = item
                resp = xm.set_unit(uid, oper, fan, temp, flags)
                self.bridge.status.emit(
                    f"Запись 0xC3 id {uid}: "
                    + ("подтверждена устройством" if resp is not None
                       else "нет ответа"))
            elif kind == "cmd":
                _, cmd, uid = item
                resp = xm.send_cmd(cmd, uid)
                self.bridge.status.emit(
                    f"Команда 0x{cmd:02X} id {uid}: "
                    + ("подтверждена устройством" if resp is not None
                       else "нет ответа"))

        def _open_xye_emulator(self):
            """Окно эмулятора устройства XYE (адаптация Erlang-эмулятора)."""
            dlg = getattr(self, "_emu_dlg", None)
            if dlg is None:                 # единственный экземпляр на окно
                dlg = XyeEmuDialog()
                self._emu_dlg = dlg
            dlg.show()
            dlg.raise_()
            dlg.activateWindow()

        # ---------- задания опроса ----------

        def _task_from_form(self):
            """Задание из формы активного опроса. (dict, None) или (None, ошибка)."""
            if self._is_xye():
                uid = self.spin_slave.value()
                if not (0 <= uid <= XYE_MAX_IDS):
                    return None, f"для XYE id устройства 0..{XYE_MAX_IDS}"
                return {"id": uid, "interval_ms": self.spin_interval.value(),
                        "timeout_ms": max(80, self.spin_rtimeout.value()),
                        "paused": False, "req": 0, "ok": 0, "err": 0,
                        "last": ""}, None
            fc = self.cb_fc_active.currentData()
            qty = self.spin_qty.value()
            if fc in (0x01, 0x02) and not (1 <= qty <= 2000):
                return None, "для FC 01/02 количество 1..2000"
            if fc in (0x03, 0x04) and not (1 <= qty <= 125):
                return None, "для FC 03/04 количество 1..125"
            task = {"slave": self.spin_slave.value(), "fc": fc,
                    "start": self.spin_start.value(), "qty": qty,
                    "interval_ms": self.spin_interval.value(),
                    "timeout_ms": self.spin_rtimeout.value(),
                    "paused": False, "req": 0, "ok": 0, "err": 0, "last": ""}
            return task, None

        def add_task(self, task=None):
            """Добавить задание опроса (можно во время опроса - начнётся сразу)."""
            if task is None:
                task, err = self._task_from_form()
                if err:
                    self.set_status("Ошибка: " + err)
                    return
            with self.tasks_lock:
                self.tasks.append(task)
                n = len(self.tasks)
            if self.thread is None:
                self.chk_active.setChecked(True)
            self._rebuild_task_table()
            running = self.thread is not None
            if self._is_xye():
                self.set_status(
                    f"Задание {n}: id {task['id']}"
                    + (" (скан 1..0x3F)" if task["id"] == 0 else "")
                    + f", интервал {task['interval_ms']} мс"
                    + (" - уже опрашивается" if running
                       else " - нажмите Старт для запуска опроса"))
                return
            self.set_status(
                f"Задание {n}: slave {task['slave']}, FC {task['fc']:02X}, "
                f"рег. {task['start']}..{task['start'] + max(task['qty'] - 1, 0)}"
                + (" - уже опрашивается" if running
                   else " - нажмите Старт для запуска опроса"))

        def remove_task(self, row):
            with self.tasks_lock:
                if 0 <= row < len(self.tasks):
                    self.tasks.pop(row)
            self._rebuild_task_table()

        def clear_tasks(self):
            with self.tasks_lock:
                self.tasks.clear()
            self._rebuild_task_table()

        def _toggle_task_pause(self, row):
            paused = None
            with self.tasks_lock:
                if 0 <= row < len(self.tasks):
                    t = self.tasks[row]
                    t["paused"] = not t["paused"]
                    paused = t["paused"]
            if paused is None:
                return
            self._rebuild_task_table()
            self.set_status(f"Задание {row + 1}: "
                            + ("пауза" if paused else "опрос продолжается"))

        def _rebuild_task_table(self):
            """Перерисовать таблицу заданий (кнопки пересоздаются заново)."""
            t = self.ttable
            t.setRowCount(0)
            with self.tasks_lock:
                tasks = list(self.tasks)
            running = self.thread is not None
            xye = self._is_xye()
            ctrl_col = getattr(self, "_task_ctrl_col", len(TASK_COLUMNS_MB) - 1)
            for i, task in enumerate(tasks):
                row = t.rowCount()
                t.insertRow(row)
                state = ("пауза" if task["paused"]
                         else ("опрашивается" if running else "готово"))
                if xye:
                    vals = [state, str(task["id"]), str(task["interval_ms"]),
                            str(task["timeout_ms"]), str(task["req"]),
                            str(task["ok"]), str(task["err"])]
                else:
                    vals = [state, str(task["slave"]), f"0x{task['fc']:02X}",
                            str(task["start"]), str(task["qty"]),
                            str(task["interval_ms"]), str(task["timeout_ms"]),
                            str(task["req"]), str(task["ok"]), str(task["err"])]
                for col, v in enumerate(vals):
                    it = QtWidgets.QTableWidgetItem(v)
                    if col == 0:
                        it.setForeground(QtGui.QColor(
                            {"пауза": "#b26a00", "опрашивается": "#2e7d32",
                             "готово": "#616161"}.get(state, "#1e2227")))
                    else:
                        it.setTextAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
                    t.setItem(row, col, it)
                w = QtWidgets.QWidget()
                h = QtWidgets.QHBoxLayout(w)
                h.setContentsMargins(2, 0, 2, 0)
                h.setSpacing(2)
                bp = QtWidgets.QToolButton()
                bp.setText("▶" if task["paused"] else "||")
                bp.setToolTip("Возобновить задание" if task["paused"]
                              else "Пауза задания")
                bp.clicked.connect(
                    lambda _checked=False, r=row: self._toggle_task_pause(r))
                bd = QtWidgets.QToolButton()
                bd.setText("×")
                bd.setToolTip("Удалить задание")
                bd.clicked.connect(
                    lambda _checked=False, r=row: self.remove_task(r))
                h.addWidget(bp)
                h.addWidget(bd)
                t.setCellWidget(row, ctrl_col, w)
            self.lbl_tasks.setText(f"заданий: {len(tasks)}")

        def _refresh_task_stats(self):
            """Живое обновление счётчиков/статусов в таблице заданий."""
            t = self.ttable
            with self.tasks_lock:
                tasks = list(self.tasks)
            if t.rowCount() != len(tasks):
                self._rebuild_task_table()
                return
            running = self.thread is not None
            xye = self._is_xye()
            if xye:
                upd_map = lambda task: [(0, "пауза" if task["paused"] else
                                         ("опрашивается" if running else "готово")),
                                        (4, str(task["req"])),
                                        (5, str(task["ok"])),
                                        (6, str(task["err"]))]
            else:
                upd_map = lambda task: [(0, "пауза" if task["paused"] else
                                         ("опрашивается" if running else "готово")),
                                        (7, str(task["req"])),
                                        (8, str(task["ok"])),
                                        (9, str(task["err"]))]
            for row, task in enumerate(tasks):
                upd = upd_map(task)
                for col, v in upd:
                    it = t.item(row, col)
                    if it is not None and it.text() != v:
                        it.setText(v)
                        if col == 0:
                            state = v
                            it.setForeground(QtGui.QColor(
                                {"пауза": "#b26a00", "опрашивается": "#2e7d32",
                                 "готово": "#616161"}.get(state, "#1e2227")))

        def stop(self):
            if self.sn is not None:
                self.sn.running = False
            if self.thread is not None:
                self.thread.join(2.0)
                self.thread = None
            self._set_running(False)

        def _set_running(self, running: bool):
            self.b_start.setEnabled(not running)
            self.b_stop.setEnabled(running)

        # ---------- пауза / очистка ----------

        def toggle_pause(self):
            self.paused = not self.paused
            if self.paused:
                self.b_pause.setText("Продолжить")
                self.set_status("Экран заморожен - приём кадров продолжается")
            else:
                self.b_pause.setText("Пауза экрана")
                self._rebuild_table()
                self.table.scrollToBottom()

        def clear_all(self):
            self.records.clear()
            self.pending.clear()
            self.table.setRowCount(0)
            self.regstore.reset()
            self.xstore.reset()
            self._frozen.clear()
            self._reg_keys = []
            self._refresh_regs()
            if self.sn is not None:
                self.sn.stats.clear()
                self.sn.slaves.clear()
                self.sn.funcs.clear()
                self.sn.crc_errors = 0
                self.sn.pending.clear()
            self._update_stats()

        # ---------- фильтры ----------

        def _match(self, rec: dict) -> bool:
            s = self.f_slave.text().strip()
            if s:
                try:
                    if rec["addr"] != int(s):
                        return False
                except ValueError:
                    return False
            raw = self.f_fc.text().strip()
            if raw:
                try:
                    if rec["fc"] != int(raw, 16):
                        return False
                except ValueError:
                    return False
            d = self.f_dir.currentText()
            if d == "Запросы" and not rec["dir"].startswith("ЗАПРОС"):
                return False
            if d == "Ответы" and not rec["dir"].startswith("ОТВЕТ"):
                return False
            if d == "Без пары" and rec["dir"] not in ("ОТВЕТ?", "КАДР ?"):
                return False
            if self.f_crc.isChecked() and rec["crc_ok"]:
                return False
            return True

        def _reset_filters(self):
            self.f_slave.clear()
            self.f_fc.clear()
            self.f_dir.setCurrentIndex(0)
            self.f_crc.setChecked(False)
            self._rebuild_table()

        # ---------- отображение ----------

        def on_frame(self, rec: dict):
            self.records.append(rec)
            if self._is_xye():
                try:
                    self.xstore.feed(rec)
                except Exception:
                    pass
            else:
                try:
                    self.regstore.feed(rec.get("frame", b""), rec["dir"],
                                       rec.get("ctx"), rec["crc_ok"])
                except Exception:
                    pass
            if not self.paused:
                self.pending.append(rec)

        def _flush_rows(self):
            self._refresh_regs()       # регистры обновляются живо даже при паузе экрана
            if self.paused:
                self.pending.clear()    # при снятии паузы пересоберём из records
                return
            if not self.pending:
                return
            sb = self.table.verticalScrollBar()
            at_bottom = sb.value() >= sb.maximum() - 8   # был ли пользователь внизу
            rows, self.pending = self.pending, []
            for rec in rows:
                if self._match(rec):
                    self._append_row(rec)
            excess = self.table.rowCount() - MAX_ROWS
            for _ in range(max(excess, 0)):
                self.table.removeRow(0)
            if at_bottom:                # тянуть вниз только если пользователь и так внизу
                self.table.scrollToBottom()

        def _append_row(self, rec: dict):
            t = self.table
            row = t.rowCount()
            t.insertRow(row)
            err = (not rec["crc_ok"]) or rec["detail"].startswith("ИСКЛЮЧЕНИЕ")
            bg = QtGui.QColor(ERR_BG if err else ROW_BG.get(rec["dir"], "#ffffff"))
            fg = QtGui.QColor(ERR_FG if err else ROW_FG.get(rec["dir"], "#1e2227"))
            dir_text = DIR_TAG.get(rec["dir"], rec["dir"]).strip()
            info = rec["name"] + (("  |  " + rec["detail"]) if rec["detail"] else "")
            vals = [rec["ts"], dir_text, str(rec["addr"]), f"0x{rec['fc']:02X}",
                    info, rec["hex"], str(rec["n"]),
                    "ok" if rec["crc_ok"] else "ОШИБКА"]
            for col, v in enumerate(vals):
                it = QtWidgets.QTableWidgetItem(v)
                it.setBackground(bg)
                it.setForeground(fg)
                if col in (2, 6):
                    it.setTextAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
                t.setItem(row, col, it)

        def _rebuild_table(self):
            if self.paused:
                return
            matched = []
            for rec in reversed(self.records):
                if self._match(rec):
                    matched.append(rec)
                    if len(matched) >= MAX_ROWS:
                        break
            matched.reverse()
            self.table.setRowCount(0)
            for rec in matched:
                self._append_row(rec)
            self.table.scrollToBottom()

        # ---------- регистры (вкладка "Регистры", вид как в Modbus Poll) ----------

        def _regs_view_changed(self, *_):
            self._regs_drawn = -1      # заставит таймер перерисовать таблицу

        def _toggle_reg_freeze(self, key):
            """Пауза/продолжение обновления строки регистров (кнопка справа)."""
            if self._is_xye():
                if key in self._frozen:
                    del self._frozen[key]
                    msg = "Обновление параметра возобновлено"
                else:
                    for r in self._regs_filtered():
                        if (r["id"], r["param"]) == key:
                            self._frozen[key] = dict(r)
                            break
                    else:
                        return
                    msg = "Параметр заморожен - значение не обновляется"
                self._regs_drawn = -1
                self._refresh_regs()
                self.set_status(msg)
                return
            if key in self._frozen:
                del self._frozen[key]
                msg = "Обновление строки возобновлено"
            else:
                for r in self._regs_filtered():
                    if (r["slave"], r["area"], r["addr"]) == key:
                        self._frozen[key] = dict(r)
                        break
                else:
                    return
                msg = "Строка заморожена - значение не обновляется"
            self._regs_drawn = -1
            self._refresh_regs()
            self.set_status(msg)

        def _clear_regs(self):
            self.regstore.reset()
            self.xstore.reset()
            self._frozen.clear()
            self._reg_keys = []
            self._regs_drawn = -1
            self._refresh_regs()

        def _regs_filtered(self):
            if self._is_xye():
                rows = self.xstore.snapshot()
                s = self.f_slave_r.text().strip()
                if s:
                    try:
                        rows = [r for r in rows if r["id"] == int(s)]
                    except ValueError:
                        rows = []
                return rows
            rows = self.regstore.snapshot()
            s = self.f_slave_r.text().strip()
            if s:
                try:
                    rows = [r for r in rows if r["slave"] == int(s)]
                except ValueError:
                    rows = []
            return rows

        def _addr_text(self, area: str, addr: int, mode: int) -> str:
            if mode == 1:                              # PLC base-1
                return f"{PLC_BASE[area] + addr:05d}"
            if mode == 2:                              # hex
                return f"0x{addr:04X}"
            return str(addr)

        def _refresh_regs(self):
            if self._is_xye():
                xs = self.xstore
                if xs.version == self._regs_drawn and not xs.fresh_recently():
                    return
                self._regs_drawn = xs.version
                self._sync_xye()
                return
            st = self.regstore
            fresh = any(time.monotonic() - c["updated"] < REG_FRESH_SEC
                        for c in st.cells.values())
            if st.version == self._regs_drawn and not fresh:
                return
            self._regs_drawn = st.version
            self._sync_regs()

        def _reg_row_data(self, r, mode, signed):
            """Данные строки регистров: тексты колонок + оформление."""
            key = (r["slave"], r["area"], r["addr"])
            fz = self._frozen.get(key)
            disp = dict(fz) if fz else r       # замороженный снимок строки
            area, val = disp["area"], disp["value"]
            if area in ("coil", "di"):
                val_s, hex_s, bin_s = str(val), f"0x{val:02X}", str(val)
            else:
                val_s = str(s16(val) if signed else val)
                hex_s, bin_s = f"0x{val:04X}", f"{val:016b}"
            if fz is not None:                 # заморожено - серый стиль
                style, bg, fg = "frozen", "#eceff1", "#78909c"
            else:
                fresh = time.monotonic() - r["updated"] < REG_FRESH_SEC
                style = "fresh" if fresh else "norm"
                bg = "#fff9c4" if fresh else "#ffffff"
                fg = "#1e2227"
            vals = [str(disp["slave"]), AREA_NAME[area],
                    self._addr_text(area, disp["addr"], mode), val_s,
                    hex_s, bin_s, disp["ts"], str(disp["count"]), disp["src"]]
            return key, vals, style, bg, fg, fz

        def _sync_regs(self):
            """Обновить таблицу регистров, НЕ сбрасывая прокрутку.

            Строки пересоздаются только при изменении НАБОРА регистров
            (новый адрес, смена фильтра/ведомого). Обычное обновление
            значений пишется в существующие ячейки - скроллбар остаётся
            на месте, и список не "прыгает" в начало при опросе."""
            rows = self._regs_filtered()
            mode = self.cb_addr_mode.currentIndex()
            signed = self.chk_signed.isChecked()
            t = self.rtable
            sb = t.verticalScrollBar()
            keys = [(r["slave"], r["area"], r["addr"]) for r in rows]
            if keys != self._reg_keys or t.rowCount() != len(keys):
                # изменился состав строк (или таблица рассинхронизирована)
                pos = sb.value()
                t.setRowCount(0)
                self._reg_keys = keys
                self._reg_style = {}
                for r in rows:
                    row = t.rowCount()
                    t.insertRow(row)
                    key, vals, style, bg, fg, fz = self._reg_row_data(
                        r, mode, signed)
                    self._reg_style[key] = style
                    for col, v in enumerate(vals):
                        it = QtWidgets.QTableWidgetItem(v)
                        it.setBackground(QtGui.QColor(bg))
                        it.setForeground(QtGui.QColor(fg))
                        if col != 1:
                            it.setTextAlignment(
                                QtCore.Qt.AlignmentFlag.AlignCenter)
                        t.setItem(row, col, it)
                    btn = QtWidgets.QToolButton()
                    btn.setText("▶" if fz is not None else "||")
                    btn.setToolTip("Возобновить обновление строки"
                                   if fz is not None
                                   else "Пауза: строка перестанет обновляться")
                    btn.clicked.connect(
                        lambda _checked=False, k=key: self._toggle_reg_freeze(k))
                    t.setCellWidget(row, len(REG_COLUMNS) - 1, btn)
                sb.setValue(min(pos, sb.maximum()))
            else:                              # те же строки - обновляем на месте
                for row, r in enumerate(rows):
                    key, vals, style, bg, fg, fz = self._reg_row_data(
                        r, mode, signed)
                    colorize = self._reg_style.get(key) != style
                    if colorize:
                        self._reg_style[key] = style
                    for col, v in enumerate(vals):
                        it = t.item(row, col)
                        if it is None:
                            continue
                        if it.text() != v:
                            it.setText(v)
                        if colorize:
                            it.setBackground(QtGui.QColor(bg))
                            it.setForeground(QtGui.QColor(fg))
                    btn = t.cellWidget(row, len(REG_COLUMNS) - 1)
                    if btn is not None:
                        new_txt = "▶" if fz is not None else "||"
                        if btn.text() != new_txt:
                            btn.setText(new_txt)
                            btn.setToolTip("Возобновить обновление строки"
                                           if fz is not None
                                           else "Пауза: строка перестанет "
                                                "обновляться")
            self.lbl_regs.setText(f"регистров: {len(rows)}")

        def _sync_xye(self):
            """Обновить таблицу параметров XYE, НЕ сбрасывая прокрутку
            (та же схема "обновление на месте", что и у регистров)."""
            rows = self._regs_filtered()
            t = self.rtable
            sb = t.verticalScrollBar()
            keys = [(r["id"], r["param"]) for r in rows]
            if keys != self._reg_keys or t.rowCount() != len(keys):
                # изменился состав строк (или таблица рассинхронизирована)
                pos = sb.value()
                t.setRowCount(0)
                self._reg_keys = keys
                self._reg_style = {}
                for r in rows:
                    row = t.rowCount()
                    t.insertRow(row)
                    key = (r["id"], r["param"])
                    fz = self._frozen.get(key)
                    disp = dict(fz) if fz else r
                    style = "frozen" if fz is not None else (
                        "fresh" if time.monotonic() - r["updated"]
                        < REG_FRESH_SEC else "norm")
                    bg, fg = {"frozen": ("#eceff1", "#78909c"),
                              "fresh": ("#fff9c4", "#1e2227"),
                              "norm": ("#ffffff", "#1e2227")}[style]
                    self._reg_style[key] = style
                    vals = [str(disp["id"]), disp["param"], str(disp["value"]),
                            str(disp["raw"]), disp["ts"], str(disp["count"]),
                            disp["src"]]
                    for col, v in enumerate(vals):
                        it = QtWidgets.QTableWidgetItem(v)
                        it.setBackground(QtGui.QColor(bg))
                        it.setForeground(QtGui.QColor(fg))
                        if col != 1:
                            it.setTextAlignment(
                                QtCore.Qt.AlignmentFlag.AlignCenter)
                        t.setItem(row, col, it)
                    btn = QtWidgets.QToolButton()
                    btn.setText("▶" if fz is not None else "||")
                    btn.setToolTip("Возобновить обновление параметра"
                                   if fz is not None
                                   else "Пауза: параметр перестанет обновляться")
                    btn.clicked.connect(
                        lambda _checked=False, k=key: self._toggle_reg_freeze(k))
                    t.setCellWidget(row, len(XYE_REG_COLUMNS) - 1, btn)
                sb.setValue(min(pos, sb.maximum()))
            else:                                # те же строки - обновляем на месте
                for row, r in enumerate(rows):
                    key = (r["id"], r["param"])
                    fz = self._frozen.get(key)
                    disp = dict(fz) if fz else r
                    style = "frozen" if fz is not None else (
                        "fresh" if time.monotonic() - r["updated"]
                        < REG_FRESH_SEC else "norm")
                    colorize = self._reg_style.get(key) != style
                    if colorize:
                        self._reg_style[key] = style
                    bg, fg = {"frozen": ("#eceff1", "#78909c"),
                              "fresh": ("#fff9c4", "#1e2227"),
                              "norm": ("#ffffff", "#1e2227")}[style]
                    vals = [str(disp["id"]), disp["param"], str(disp["value"]),
                            str(disp["raw"]), disp["ts"], str(disp["count"]),
                            disp["src"]]
                    for col, v in enumerate(vals):
                        it = t.item(row, col)
                        if it is None:
                            continue
                        if it.text() != v:
                            it.setText(v)
                        if colorize:
                            it.setBackground(QtGui.QColor(bg))
                            it.setForeground(QtGui.QColor(fg))
                    btn = t.cellWidget(row, len(XYE_REG_COLUMNS) - 1)
                    if btn is not None:
                        new_txt = "▶" if fz is not None else "||"
                        if btn.text() != new_txt:
                            btn.setText(new_txt)
                            btn.setToolTip("Возобновить обновление параметра"
                                           if fz is not None
                                           else "Пауза: параметр перестанет "
                                                "обновляться")
            self.lbl_regs.setText(f"параметров: {len(rows)}")

        def _export_regs_csv(self, path=None):
            if path is None:
                path, _ = QtWidgets.QFileDialog.getSaveFileName(
                    self, "Экспорт регистров CSV" if not self._is_xye()
                    else "Экспорт параметров XYE CSV",
                    "modbus_registers.csv" if not self._is_xye()
                    else "xye_parameters.csv", "CSV (*.csv)")
            if not path:
                return
            if self._is_xye():
                rows = self._regs_filtered()
                with open(path, "w", encoding="utf-8-sig", newline="") as f:
                    w = csv.writer(f, delimiter=";")
                    w.writerow(["id", "параметр", "значение", "raw",
                                "обновлений", "источник", "обновлён"])
                    for r in rows:
                        w.writerow([r["id"], r["param"], r["value"], r["raw"],
                                    r["count"], r["src"], r["ts"]])
                self.set_status(f"Экспортировано {len(rows)} параметров: {path}")
                return
            rows = self._regs_filtered()
            signed = self.chk_signed.isChecked()
            with open(path, "w", encoding="utf-8-sig", newline="") as f:
                w = csv.writer(f, delimiter=";")
                w.writerow(["slave", "область", "адрес", "plc_адрес", "значение",
                            "hex", "двоичное", "обновлений", "источник", "обновлён"])
                for r in rows:
                    val = r["value"]
                    val_s = s16(val) if (r["area"] in ("hr", "ir") and signed) else val
                    bin_s = (f"{val:016b}" if r["area"] in ("hr", "ir") else str(val))
                    w.writerow([r["slave"], AREA_NAME[r["area"]], r["addr"],
                                PLC_BASE[r["area"]] + r["addr"], val_s,
                                f"0x{val:04X}", bin_s, r["count"], r["src"], r["ts"]])
            self.set_status(f"Экспортировано {len(rows)} регистров: {path}")

        # ---------- статистика ----------

        def _update_stats(self):
            total = req = resp = unpaired = crc = 0
            slaves = funcs = ""
            sn = self.sn
            if sn is not None:
                total = sn.stats.get("frames", 0)
                req = sn.stats.get("ЗАПРОС", 0) + sn.stats.get("ЗАПРОС (ШИР)", 0)
                resp = sn.stats.get("ОТВЕТ", 0) + sn.stats.get("ОТВЕТ?", 0)
                unpaired = sn.stats.get("КАДР ?", 0)
                crc = sn.crc_errors
                slaves = ", ".join(f"{a}: {n}" for a, n in sn.slaves.most_common(10))
                funcs = ", ".join(f"0x{fc:02X}: {n}" for fc, n in sn.funcs.most_common(10))
            self.lbl_total.setText(str(total))
            self.lbl_req.setText(str(req))
            self.lbl_resp.setText(str(resp))
            self.lbl_unp.setText(str(unpaired))
            self.lbl_crc.setText(str(crc))
            self.lbl_slaves.setText("По ведомым: " + (slaves or "—"))
            self.lbl_funcs.setText("По функциям: " + (funcs or "—"))
            self._refresh_task_stats()

        # ---------- экспорт ----------

        def _filtered(self):
            return [r for r in self.records if self._match(r)]

        def _export_csv(self, path=None):
            if path is None:
                path, _ = QtWidgets.QFileDialog.getSaveFileName(
                    self, "Экспорт CSV", "modbus_log.csv", "CSV (*.csv)")
            if not path:
                return
            recs = self._filtered()
            with open(path, "w", encoding="utf-8-sig", newline="") as f:
                w = csv.writer(f, delimiter=";")
                w.writerow(["время", "направление", "slave", "функция",
                            "имя", "детали", "байт", "crc_ok", "hex"])
                for r in recs:
                    w.writerow([r["ts"], DIR_TAG.get(r["dir"], r["dir"]).strip(),
                                r["addr"], f"0x{r['fc']:02X}", r["name"],
                                r["detail"], r["n"], r["crc_ok"], r["hex"]])
            self.set_status(f"Экспортировано {len(recs)} кадров: {path}")

        def _export_txt(self, path=None):
            if path is None:
                path, _ = QtWidgets.QFileDialog.getSaveFileName(
                    self, "Экспорт TXT", "modbus_log.txt", "Text (*.txt)")
            if not path:
                return
            recs = self._filtered()
            with open(path, "w", encoding="utf-8") as f:
                for r in recs:
                    tag = DIR_TAG.get(r["dir"], r["dir"]).strip()
                    line1 = (f"{r['ts']}  {tag}  slave {r['addr']}  "
                             f"FC {r['fc']:02X} {r['name']}")
                    if r["detail"]:
                        line1 += f"  |  {r['detail']}"
                    f.write(line1 + "\n")
                    f.write(f"{'':<{len(r['ts'])}}  {r['n']:>3} б: {r['hex']}  "
                            f"CRC {'ok' if r['crc_ok'] else 'ОШИБКА!'}\n")
            self.set_status(f"Экспортировано {len(recs)} кадров: {path}")

    class EmuBridge(QtCore.QObject):
        log = QtCore.Signal(str)
        stopped = QtCore.Signal(str)

    class XyeEmuDialog(QtWidgets.QDialog):
        """Эмулятор устройства XYE - адаптация Erlang-эмулятора vl4d/xye.
        Открывает СВОЙ порт (нужен отдельный адаптер/pty) и отвечает на
        опрос 0xC0 и команды 0xC3/0xCC/0xCD как реальный внутренний блок.
        Состояние можно менять на ходу (аналог xye:t1(40) в Erlang)."""

        def __init__(self):
            super().__init__(None)
            self.setWindowTitle("XYE эмулятор устройства (Midea)")
            self.resize(760, 620)
            self.sn = None
            self.emu = None
            self.thread = None
            self.bridge = EmuBridge()
            self.bridge.log.connect(self._append_log)
            self.bridge.stopped.connect(self._on_stopped)
            self._build_ui()
            self._refresh_ports()

        def _build_ui(self):
            root = QtWidgets.QVBoxLayout(self)
            root.setSpacing(6)
            top = QtWidgets.QHBoxLayout()
            top.addWidget(QtWidgets.QLabel("Порт:"))
            self.cb_port = QtWidgets.QComboBox()
            self.cb_port.setMinimumWidth(190)
            top.addWidget(self.cb_port)
            b_ref = QtWidgets.QPushButton("Обновить")
            b_ref.clicked.connect(self._refresh_ports)
            top.addWidget(b_ref)
            top.addSpacing(8)
            top.addWidget(QtWidgets.QLabel("ID первого:"))
            self.spin_id = QtWidgets.QSpinBox()
            self.spin_id.setRange(0, XYE_MAX_IDS)
            self.spin_id.setValue(2)
            self.spin_id.setToolTip("id эмулируемого устройства (0..0x3F)")
            top.addWidget(self.spin_id)
            top.addWidget(QtWidgets.QLabel("Кол-во:"))
            self.spin_qty = QtWidgets.QSpinBox()
            self.spin_qty.setRange(1, 16)
            self.spin_qty.setValue(1)
            self.spin_qty.setToolTip("Сколько подряд идущих id эмулировать "
                                     "(id, id+1, ...)")
            top.addWidget(self.spin_qty)
            self.b_start = QtWidgets.QPushButton("▶  Старт")
            self.b_stop = QtWidgets.QPushButton("■  Стоп")
            self.b_stop.setEnabled(False)
            self.b_start.clicked.connect(self.start_emu)
            self.b_stop.clicked.connect(self.stop_emu)
            top.addWidget(self.b_start)
            top.addWidget(self.b_stop)
            top.addStretch(1)
            root.addLayout(top)

            self.lbl_state = QtWidgets.QLabel("Остановлен")
            f = self.lbl_state.font()
            f.setBold(True)
            self.lbl_state.setFont(f)
            root.addWidget(self.lbl_state)

            gs = QtWidgets.QGroupBox("Состояние устройств (меняется на ходу, "
                                     "применяется ко всем эмулируемым id)")
            grid = QtWidgets.QGridLayout(gs)
            grid.setVerticalSpacing(4)
            self.cb_oper = QtWidgets.QComboBox()
            for code, txt in ((0x00, "выкл"), (0x80, "авто"), (0x88, "охлаждение"),
                              (0x82, "осушение"), (0x84, "нагрев"),
                              (0x81, "вентиляция")):
                self.cb_oper.addItem(txt, code)
            self.cb_oper.setCurrentIndex(2)
            self.cb_fan = QtWidgets.QComboBox()
            for code, txt in ((0x80, "авто"), (0x01, "высокий"),
                              (0x02, "средний"), (0x04, "низкий")):
                self.cb_fan.addItem(txt, code)
            self.spin_temp = QtWidgets.QSpinBox()
            self.spin_temp.setRange(16, 32)
            self.spin_temp.setValue(20)
            self.spin_temp.setSuffix(" °C")
            self.cb_flags = QtWidgets.QComboBox()
            for code, txt in ((0x00, "норм"), (0x01, "ECO (сон)"),
                              (0x02, "turbo"), (0x04, "swing")):
                self.cb_flags.addItem(txt, code)

            def raw_spin(value, tip):
                sp = QtWidgets.QSpinBox()
                sp.setRange(0, 255)
                sp.setValue(value)
                sp.setToolTip(tip)
                return sp

            self.spin_t1 = raw_spin(0x5F, "raw: °C = (x-40)/2, 40..238")
            self.spin_t2a = raw_spin(0x4C, "raw: °C = (x-40)/2")
            self.spin_t2b = raw_spin(0xFF, "raw: 0xFF - нет данных")
            self.spin_t3 = raw_spin(0x64, "raw: °C = (x-40)/2")
            self.spin_current = raw_spin(0xFF, "ток, А (0xFF - нет данных)")
            self.spin_err = QtWidgets.QSpinBox()
            self.spin_err.setRange(0, 65535)
            self.spin_err.setToolTip("битовая маска ошибок (каждый бит = E<позиция>)")
            self.spin_protect = QtWidgets.QSpinBox()
            self.spin_protect.setRange(0, 65535)
            self.spin_protect.setToolTip("битовая маска защит (каждый бит = P<позиция>)")
            self.chk_pump = QtWidgets.QCheckBox("Водяной насос")
            self.chk_lock = QtWidgets.QCheckBox("Замок пульта")
            rows = [("Режим", self.cb_oper), ("Вентилятор", self.cb_fan),
                    ("Уставка", self.spin_temp), ("T1 (raw)", self.spin_t1),
                    ("T2A (raw)", self.spin_t2a), ("T2B (raw)", self.spin_t2b),
                    ("T3 (raw)", self.spin_t3), ("Ток (raw)", self.spin_current),
                    ("Флаги", self.cb_flags), ("Ошибки (маска)", self.spin_err),
                    ("Защиты (маска)", self.spin_protect)]
            for i, (name, w) in enumerate(rows):
                grid.addWidget(QtWidgets.QLabel(name), i // 2, (i % 2) * 2)
                grid.addWidget(w, i // 2, (i % 2) * 2 + 1)
            r = (len(rows) + 1) // 2
            grid.addWidget(self.chk_pump, r, 0, 1, 2)
            grid.addWidget(self.chk_lock, r, 2, 1, 2)
            for w in (self.cb_oper, self.cb_fan, self.spin_temp, self.spin_t1,
                      self.spin_t2a, self.spin_t2b, self.spin_t3,
                      self.spin_current, self.cb_flags, self.spin_err,
                      self.spin_protect):
                w.setMinimumWidth(120)
            root.addWidget(gs)

            self.log = QtWidgets.QPlainTextEdit()
            self.log.setReadOnly(True)
            self.log.setFont(QtGui.QFont("Consolas"))
            self.log.setMaximumBlockCount(500)
            root.addWidget(self.log, 1)
            hint = QtWidgets.QLabel(
                "Эмулятор отвечает на опрос 0xC0 и команды 0xC3/0xCC/0xCD кадром "
                "статуса (32 байта),\nкак Erlang-эмулятор vl4d/xye. Порт эмулятора "
                "должен быть ОТДЕЛЬНЫМ (второй адаптер или pty-пара):\n"
                "мастер (этой программой или реальным CCM) - на одном порте, "
                "эмулятор - на другом.")
            hint.setWordWrap(True)
            root.addWidget(hint)

        def _refresh_ports(self):
            cur = self.cb_port.currentData()
            self.cb_port.clear()
            for p in list_ports.comports():
                self.cb_port.addItem(f"{p.device} — {p.description}", p.device)
            if cur is not None:
                i = self.cb_port.findData(cur)
                if i >= 0:
                    self.cb_port.setCurrentIndex(i)
            if self.cb_port.count() == 0:
                self.cb_port.addItem("порты не найдены", None)

        def _collect_state(self) -> dict:
            return {"oper": self.cb_oper.currentData(),
                    "fan": self.cb_fan.currentData(),
                    "temp": self.spin_temp.value(),
                    "t1": self.spin_t1.value(), "t2a": self.spin_t2a.value(),
                    "t2b": self.spin_t2b.value(), "t3": self.spin_t3.value(),
                    "current": self.spin_current.value(),
                    "mode": self.cb_flags.currentData(),
                    "err": self.spin_err.value(),
                    "protect": self.spin_protect.value(),
                    "water": 0x04 if self.chk_pump.isChecked() else 0x00,
                    "locked": self.chk_lock.isChecked()}

        def _push_state(self, *_):
            if self.emu is not None and self.emu.running:
                for k, v in self._collect_state().items():
                    self.emu.set_param(k, v)

        def _append_log(self, msg: str):
            self.log.appendPlainText(msg)

        def _on_stopped(self, msg: str):
            self.lbl_state.setText(msg)
            self.b_start.setEnabled(True)
            self.b_stop.setEnabled(False)

        def start_emu(self):
            port = self.cb_port.currentData()
            if not port:
                self.lbl_state.setText("Ошибка: порт не выбран")
                return
            args = argparse.Namespace(
                port=port, baud=XYE_BAUD, parity="N", stopbits=1, bytesize=8,
                gap=None, log=None, csv=None, raw=False, signed=False,
                no_colors=True, list=False, gui=False, proto="xye",
                xye_src=XYE_DEFAULT_SRC, unit_id="2", xye_emu=True)
            sn = XyeSniffer(args)
            sn.silent = True
            try:
                if not sn.open_port():
                    self.lbl_state.setText(f"Ошибка: не удалось открыть {port}")
                    return
            except Exception as e:
                self.lbl_state.setText(f"Ошибка порта: {e}")
                return
            first = self.spin_id.value()
            uids = [min(first + i, XYE_MAX_IDS)
                    for i in range(self.spin_qty.value())]
            emu = XyeEmulator(sn, unit_ids=uids, src=XYE_DEFAULT_SRC)
            emu.on_log = self.bridge.log.emit
            for k, v in self._collect_state().items():
                emu.set_param(k, v)
            self.sn = sn
            self.emu = emu
            self.b_start.setEnabled(False)
            self.b_stop.setEnabled(True)
            self.lbl_state.setText(
                f"Работаю: {port} @ 4800 8N1, id {', '.join(map(str, uids))}")
            self._append_log(f"Эмулятор запущен: {port}, id "
                             + ", ".join(map(str, uids)))

            def loop():
                try:
                    emu.run()
                except Exception as e:
                    self.bridge.log.emit(
                        f"Ошибка: {e.__class__.__name__}: {e}")
                finally:
                    if sn.ser is not None:
                        try:
                            sn.ser.close()
                        except Exception:
                            pass
                    sn.close_logs()
                    self.bridge.stopped.emit("Остановлен")

            self.thread = threading.Thread(target=loop, daemon=True)
            self.thread.start()
            # живая правка состояния из формы
            self.cb_oper.currentIndexChanged.connect(self._push_state)
            self.cb_fan.currentIndexChanged.connect(self._push_state)
            self.cb_flags.currentIndexChanged.connect(self._push_state)
            self.spin_temp.valueChanged.connect(self._push_state)
            self.spin_t1.valueChanged.connect(self._push_state)
            self.spin_t2a.valueChanged.connect(self._push_state)
            self.spin_t2b.valueChanged.connect(self._push_state)
            self.spin_t3.valueChanged.connect(self._push_state)
            self.spin_current.valueChanged.connect(self._push_state)
            self.spin_err.valueChanged.connect(self._push_state)
            self.spin_protect.valueChanged.connect(self._push_state)
            self.chk_pump.toggled.connect(self._push_state)
            self.chk_lock.toggled.connect(self._push_state)

        def stop_emu(self):
            if self.emu is not None:
                self.emu.running = False
                self.emu.sn.running = False
            if self.sn is not None:
                self.sn.running = False

        def closeEvent(self, event):
            self.stop_emu()
            event.accept()

    return Bridge, SnifferWindow


def _gui_fatal(msg: str) -> None:
    """Показать ошибку запуска GUI даже без консоли (ярлык -> pythonw.exe)."""
    try:
        if sys.stderr:
            sys.stderr.write(msg + "\n")
    except Exception:
        pass
    if os.name == "nt":
        try:
            import ctypes
            ctypes.windll.user32.MessageBoxW(None, msg,
                                             "Modbus Sniffer GUI - ошибка", 0x10)
        except Exception:
            pass


def launch_gui() -> int:
    # pythonw.exe: stdout/stderr равны None - перенаправляем в devnull,
    # чтобы случайный print в GUI-коде не уронил программу.
    if sys.stdout is None:
        sys.stdout = open(os.devnull, "w", encoding="utf-8")
    if sys.stderr is None:
        sys.stderr = open(os.devnull, "w", encoding="utf-8")
    try:
        from PySide6 import QtCore, QtGui, QtWidgets
    except ImportError:
        _gui_fatal(GUI_NOTE)
        return 3
    try:
        app = QtWidgets.QApplication(sys.argv)
        _apply_light_theme(app, QtGui)
        _Bridge, _SnifferWindow = _build_gui(QtCore, QtGui, QtWidgets)
        win = _SnifferWindow()
        win.show()
        return app.exec()
    except Exception:
        _gui_fatal(traceback.format_exc())
        return 1


if __name__ == "__main__":
    sys.exit(main())
