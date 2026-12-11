#!/usr/bin/env python3
"""
ftxcli – live status screen and keyboard control for the Yaesu FTX-1 through its CAT port.

Usage:
	ftxcli.py --port /dev/ttyUSB0                        full-screen monitor and control
	ftxcli.py --port /dev/ttyUSB0 freq 14.074 mode USB power 20
	ftxcli.py --port /dev/ttyUSB0 status
	ftxcli.py --port /dev/ttyUSB0 raw "FA;"
	ftxcli.py --list                                     list serial ports
	ftxcli.py --help                                     all options and commands

Protocol: every command, parameter format and value range is taken from Yaesu's
"FTX-1 Series CAT Operation Reference Manual" (2507-B); page numbers below refer to it.
Requirements: Python 3.13+, pyserial; curses (on Windows: windows-curses).

Change log:
	2026-12-09  Initial implementation: table-driven CAT layer, serial link with auto-reconnect,
	            curses status screen with meters, keyboard control, command-line mode.
	2026-12-09  Fix tuning down with Down/- (it stepped up); step logic moved to step_freq().
	2026-12-09  CAT trace: command and reply on one line with timestamp and description,
	            identical repeats folded; tx/rx counters removed from the header.
	2026-12-09  PTT mode: x enters, hold SPACE to transmit, ESC leaves; PTT cut above SWR 3:1,
	            keyboard watchdog; keyboard locked (except quit) while the radio's PTT is held.
	2026-12-09  Fix: SWR cut only worked once. PTT protection now also follows the radio's own
	            CAT TX report; a cut aborts the current transaction instead of sending TX0
	            out of band, and repeats TX0 until the radio reports TX off.
	2026-12-09  Fix: messages arriving in the same serial read after an awaited answer were
	            dropped (e.g. a TX read-back after a '?'); they now wait in an inbox.
	2026-12-09  Input line: band, mode and NR/NB level can be picked from presets with ←/→.
	2026-12-09  TX meters drop to zero right after TX ends; peak marker lingers 0.4 s only.
	2026-12-11  Mouse wheel no longer tunes by accident: --wheel off|tune|terminal (default off).
"""

import argparse
import collections
import dataclasses
import locale
import os
import re
import sys
import threading
import time
from typing import Callable

try:
	import serial
	import serial.tools.list_ports
except ImportError:
	sys.exit("ftxcli needs pyserial: pip install pyserial")

VERSION = "0.1.0"

# ---------------------------------------------------------------------------------------------
# Protocol constants (all from the CAT manual)
# ---------------------------------------------------------------------------------------------

DEFAULT_BAUD = 38400			# p.3: CAT-1 factory default rate
DEFAULT_STOPBITS = 2			# p.3: CAT-1/CAT-3 stop bit factory default is 2
BAUD_RATES = (4800, 9600, 19200, 38400, 115200)
FTX1_ID = "0840"			# p.17: ID answer, fixed
FREQ_MIN, FREQ_MAX = 30_000, 470_000_000	# p.16: FA/FB range in Hz

# p.5: command list – names are used to tell the user which command the radio refused
COMMAND_NAMES = {
	"AB": "MAIN→SUB copy", "AC": "antenna tuner", "AG": "AF gain", "AI": "auto information",
	"AM": "MAIN→memory", "AO": "AMC output level", "BA": "SUB→MAIN copy", "BC": "auto notch",
	"BD": "band down", "BI": "break-in", "BM": "SUB→memory", "BP": "manual notch",
	"BS": "band select", "BU": "band up", "CF": "clarifier", "CH": "channel up/down",
	"CN": "CTCSS/DCS number", "CO": "contour/APF", "CS": "CW spot", "CT": "SQL type",
	"DA": "dimmer", "DN": "mic down", "DT": "date and time", "EO": "encoder offset",
	"EX": "menu", "FA": "frequency MAIN", "FB": "frequency SUB", "FN": "fine tuning",
	"FR": "function RX", "FT": "function TX", "GP": "GP out", "GT": "AGC", "ID": "identification",
	"IF": "information MAIN", "IS": "IF shift", "KM": "keyer memory", "KP": "key pitch",
	"KR": "keyer", "KS": "key speed", "KY": "CW keying memory play", "LK": "lock",
	"LM": "load message", "MA": "memory→MAIN", "MB": "memory→SUB", "MC": "memory channel",
	"MD": "mode", "MG": "mic gain", "ML": "monitor level", "MR": "memory read",
	"MS": "meter switch", "MT": "memory tag", "MW": "memory write", "MX": "MOX",
	"MZ": "split memory", "NA": "narrow", "NL": "noise blanker level",
	"OI": "information SUB", "OS": "repeater offset", "PA": "preamp/IPO", "PB": "playback",
	"PC": "power control", "PL": "processor level", "PR": "speech processor",
	"PS": "power switch", "QI": "QMB store", "QR": "QMB recall", "RA": "attenuator",
	"RG": "RF gain", "RI": "radio information", "RL": "noise reduction", "RM": "read meter",
	"SC": "scan", "SD": "break-in delay", "SF": "FUNC knob", "SH": "width", "SM": "S meter",
	"SQ": "squelch", "SS": "spectrum scope", "ST": "split", "SV": "swap VFO", "TS": "TXW",
	"TX": "TX set (PTT)", "UP": "mic up", "VD": "VOX delay", "VE": "firmware version",
	"VG": "VOX gain", "VM": "VFO/memory", "VS": "VFO select", "VX": "VOX", "ZI": "zero in",
}

# p.18 (MD): mode codes; "G" and "J" are unused
MODES = {
	"1": "LSB", 
	"2": "USB", 
	"3": "CW-U", 
	"4": "FM", 
	"5": "AM", 
	"6": "RTTY-L", 
	"7": "CW-L",
	"8": "DATA-L", 
	"9": "RTTY-U", 
	"A": "DATA-FM", 
	"B": "FM-N", 
	"C": "DATA-U", 
	"D": "AM-N",
	"E": "PSK", 
	"F": "DATA-FM-N", 
	"H": "C4FM-DN", 
	"I": "C4FM-VW",
}

MODE_CODES = {name: code for code, name in MODES.items()}
# Order in which the modes are offered for selection with ←/→
MODE_CHOICES = [
	"LSB", "USB", "CW-U", "CW-L", "AM", "AM-N", "FM", "FM-N", "DATA-L", "DATA-U",
	"DATA-FM", "DATA-FM-N", "RTTY-L", "RTTY-U", "PSK", "C4FM-DN", "C4FM-VW"
]

# Convenience spellings for typed input (not from the manual, they map onto manual modes)
MODE_ALIASES = {
	"CW":    "CW-U", 
	"CWR":   "CW-L", 
	"RTTY":  "RTTY-L", 
	"RTTYR": "RTTY-U", 
	"DATA":  "DATA-U",
	"DIG":   "DATA-U", 
	"DATAR": "DATA-L", 
	"NFM":   "FM-N", 
	"C4FM":  "C4FM-DN", 
	"DN":    "C4FM-DN",
	"VW":    "C4FM-VW", 
	"AMN":   "AM-N", 
	"FMN":   "FM-N",
}

# p.7 (BS): band select codes, with the names typed and shown for them
BAND_SELECT = [
	("160m",   1.8), 
	( "80m",   3.5), 
	( "60m",   5.0), 
	( "40m",   7.0), 
	( "30m",  10.0), 
	( "20m",  14.0),
	( "17m",  18.0), 
	( "15m",  21.0), 
	( "12m",  24.5), 
	( "10m",  28.0), 
	(  "6m",  50.0),
	(  "4m",  70.0), 
	( "AIR", 118.0), 
	(  "2m", 144.0), 
	("70cm", 430.0),
]

# Band names for display, derived from the frequency (amateur band edges, all regions)
BAND_EDGES = [
	(  1_800_000,   2_000_000, "160m"), 
	(  3_500_000,   4_000_000,  "80m"), 
	(  5_250_000,   5_450_000,  "60m"),
	(  7_000_000,   7_300_000,  "40m"), 
	( 10_100_000,  10_150_000,  "30m"), 
	( 14_000_000,  14_350_000,  "20m"),
	( 18_068_000,  18_168_000,  "17m"), 
	( 21_000_000,  21_450_000,  "15m"),
	( 24_890_000,  24_990_000,  "12m"), 
	( 28_000_000,  29_700_000,  "10m"), 
	( 50_000_000,  54_000_000,   "6m"),
	( 69_900_000,  70_500_000,   "4m"), 
	(108_000_000, 137_000_000,  "AIR"),
	(144_000_000, 148_000_000,   "2m"), 
	(420_000_000, 450_000_000, "70cm"),
]

# p.24 (SH), table 5: width in Hz for P3 = 01..23; index 0 is the mode's default width
_WIDTH_SSB = [
	None, 300, 400, 600, 850, 1100, 1200, 1500, 1650, 1800, 1950, 2100, 2250, 2400,
	2450, 2500, 2600, 2700, 2800, 2900, 3000, 3200, 3500, 4000
]

_WIDTH_NARROW = [
	None, 50, 100, 150, 200, 250, 300, 350, 400, 450, 500, 600, 800, 1200, 1400,
	1700, 2000, 2400, 3000, 3200, 3500, 4000
]

_WIDTH_FIXED = {
	"AM":        6000, 
	"AM-N":      6000, 
	"FM-N":      9000, 
	"DATA-FM-N": 9000, 
	"FM":       16000,
	"DATA-FM":  16000
}

# p.17 (GT): AGC answer values (P3) and the values that can be set (P2)
AGC_STATES = ["OFF", "FAST", "MID", "SLOW", "AUTO-F", "AUTO-M", "AUTO-S"]
AGC_SET = {"OFF": 0, "FAST": 1, "MID": 2, "SLOW": 3, "AUTO": 4}

# p.21 (PA): P1 is the band group; HF/50 has IPO/AMP1/AMP2, VHF and UHF have off/on
PREAMP_NAMES = {0: ["IPO", "AMP1", "AMP2"], 1: ["off", "on"], 2: ["off", "on"]}

# p.21 (PC): P1 identifies the power amplifier; range of P2 in watts
POWER_HEADS = {"1": ("field", 5, 10), "2": ("SPA-1", 5, 100)}

# p.23 (RM): meter numbers
RM_METERS = {"1": "S", "2": "S-SUB", "3": "COMP", "4": "ALC", "5": "PO", "6": "SWR", "7": "IDD", "8": "VDD"}

# ---------------------------------------------------------------------------------------------
# Meter scaling. The manual only gives raw values 0-255. The conversions below are
# approximations (shown with "~" on screen) and should be calibrated against the radio.
# ---------------------------------------------------------------------------------------------

SWR_WARN, SWR_ALARM = 2.0, 3.0
# (raw, SWR) points; Yaesu-style SWR curve – UNVERIFIED for the FTX-1
SWR_TABLE = [(0, 1.0), (26, 1.2), (52, 1.5), (89, 2.0), (126, 3.0), (173, 4.0), (236, 5.0), (255, 9.9)]
S9_RAW = 130				# raw value assumed for S9 (S0 = 0, S9+60 dB = 255) – UNVERIFIED
VDD_VOLTS_PER_COUNT = 13.8 / 210	# one sample: RM8 answered 210 on a 13.8 V supply – UNVERIFIED


def interpolate(table: list[tuple[float, float]], x: float) -> float:
	# Linear interpolation in a sorted (x, y) table.
	# In: table of points, x value.  Out: interpolated y, clamped to the table ends.
	if x <= table[0][0]:
		return table[0][1]
	for (x0, y0), (x1, y1) in zip(table, table[1:]):
		if x <= x1:
			return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
	return table[-1][1]


def meter_text(name: str, raw: int) -> str:
	# Convert a raw meter value to a readable (approximate) value.
	# In: meter name (S, PO, SWR, ...), raw 0-255.  Out: short text such as "~S7" or "~1.3:1".
	if name in ("S", "S-SUB"):
		if raw <= S9_RAW:
			return f"~S{round(raw * 9 / S9_RAW)}"
		return f"~S9+{round((raw - S9_RAW) * 60 / (255 - S9_RAW))}"
	if name == "SWR":
		return f"~{interpolate(SWR_TABLE, raw):.1f}:1"
	if name == "VDD":
		return f"~{raw * VDD_VOLTS_PER_COUNT:.1f} V"
	return f"{raw * 100 // 255}%"


def meter_level(name: str, raw: int) -> int:
	# Classify a meter reading for colouring.
	# In: meter name, raw value.  Out: 0 = normal, 1 = warning, 2 = alarm.
	if name in ("S", "S-SUB"):
		return 0
	if name == "SWR":
		swr = interpolate(SWR_TABLE, raw)
		return 2 if swr >= SWR_ALARM else 1 if swr >= SWR_WARN else 0
	if name == "VDD":
		volts = raw * VDD_VOLTS_PER_COUNT
		return 0 if 11.5 <= volts <= 15.5 else 1
	return 2 if raw >= 0.85 * 255 else 1 if raw >= 0.6 * 255 else 0


# ---------------------------------------------------------------------------------------------
# Small formatting / parsing helpers
# ---------------------------------------------------------------------------------------------

def band_name(hz: int | None) -> str:
	# Name of the amateur band containing a frequency.
	# In: frequency in Hz or None.  Out: band name such as "20m", "GEN" outside bands, "" if None.
	if hz is None:
		return ""
	for lo, hi, name in BAND_EDGES:
		if lo <= hz <= hi:
			return name
	return "GEN"


def preamp_group(hz: int | None) -> int:
	# Band group used by the PA command (p.21) for a frequency.
	# In: frequency in Hz.  Out: 0 = HF/50 MHz, 1 = VHF, 2 = UHF.
	if hz is None or hz < 100_000_000:
		return 0
	return 1 if hz < 300_000_000 else 2


def width_hz(mode: str | None, index: int | None) -> str:
	# Readable filter width for a mode and SH width index (table 5, p.24).
	# In: mode name, SH P3 value.  Out: text such as "2400 Hz", "default" or "".
	if mode is None or index is None:
		return ""
	if mode in _WIDTH_FIXED:
		return f"{_WIDTH_FIXED[mode]} Hz"
	table = _WIDTH_SSB if mode in ("LSB", "USB") else _WIDTH_NARROW
	if index == 0:
		return "default"
	return f"{table[index]} Hz" if index < len(table) else f"#{index}"


def fmt_mhz(hz: int | None) -> str:
	# Format a frequency as MHz with 6 decimals.  In: Hz.  Out: e.g. "14.074000" or "–".
	return "–" if hz is None else f"{hz / 1e6:.6f}"


def fmt_step(hz: int) -> str:
	# Format a tuning step.  In: step in Hz.  Out: e.g. "100 Hz", "2.5 kHz", "1 MHz".
	if hz >= 1_000_000:
		return f"{hz / 1e6:g} MHz"
	if hz >= 1000:
		return f"{hz / 1e3:g} kHz"
	return f"{hz} Hz"


def step_freq(hz: int, step: int, direction: int) -> int:
	# Move a frequency to the next point of the step grid, e.g. 7074300 +1 kHz -> 7075000,
	# 7074300 -1 kHz -> 7074000. An on-grid frequency moves by one full step.
	# In: frequency in Hz, step in Hz, +1 (up) or -1 (down).  Out: new frequency, clamped to range.
	if direction > 0:
		new = (hz // step + 1) * step
	else:
		new = (-(-hz // step) - 1) * step	# ceil(hz / step) - 1 steps
	return max(FREQ_MIN, min(FREQ_MAX, new))


def parse_freq(text: str) -> int:
	# Parse a typed frequency.
	# In: text like "14.074", "7074k", "7074.5 kHz", "145.5m", "14074000".  Out: Hz.
	# Without a unit: a value with a decimal point or below 1000 is MHz, below 1e6 kHz, else Hz.
	t = text.strip().lower().replace(",", ".").replace(" ", "")
	m = re.fullmatch(r"(\d+(?:\.\d*)?|\.\d+)(mhz|m|khz|k|hz)?", t)
	if not m:
		raise ValueError(f"not a frequency: {text!r}")
	value, unit = float(m.group(1)), m.group(2)
	if unit in ("mhz", "m"):
		hz = value * 1e6
	elif unit in ("khz", "k"):
		hz = value * 1e3
	elif unit == "hz":
		hz = value
	elif "." in m.group(1) or value < 1000:
		hz = value * 1e6
	elif value < 1_000_000:
		hz = value * 1e3
	else:
		hz = value
	hz = round(hz)
	if not FREQ_MIN <= hz <= FREQ_MAX:
		raise ValueError(f"{hz / 1e6:.6f} MHz is outside {FREQ_MIN / 1e6:g}–{FREQ_MAX / 1e6:g} MHz")
	return hz


def parse_mode(text: str) -> str:
	# Parse a typed mode name.  In: text such as "usb", "cw", "data-u".  Out: manual mode name.
	t = text.strip().upper().replace("_", "-")
	t = MODE_ALIASES.get(t.replace("-", ""), MODE_ALIASES.get(t, t))
	if t not in MODE_CODES:
		raise ValueError(f"unknown mode {text!r}; one of: {' '.join(MODE_CODES)}")
	return t


def parse_band(text: str) -> int:
	# Parse a typed band.  In: "20", "20m", "2m", "70cm", "air", "14" (MHz).  Out: BS code 0-14.
	t = text.strip().lower()
	for code, (name, mhz) in enumerate(BAND_SELECT):
		if t in (name.lower(), name.lower().rstrip("m")) or t == f"{mhz:g}":
			return code
	raise ValueError(f"unknown band {text!r}; one of: {' '.join(n for n, _ in BAND_SELECT)}")


def parse_onoff(text: str) -> bool:
	# Parse on/off input.  In: "on", "1", "off", "0", ...  Out: bool.
	t = text.strip().lower()
	if t in ("on", "1", "yes", "y", "true"):
		return True
	if t in ("off", "0", "no", "n", "false"):
		return False
	raise ValueError(f"expected on or off, got {text!r}")


# ---------------------------------------------------------------------------------------------
# CAT decoders: one function per answer, table-driven by the two-letter command.
# Each takes the parameter text (after the command letters, without ';') and returns a dict
# of state updates. Keys starting with "meter:" are meter readings. Bad input raises ValueError.
# ---------------------------------------------------------------------------------------------

def _num(text: str, n: int) -> int:
	# Parse exactly n decimal digits.  In: text, digit count.  Out: int; ValueError otherwise.
	if len(text) != n or not text.isdigit():
		raise ValueError(f"expected {n} digits, got {text!r}")
	return int(text)


def _side(ch: str) -> str:
	# Map a MAIN/SUB parameter digit to the state key suffix.  In: "0"/"1".  Out: "a"/"b".
	if ch == "0":
		return "a"
	if ch == "1":
		return "b"
	raise ValueError(f"bad side {ch!r}")


def _flag(ch: str) -> bool:
	# Parse a 0/1 parameter.  In: "0"/"1".  Out: bool.
	if ch not in ("0", "1"):
		raise ValueError(f"expected 0/1, got {ch!r}")
	return ch == "1"


def _len(p: str, n: int) -> str:
	# Check the parameter length.  In: parameter text, expected length.  Out: the text.
	if len(p) != n:
		raise ValueError(f"expected {n} parameter characters, got {len(p)}")
	return p


def dec_freq(key: str) -> Callable[[str], dict]:
	# Build the decoder for FA/FB (p.16): P1 = 9-digit frequency in Hz.
	return lambda p: {key: _num(p, 9)}


def dec_md(p: str) -> dict:
	# MD (p.18): P1 side, P2 mode code.
	_len(p, 2)
	if p[1] not in MODES:
		raise ValueError(f"unknown mode code {p[1]!r}")
	return {f"mode_{_side(p[0])}": MODES[p[1]]}


def dec_sh(p: str) -> dict:
	# SH (p.24): P1 side, P2 fixed 0, P3 width index 00-23.
	_len(p, 4)
	return {f"width_{_side(p[0])}": _num(p[2:], 2)}


def dec_na(p: str) -> dict:
	# NA (p.20): P1 side, P2 narrow off/on.
	_len(p, 2)
	return {f"narrow_{_side(p[0])}": _flag(p[1])}


def dec_gt(p: str) -> dict:
	# GT (p.17): P1 side, P3 AGC state 0-6.
	_len(p, 2)
	return {f"agc_{_side(p[0])}": AGC_STATES[_num(p[1], 1)]}


def dec_pa(p: str) -> dict:
	# PA (p.21): P1 band group 0-2, P2 preamp setting.
	_len(p, 2)
	group, value = _num(p[0], 1), _num(p[1], 1)
	if group > 2 or value >= len(PREAMP_NAMES[group]):
		raise ValueError("preamp value out of range")
	return {f"preamp_{group}": value}


def dec_ra(p: str) -> dict:
	# RA (p.22): P1 fixed 0, P2 attenuator off/on.
	_len(p, 2)
	return {"att": _flag(p[1])}


def dec_rl(p: str) -> dict:
	# RL (p.23): P1 side, P2 DNR level 00 (off) - 10.
	_len(p, 3)
	return {f"nr_{_side(p[0])}": _num(p[1:], 2)}


def dec_nl(p: str) -> dict:
	# NL (p.21): P1 side, P2 noise blanker level 000 (off) - 010.
	_len(p, 4)
	return {f"nb_{_side(p[0])}": _num(p[1:], 3)}


def dec_bc(p: str) -> dict:
	# BC (p.7): P1 side, P2 auto notch (DNF) off/on.
	_len(p, 2)
	return {f"dnf_{_side(p[0])}": _flag(p[1])}


def dec_flag(key: str) -> Callable[[str], dict]:
	# Build a decoder for one-digit 0/1 answers such as LK, ST, AI (pp.6-25).
	return lambda p: {key: _flag(_len(p, 1))}


def dec_side_select(key: str) -> Callable[[str], dict]:
	# Build a decoder for FT/VS (pp.16, 26): P1 0 = MAIN, 1 = SUB.
	return lambda p: {key: _num(_len(p, 1), 1)}


def dec_pc(p: str) -> dict:
	# PC (p.21): P1 1 = field head, 2 = SPA-1; P2 power in W (3 digits).
	if len(p) < 2 or p[0] not in POWER_HEADS:
		raise ValueError("bad power answer")
	return {"power_head": p[0], "power_w": float(p[1:])}


def dec_ac(p: str) -> dict:
	# AC (p.6): P1 tuner type, P2 tuner/ATAS, P3 0 off, 1 on, 3 tuning (ATAS: other meanings).
	_len(p, 3)
	return {"tuner_p1": p[0], "tuner_p2": p[1], "tuner": _num(p[2], 1)}


def dec_tx(p: str) -> dict:
	# TX (p.25): 0 = no TX, 1 = CAT TX on, 2 = radio TX on.
	value = _num(_len(p, 1), 1)
	if value > 2:
		raise ValueError("bad TX value")
	return {"tx_set": value}


def dec_ri(p: str) -> dict:
	# RI (p.22): P1 fixed, P2 hi-SWR, P3 rec/play, P4 RX/TX/inhibit, P5 fixed,
	# P6 tuner tuning, P7 scan, P8 squelch open (busy).
	_len(p, 8)
	return {
		"hi_swr": _flag(p[1]), "recplay": _num(p[2], 1), "txrx": _num(p[3], 1),
		"tuning": _flag(p[5]), "scan": _num(p[6], 1), "busy": _flag(p[7]),
	}


def dec_sm(p: str) -> dict:
	# SM (p.24): P1 side, P2 S meter 000-255.
	_len(p, 4)
	return {"meter:S" if p[0] == "0" else "meter:S-SUB": _num(p[1:], 3)}


def dec_rm(p: str) -> dict:
	# RM (p.23): P1 meter 1-8, P2 value 000-255, P3 000 (fixed).
	_len(p, 7)
	if p[0] not in RM_METERS:
		raise ValueError(f"meter {p[0]!r} not decoded")
	return {f"meter:{RM_METERS[p[0]]}": _num(p[1:4], 3)}


def dec_info(suffix: str) -> Callable[[str], dict]:
	# Build the decoder for IF/OI (pp.17, 21): memory channel, frequency, clarifier, mode, ...
	def decode(p: str) -> dict:
		_len(p, 27)
		if p[14] not in "+-" or p[21] not in MODES:
			raise ValueError("bad information answer")
		return {
			f"channel_{suffix}": p[0:5], f"freq_{suffix}": _num(p[5:14], 9),
			f"clar_{suffix}": int(p[14:19]), f"rxclar_{suffix}": _flag(p[19]),
			f"txclar_{suffix}": _flag(p[20]), f"mode_{suffix}": MODES[p[21]],
			f"memmode_{suffix}": _num(p[22], 1),
		}
	return decode


def dec_ve(p: str) -> dict:
	# VE (p.26): P1 CPU number, P2 version ("XX-XX" BCD; length taken as sent).
	if len(p) < 2:
		raise ValueError("bad version answer")
	return {f"fw_{p[0]}": p[1:]}


DECODERS: dict[str, Callable[[str], dict]] = {
	"FA": dec_freq("freq_a"), "FB": dec_freq("freq_b"), "MD": dec_md, "SH": dec_sh,
	"NA": dec_na, "GT": dec_gt, "PA": dec_pa, "RA": dec_ra, "RL": dec_rl, "NL": dec_nl,
	"BC": dec_bc, "LK": dec_flag("lock"), "ST": dec_flag("split"), "AI": dec_flag("ai"),
	"FT": dec_side_select("tx_side"), "VS": dec_side_select("vfo_side"), "PC": dec_pc,
	"AC": dec_ac, "TX": dec_tx, "RI": dec_ri, "SM": dec_sm, "RM": dec_rm,
	"IF": dec_info("a"), "OI": dec_info("b"), "VE": dec_ve, "ID": lambda p: {"id": _len(p, 4)},
}


def decode(msg: str) -> dict:
	# Decode one answer from the radio.
	# In: message without ';'.  Out: dict of state updates (empty for commands not decoded).
	fn = DECODERS.get(msg[:2].upper())
	return fn(msg[2:]) if fn else {}


def side_letter(side: int) -> str:
	# Display letter of a VFO side.  In: 0/1.  Out: "A"/"B".
	return "AB"[side]


def _value_text(key: str, value, updates: dict) -> str | None:
	# Readable text for one decoded value.
	# In: state key, value, all updates of the message.  Out: text, or None to leave it out.
	base = key[:-2] if key.endswith(("_a", "_b")) else key
	if base == "freq":
		return f"{fmt_mhz(value)} MHz"
	if key.startswith("preamp_"):
		return PREAMP_NAMES[int(key[-1])][value]
	if key in ("power_head", "tuner_p1", "tuner_p2"):
		return None
	if key == "power_w":
		return f"{value:g} W ({POWER_HEADS[updates['power_head']][0]})"
	if key == "tuner":
		return {0: "off", 1: "on", 3: "tuning / tune start"}.get(value, str(value))
	if key == "tx_set":
		return ["off", "CAT TX on", "radio TX on"][value]
	if base in ("nr", "nb"):
		return "off" if value == 0 else f"level {value}"
	if base == "width":
		return "default" if value == 0 else f"index {value}"
	if key in ("vfo_side", "tx_side"):
		return "AB"[value]
	if isinstance(value, bool):
		return "on" if value else "off"
	return str(value)


def describe(msg: str) -> str:
	# Short readable meaning of a CAT answer or set command, for the trace.
	# In: message with or without ';'.  Out: text such as "frequency MAIN: 14.074000 MHz".
	msg = msg.rstrip(";")
	code = msg[:2].upper()
	name = COMMAND_NAMES.get(code, "unknown command")
	if code == "BS" and re.fullmatch(r"[01]\d\d", msg[2:]) and int(msg[3:]) < len(BAND_SELECT):
		return f"{name} {side_letter(int(msg[2]))}: {BAND_SELECT[int(msg[3:])][0]}"
	try:
		upd = decode(msg)
	except (ValueError, IndexError, KeyError):
		return name
	if not upd:
		return name
	first, value = next(iter(upd.items()))
	if first.startswith("meter:"):
		return f"{first[6:]} meter: {value} = {meter_text(first[6:], value)}"
	if code == "RI":
		state = ["RX", "TX", "TX inhibit"][upd["txrx"]] if upd["txrx"] < 3 else "?"
		flags = [n for n, k in (("hi-SWR", "hi_swr"), ("tuning", "tuning"), ("busy", "busy"),
			("scan", "scan")) if upd[k]]
		return f"{name}: {', '.join([state] + flags)}"
	if code in ("IF", "OI"):
		s = "a" if code == "IF" else "b"
		return (f"{name}: {fmt_mhz(upd[f'freq_{s}'])} MHz {upd[f'mode_{s}']}, "
			f"clar {upd[f'clar_{s}']:+d} Hz")
	side = f" {first[-1].upper()}" if code not in ("FA", "FB") and first.endswith(("_a", "_b")) else ""
	parts = [t for t in (_value_text(k, v, upd) for k, v in upd.items()) if t]
	return f"{name}{side}: {', '.join(parts)}"


# ---------------------------------------------------------------------------------------------
# Requests: what the user asks the radio to do. Builders validate against the manual's ranges.
# ---------------------------------------------------------------------------------------------

@dataclasses.dataclass
class Request:
	cmd: str				# CAT set command including ';'
	sync: str | None = None			# read command whose answer confirms the set (or None)
	label: str = ""				# readable description for status messages
	key: str | None = None			# requests with the same key replace each other in the queue
	refresh: tuple = ()			# poll prefixes to re-read soon after
	raw: bool = False			# raw command: collect and return all replies
	done: threading.Event | None = None	# set when executed (for synchronous callers)
	ok: bool | None = None			# result: True, False (refused), None (no answer)
	replies: list = dataclasses.field(default_factory=list)	# raw mode replies


def req_freq(side: int, hz: int) -> Request:
	# Set the frequency of VFO A (MAIN) or B (SUB) – FA/FB, p.16.
	if not FREQ_MIN <= hz <= FREQ_MAX:
		raise ValueError("frequency out of range")
	c = "FA" if side == 0 else "FB"
	return Request(f"{c}{hz:09d};", f"{c};", f"VFO {side_letter(side)} {fmt_mhz(hz)} MHz", key=c,
		refresh=("PA",))


def req_mode(side: int, mode: str) -> Request:
	# Set the mode of a side – MD, p.18.
	return Request(f"MD{side}{MODE_CODES[mode]};", f"MD{side};", f"mode {side_letter(side)} {mode}",
		refresh=(f"SH{side}", f"NA{side}", "IF"))


def req_band(side: int, code: int) -> Request:
	# Select a band directly – BS, p.7.
	c = "FA" if side == 0 else "FB"
	return Request(f"BS{side}{code:02d};", f"{c};", f"band {BAND_SELECT[code][0]}",
		refresh=(f"MD{side}", f"SH{side}", "PA", "IF"))


def req_band_step(side: int, up: bool) -> Request:
	# Band up or down – BU/BD, p.7.
	c = "FA" if side == 0 else "FB"
	return Request(f"{'BU' if up else 'BD'}{side};", f"{c};", "band up" if up else "band down",
		refresh=(f"MD{side}", f"SH{side}", "PA", "IF"))


def req_power(head: str, watts: int) -> Request:
	# Set the RF power – PC, p.21; the range depends on the power amplifier reported by the radio.
	name, lo, hi = POWER_HEADS[head]
	if not lo <= watts <= hi:
		raise ValueError(f"power for {name} must be {lo}–{hi} W")
	return Request(f"PC{head}{watts:03d};", "PC;", f"power {watts} W")


def req_simple(cmd: str, sync: str | None, label: str, refresh: tuple = ()) -> Request:
	# Build a request for a fixed command (SV, AB, BA, ST, VS, ...).
	return Request(cmd, sync, label, refresh=refresh)


def req_tuner(p1: str, p2: str, action: int) -> Request:
	# Tuner control – AC, p.6. action 0 = off, 1 = on, 3 = start tuning.
	label = {0: "tuner off", 1: "tuner on", 3: "tune start"}[action]
	return Request(f"AC{p1}{p2}{action};", "AC;", label, refresh=("RI",))


def req_ptt(on: bool) -> Request:
	# CAT PTT – TX, p.25: 1 = CAT TX on, 0 = off.
	return Request(f"TX{1 if on else 0};", "TX;", "PTT on" if on else "PTT off", refresh=("RI",))


def req_raw(cmd: str) -> Request:
	# Send any CAT command and collect its replies.
	cmd = cmd.strip()
	if not cmd.endswith(";"):
		cmd += ";"
	if not re.fullmatch(r"[A-Za-z]{2}[ -:<-~]*;", cmd):
		raise ValueError("a CAT command is two letters, parameters and ';'")
	return Request(cmd, label=f"raw {cmd}", raw=True)


@dataclasses.dataclass
class TraceEntry:
	"""One line of the CAT trace: a command with its reply, folded with identical repeats."""
	first: float			# wall-clock time of the first occurrence
	sent: str | None		# command sent (None for unsolicited messages)
	reply: str | None		# reply text, "ok" for an accepted set, None without answer
	kind: str			# read, set, ai, refused, timeout, junk, raw or error
	desc: str			# readable meaning
	ident: str			# which command the line is about (see Radio._ident)
	count: int = 1
	last: float = 0.0		# wall-clock time of the latest occurrence
	toggles: int = 0		# changes while alternating between the replies in values
	values: set = dataclasses.field(default_factory=set)


# ---------------------------------------------------------------------------------------------
# Radio state shared between the I/O thread and the user interface
# ---------------------------------------------------------------------------------------------

class RadioState:
	"""Decoded radio state, meter history and link counters. Written by the I/O thread only."""

	PEAK_WINDOW = 2.0
	STALE_AFTER = 2.0
	TX_METERS = ("PO", "SWR", "ALC", "COMP", "IDD")	# only meaningful (and read) in TX
	TX_PEAK_LINGER = 0.4	# seconds the TX peak marker stays after TX ends

	def __init__(self):
		# Create an empty state.
		self.values: dict = {}
		self.stamps: dict = {}
		self.meters: dict[str, tuple[float, int]] = {}
		self.history: dict[str, collections.deque] = collections.defaultdict(
			lambda: collections.deque(maxlen=64))
		self.link = "down"		# "down", "noreply" or "up"
		self.link_note = ""
		self.counts = collections.Counter()	# refused, junk, timeout
		self.last_recv = 0.0
		self.tx_since: float | None = None
		self.tx_end: float | None = None
		self.last_tx_len: float | None = None
		self.tune_since: float | None = None
		self.tune_result = ""
		self.ptt_deadline: float | None = None

	def get(self, key: str, default=None):
		# Read a value.  In: key, default.  Out: value or default.
		return self.values.get(key, default)

	def age(self, key: str) -> float | None:
		# Seconds since a value was last received.  In: key.  Out: seconds or None.
		t = self.stamps.get(key)
		return None if t is None else time.monotonic() - t

	@property
	def transmitting(self) -> bool:
		# True while the radio reports TX (RI P4 = 1, or TX answer 1/2).
		return self.get("txrx") == 1 or self.get("tx_set") in (1, 2)

	@property
	def radio_ptt(self) -> bool:
		# True while the radio itself transmits from its PTT (TX answer 2, p.25).
		return self.get("tx_set") == 2

	@property
	def side(self) -> int:
		# Operating side selected with VS (0 = MAIN/A, 1 = SUB/B).
		return self.get("vfo_side") or 0

	def apply(self, updates: dict, now: float):
		# Store decoded values and keep TX timer and tune result up to date.
		# In: dict from decode(), monotonic time.
		was_tx = self.transmitting
		was_tuning = self.get("tuning") or self.get("tuner") == 3
		for key, value in updates.items():
			if key.startswith("meter:"):
				name = key[6:]
				self.meters[name] = (now, value)
				self.history[name].append((now, value))
			else:
				self.values[key] = value
				self.stamps[key] = now
		is_tx = self.transmitting
		if is_tx and not was_tx:
			self.tx_since = now
			self.tx_end = None
		elif was_tx and not is_tx:
			self.tx_end = now
			if self.tx_since is not None:
				self.last_tx_len = now - self.tx_since
				self.tx_since = None
		tuning = self.get("tuning") or self.get("tuner") == 3
		if tuning and not was_tuning:
			self.tune_since = now
			self.tune_result = "tuning"
		elif was_tuning and not tuning and self.tune_since is not None:
			took = now - self.tune_since
			swr = self.meters.get("SWR")
			swr_txt = f" {meter_text('SWR', swr[1])}" if swr and swr[0] >= self.tune_since else ""
			self.tune_result = f"{'HI-SWR' if self.get('hi_swr') else 'ok'}{swr_txt} {took:.0f}s"
			self.tune_since = None

	def meter(self, name: str) -> tuple[int | None, int | None, bool]:
		# Current reading of a meter.  In: name.  Out: (raw, peak over 2 s, stale flag).
		# TX meters read 0 once TX has ended (they are not polled in RX); their peak marker
		# lingers for TX_PEAK_LINGER only, so the bars return to zero right after PTT release.
		entry = self.meters.get(name)
		if entry is None:
			return None, None, True
		now = time.monotonic()
		recent = list(self.history[name])	# atomic copy: the I/O thread appends concurrently
		tx_end = self.tx_end
		if name in self.TX_METERS and tx_end is not None and not self.transmitting:
			if now - tx_end > self.TX_PEAK_LINGER:
				return 0, 0, False
			peak = max((v for t, v in recent if t <= tx_end and tx_end - t <= self.PEAK_WINDOW),
				default=0)
			return 0, peak, False
		peak = max((v for t, v in recent if now - t <= self.PEAK_WINDOW), default=entry[1])
		return entry[1], peak, now - entry[0] > self.STALE_AFTER


# ---------------------------------------------------------------------------------------------
# Serial transport
# ---------------------------------------------------------------------------------------------

class CatLink:
	"""Serial port wrapper: opens the port with DTR/RTS low and splits input at ';'."""

	MAX_PARTIAL = 512		# drop input that never reaches a terminator

	def __init__(self, port: str, baud: int, stopbits: int):
		# Remember the port settings; the port is opened by open().
		self.port, self.baud, self.stopbits = port, baud, stopbits
		self.ser: serial.Serial | None = None
		self.buf = b""

	@property
	def is_open(self) -> bool:
		# True while the port is open.
		return self.ser is not None and self.ser.is_open

	def open(self):
		# Open the port (8N1/8N2, no flow control). DTR and RTS are set low before opening so
		# that a radio configured for RTS/DTR PTT (menu RPTT SELECT) is not keyed by accident.
		ser = serial.Serial()
		ser.port, ser.baudrate = self.port, self.baud
		ser.bytesize, ser.parity = serial.EIGHTBITS, serial.PARITY_NONE
		ser.stopbits = serial.STOPBITS_TWO if self.stopbits == 2 else serial.STOPBITS_ONE
		ser.timeout, ser.write_timeout = 0, 1.0
		ser.rtscts = ser.dsrdtr = ser.xonxoff = False
		ser.dtr = ser.rts = False
		ser.open()
		ser.reset_input_buffer()
		self.ser, self.buf = ser, b""

	def close(self):
		# Close the port, ignoring errors from a vanished device.
		if self.ser is not None:
			try:
				self.ser.close()
			except (serial.SerialException, OSError):
				pass
		self.ser = None

	def write(self, cmd: str):
		# Send a command.  In: command text including ';'.
		self.ser.write(cmd.encode("ascii"))

	def read(self, timeout: float) -> list[str]:
		# Read whatever arrives within the timeout and split it into messages.
		# In: seconds to wait for the first byte.  Out: list of messages without ';'.
		self.ser.timeout = max(0.0, timeout)
		data = self.ser.read(1)
		if data:
			waiting = self.ser.in_waiting
			if waiting:
				data += self.ser.read(waiting)
		self.buf += data
		parts = self.buf.split(b";")
		self.buf = parts.pop()
		if len(self.buf) > self.MAX_PARTIAL:
			parts.append(self.buf)
			self.buf = b""
		return [p.decode("ascii", "replace").strip() for p in parts if p.strip()]


# ---------------------------------------------------------------------------------------------
# Radio controller: one I/O thread does all serial traffic (requests first, then polls)
# ---------------------------------------------------------------------------------------------

@dataclasses.dataclass
class Poll:
	cmd: str | Callable[[RadioState], str]	# read command, or function building it from the state
	every: float			# interval in seconds
	when: str = "always"		# "always", "rx" (only while receiving) or "tx" (only while sending)
	slow: bool = False		# setting: polled less often with auto-information on or during TX
	due: float = 0.0

	def command(self, state: RadioState) -> str:
		# The read command to send now.  In: state.  Out: command text.
		return self.cmd(state) if callable(self.cmd) else self.cmd


def build_polls() -> list[Poll]:
	# The polling plan: meters fast, TX/RX state medium, settings slow.  Out: list of polls.
	side = lambda c: (lambda s: f"{c}{s.side};")
	return [
		Poll("RI0;", 0.25),
		Poll("SM0;", 0.2, "rx"),
		Poll("RM5;", 0.12, "tx"), Poll("RM6;", 0.12, "tx"), Poll("RM4;", 0.2, "tx"),
		Poll("RM3;", 0.4, "tx"), Poll("RM7;", 0.4, "tx"), Poll("RM8;", 2.0),
		Poll("TX;", 0.3), Poll("AC;", 1.0),		# TX: detects the radio's own PTT quickly
		Poll("FA;", 0.5, slow=True), Poll("FB;", 1.0, slow=True), Poll("VS;", 1.0, slow=True),
		Poll("MD0;", 1.0, slow=True), Poll("MD1;", 2.0, slow=True), Poll("ST;", 1.0, slow=True),
		Poll("FT;", 1.0, slow=True), Poll("PC;", 2.0, slow=True), Poll("IF;", 2.0, slow=True),
		Poll(side("SH"), 2.0, slow=True), Poll(side("NA"), 2.0, slow=True),
		Poll(side("GT"), 3.0, slow=True), Poll(side("RL"), 3.0, slow=True),
		Poll(side("NL"), 3.0, slow=True), Poll(side("BC"), 3.0, slow=True),
		Poll(lambda s: f"PA{preamp_group(s.get('freq_b' if s.side else 'freq_a'))};", 3.0, slow=True),
		Poll("RA0;", 3.0, slow=True), Poll("LK;", 3.0, slow=True),
	]


class Radio:
	"""Owns the serial link, the state and the polling loop; thread-safe submit() for requests."""

	READ_TIMEOUT = 0.35		# wait for an answer to a read
	SET_WINDOW = 0.08		# wait for a '?' after a set command without a confirming read
	NOREPLY_AFTER = 3		# consecutive timeouts before the radio counts as not answering
	RECONNECT_EVERY = 1.0

	def __init__(self, port: str, baud: int = DEFAULT_BAUD, stopbits: int = DEFAULT_STOPBITS,
			use_ai: bool = True, ptt_timeout: float = 60.0):
		# Set up the controller; nothing is opened until connect() or run().
		self.link = CatLink(port, baud, stopbits)
		self.state = RadioState()
		self.use_ai, self.ptt_timeout = use_ai, ptt_timeout
		self.ptt_cuts = 0		# counts PTT releases forced by SWR, timeout or watchdog
		self.ptt_watchdog = False	# UI mode: release PTT when keep-alives stop
		self._ptt_alive = 0.0
		self._inbox: collections.deque[str] = collections.deque()	# received, not yet handled
		self._cut_pending = False	# a PTT cut waits for its confirmed TX0
		self._cutting = False		# the confirmed TX0 of a cut is being sent
		self.polls = build_polls()
		self.trace: collections.deque[TraceEntry] = collections.deque(maxlen=200)
		self.messages: collections.deque = collections.deque(maxlen=20)	# (time, level, text)
		self._queue: collections.deque[Request] = collections.deque()
		self._qlock = threading.Lock()
		self._stop = threading.Event()
		self._timeouts = 0
		self._ai_before: bool | None = None

	# --- interface for the UI / CLI ---------------------------------------------------------

	def submit(self, req: Request):
		# Queue a request for the I/O thread; a queued request with the same key is replaced.
		with self._qlock:
			if req.key:
				self._queue = collections.deque(r for r in self._queue if r.key != req.key)
			self._queue.append(req)

	def notify(self, level: str, text: str):
		# Post a status message.  In: level "info", "warn" or "error", text.
		self.messages.append((time.monotonic(), level, text))

	def cat_ptt_active(self) -> bool:
		# True while CAT PTT is ours by our bookkeeping, or the radio reports CAT TX on.
		# The radio's report matters: a misattributed '?;' or a lost read-back must never
		# switch the PTT protection off while the radio transmits.
		return self.state.ptt_deadline is not None or self.state.get("tx_set") == 1

	def ptt_keepalive(self):
		# Called by the UI while it holds PTT; without it the watchdog releases PTT.
		self._ptt_alive = time.monotonic()

	def stop(self):
		# Ask the I/O loop to finish (it unkeys PTT and restores auto-information first).
		self._stop.set()

	# --- low-level I/O ------------------------------------------------------------------------

	FOLD_BY_COMMAND = ("SM", "RM")	# meters: one line per meter showing the latest value
	SIDE_CODES = ("MD", "SH", "NA", "GT", "RL", "NL", "BC", "SM", "RM", "PA", "VE")

	def _ident(self, sent: str | None, reply: str | None, kind: str, desc: str) -> str:
		# Identify what a trace line is about: the command sent, or for unsolicited messages
		# the command letters (plus the side/meter digit where the command has one).
		# In: trace fields.  Out: identity string.
		if kind == "error":
			return "!" + desc
		if kind == "set" and sent.upper()[:2] in ("FA", "FB"):	# tuning steps fold together
			return "=" + sent.upper()[:2]
		if sent:
			return sent.upper()
		code = (reply or "").upper()
		return "<" + (code[:3] if code[:2] in self.SIDE_CODES else code[:2])

	TOGGLE_WINDOW = 10.0		# A→B→A changes within this many seconds count as toggling
	SET_FOLD_LINES = 5		# a set folds only into one among the last lines, within 10 s

	def _log(self, sent: str | None, reply: str | None, kind: str, desc: str, confirm: bool = False):
		# Add a trace line, folding where possible so steady polling does not fill the trace:
		# - a repeat whose reply equals the command's latest line is counted on that line;
		# - meters always fold into one line per meter;
		# - a reply alternating with the previous one (A→B→A) within TOGGLE_WINDOW turns the
		#   latest line into a "toggling" line that counts the changes;
		# - repeated sets of one command (tuning steps) fold while they are recent;
		# - a confirming read after a set (confirm=True) just updates the command's line;
		# any other change starts a new line.
		# In: command sent, reply, kind, description, confirm flag.
		now = time.time()
		ident = self._ident(sent, reply, kind, desc)
		meter = ident.lstrip("<")[:2] in self.FOLD_BY_COMMAND
		entries = list(self.trace)
		same = [e for e in reversed(entries) if e.ident == ident][:2]
		latest = same[0] if same else None
		before = same[1] if len(same) > 1 else None
		if latest is not None and latest.kind == kind:
			fold = latest.reply == reply or meter or confirm
			if ident.startswith("="):
				recent = entries[-self.SET_FOLD_LINES:]
				fold = any(e is latest for e in recent) and now - latest.last < self.TOGGLE_WINDOW
			elif confirm:
				latest.toggles, latest.values = 0, set()	# a deliberate change, not toggling
			elif not fold and now - latest.last < self.TOGGLE_WINDOW:
				if latest.toggles:
					fold = reply in latest.values
				elif (before is not None and before.kind == kind and before.reply == reply
						and now - before.last < self.TOGGLE_WINDOW):
					latest.values = {latest.reply, reply}
					latest.toggles = 1		# the change to latest.reply; +1 below
					fold = True
				if fold:
					latest.toggles += 1
			if fold:
				latest.count += 1
				latest.last, latest.sent, latest.reply, latest.desc = now, sent, reply, desc
				return
		self.trace.append(TraceEntry(now, sent, reply, kind, desc, ident, last=now))

	def _write(self, cmd: str):
		# Send one command.
		self.link.write(cmd)

	def _handle(self, msg: str, expected: str | None) -> str:
		# Decode one received message and update the state. Unsolicited and malformed messages
		# are traced here; answers are traced by the caller together with their command.
		# In: message, prefix of the awaited answer.  Out: "refused", "answer", "other" or "junk".
		now = time.monotonic()
		self.state.last_recv = now
		if msg == "?":
			self.state.counts["refused"] += 1
			return "refused"
		if not re.fullmatch(r"[A-Za-z]{2}[ -:<-~]*", msg):
			self.state.counts["junk"] += 1
			self._log(None, msg, "junk", "unexpected data")
			return "junk"
		is_answer = expected is not None and msg.upper().startswith(expected.upper())
		try:
			updates = decode(msg)
			self.state.apply(updates, now)
		except (ValueError, IndexError, KeyError) as e:
			self.state.counts["junk"] += 1
			self._log(None, msg + ";", "junk", f"cannot decode: {e}")
			return "answer" if is_answer else "junk"
		if not is_answer:
			self._log(None, msg + ";", "ai", describe(msg))
		self._check_swr(updates)
		return "answer" if is_answer else "other"

	def _check_swr(self, updates: dict):
		# Cut CAT PTT at once when SWR exceeds SWR_ALARM or the radio reports hi-SWR.
		# In: decoded updates of one message.
		if self._cut_pending or self._cutting or not self.cat_ptt_active():
			return
		raw = updates.get("meter:SWR")
		if raw is not None and interpolate(SWR_TABLE, raw) > SWR_ALARM:
			self._cut_ptt(f"SWR {meter_text('SWR', raw)} above {SWR_ALARM:g}:1")
		elif updates.get("hi_swr"):
			self._cut_ptt("radio reports high SWR")

	def _cut_ptt(self, reason: str):
		# Release CAT PTT immediately: the transaction in progress is aborted (see _wait) and
		# a confirmed TX0 is the next command sent; queued TX1 requests are dropped. TX0 is not
		# written out of band, as a late '?;' to it could be attributed to another command.
		# In: reason for the status line.
		self.state.ptt_deadline = None
		self._cut_pending = True
		self.ptt_cuts += 1
		with self._qlock:
			self._queue = collections.deque(r for r in self._queue if not r.cmd.startswith("TX1"))
		self.notify("error", f"PTT CUT: {reason}")
		self._log("TX0;", None, "error", f"PTT cut: {reason}")

	def _receive(self, timeout: float) -> str | None:
		# Next received message. One serial read can bring several messages; those not handled
		# yet stay in the inbox for the next call, so none is lost.
		# In: seconds to wait if the inbox is empty.  Out: message without ';', or None.
		if not self._inbox:
			self._inbox.extend(self.link.read(timeout))
		return self._inbox.popleft() if self._inbox else None

	def _wait(self, expected: str | None, timeout: float) -> tuple[str, str | None]:
		# Read until the expected answer, a '?' or the timeout; other messages are decoded too.
		# In: answer prefix (None: just watch for '?'), seconds.
		# Out: ("answer", msg) | ("refused", None) | ("timeout", None), or ("aborted", None)
		# when a PTT cut is pending (its TX0 must go out at once; a late answer is then
		# handled as an unsolicited message).
		deadline = time.monotonic() + timeout
		while True:
			if self._cut_pending:
				return "aborted", None
			left = deadline - time.monotonic()
			if left <= 0:
				return "timeout", None
			msg = self._receive(min(left, 0.05))
			if msg is None:
				continue
			kind = self._handle(msg, expected)
			if kind == "refused":
				return "refused", None
			if kind == "answer":
				return "answer", msg

	def _log_read(self, cmd: str, result: str, msg: str | None, confirm: bool = False):
		# Trace a read transaction.  In: command, result of _wait(), answer, True for the
		# confirming read after a set (updates the command's line instead of adding one).
		if result == "answer":
			self._log(cmd, msg + ";", "read", describe(msg), confirm)
		elif result == "refused":
			self._log(cmd, "?;", "refused", f"refused: {COMMAND_NAMES.get(cmd[:2].upper(), '?')}")
		elif result == "timeout":
			self._log(cmd, None, "timeout", "no answer")

	def _answered(self):
		# Note that the radio answered; re-initialise the session if it had been silent.
		self._timeouts = 0
		if self.state.link == "noreply":
			self.state.link = "up"
			self.notify("info", "radio answers again")
			self._init_session()

	def _timed_out(self, cmd: str):
		# Count a missing answer; after several the radio is marked as not answering.
		self.state.counts["timeout"] += 1
		self._timeouts += 1
		if self._timeouts >= self.NOREPLY_AFTER and self.state.link == "up":
			self.state.link = "noreply"
			self.notify("warn", "radio does not answer – is it switched on?")

	def read(self, cmd: str, timeout: float | None = None) -> str | None:
		# Synchronous read transaction.  In: read command such as "FA;".
		# Out: the answer without ';', or None if refused or not answered.
		self._write(cmd)
		result, msg = self._wait(cmd[:-1], timeout or self.READ_TIMEOUT)
		self._log_read(cmd, result, msg)
		if result == "aborted":
			return None
		if result == "timeout":
			self._timed_out(cmd)
			return None
		self._answered()
		if result == "refused":
			self.notify("warn", f"radio refused {cmd} ({COMMAND_NAMES.get(cmd[:2].upper(), '?')})")
			return None
		return msg

	def execute(self, req: Request) -> bool | None:
		# Send a request and find out whether the radio accepted it.
		# Set commands have no answer; a confirming read is sent right after, and a '?' that
		# arrives before that read's answer belongs to the set command.
		# In: request.  Out: True accepted, False refused, None unknown (no answer).
		if req.raw:
			return self._execute_raw(req)
		self._write(req.cmd)
		refused = False
		if req.sync:
			self._write(req.sync)
			result, msg = self._wait(req.sync[:-1], self.READ_TIMEOUT)
			if result == "refused":
				refused = True
				result, msg = self._wait(req.sync[:-1], self.READ_TIMEOUT)
			if result == "aborted":		# PTT cut: outcome unknown, the cut goes first
				self._log(req.cmd, None, "timeout", f"{describe(req.cmd)} – interrupted by PTT cut")
				req.ok = None
				return None
			self._log_set(req, refused, result == "timeout" and not refused)
			self._log_read(req.sync, result, msg, confirm=True)
			if result == "timeout" and not refused:
				self._timed_out(req.sync)
				req.ok = None
			else:
				self._answered()
				req.ok = not refused
		else:
			result, _ = self._wait(None, self.SET_WINDOW)	# "aborted" counts as accepted
			refused = result == "refused"
			req.ok = not refused
			self._log_set(req, refused, False)
		if refused:
			self.notify("error", f"radio refused {req.cmd} – {req.label or COMMAND_NAMES.get(req.cmd[:2].upper(), '')}")
		self._refresh(req.refresh)
		return req.ok

	def _log_set(self, req: Request, refused: bool, unanswered: bool):
		# Trace a set command.  In: request, refused flag, True if not even the sync read answered.
		desc = describe(req.cmd)
		if refused:
			self._log(req.cmd, "?;", "refused", f"refused: {desc}")
		elif unanswered:
			self._log(req.cmd, None, "timeout", f"{desc} – no answer")
		else:
			self._log(req.cmd, "ok", "set", desc)

	def _execute_raw(self, req: Request) -> bool | None:
		# Send a raw command followed by a sync read (ID, or AI for an ID command) and
		# collect everything that arrives before the sync answer.  Out: as execute().
		sync = "AI;" if req.cmd[:2].upper() == "ID" else "ID;"
		self._write(req.cmd)
		self._write(sync)
		deadline = time.monotonic() + self.READ_TIMEOUT * 2
		while time.monotonic() < deadline:
			msg = self._receive(0.05)
			if msg is None:
				continue
			if msg.upper().startswith(sync[:2]) and msg != "?":
				self._handle(msg, sync[:-1])
				self._answered()
				req.ok = "?" not in req.replies
				reply = " ".join(r + ";" for r in req.replies) or "(none)"
				desc = "; ".join(describe(r) for r in req.replies if r != "?") or describe(req.cmd)
				self._log(req.cmd, reply, "refused" if not req.ok else "raw", desc)
				return req.ok
			self._handle(msg, req.cmd[:2])
			req.replies.append(msg)
		self._timed_out(req.cmd)
		self._log(req.cmd, None, "timeout", "no answer")
		req.ok = None
		return None

	def _refresh(self, prefixes: tuple):
		# Make polls starting with any of the prefixes due now.  In: tuple of prefixes.
		for p in self.polls:
			if any(p.command(self.state).startswith(x) for x in prefixes):
				p.due = 0.0

	# --- session handling ----------------------------------------------------------------------

	def connect(self) -> bool:
		# Open the port and initialise the session.  Out: True if the radio answered.
		self.link.open()
		self._inbox.clear()
		self.state.link = "up"
		self.state.link_note = ""
		self._timeouts = 0
		answer = self.read("ID;")
		if answer is None:
			self.state.link = "noreply"
			self.notify("warn", f"{self.link.port} open, but the radio does not answer")
			return False
		if answer[2:] != FTX1_ID:
			self.notify("warn", f"radio ID is {answer[2:]}, expected {FTX1_ID} (FTX-1)")
		self._init_session()
		return True

	def _init_session(self):
		# Turn auto-information on (remembering the previous setting), read the firmware
		# version and schedule a full refresh.
		if self.use_ai:
			ai = self.read("AI;")
			if ai is not None and self._ai_before is None:
				self._ai_before = ai == "AI1"
			if ai == "AI0":
				self.execute(req_simple("AI1;", "AI;", "auto information on"))
		self.read("VE0;")
		for p in self.polls:
			p.due = 0.0
		self.notify("info", f"connected to {self.link.port} at {self.link.baud} Bd")

	def _lost(self, err: Exception):
		# Handle a vanished port: close it and wait for reconnection.
		self.link.close()
		self._inbox.clear()
		if self.state.link != "down":
			self.notify("error", f"connection lost: {err}")
		self.state.link = "down"
		self.state.link_note = str(err)
		self.state.ptt_deadline = None

	def shutdown(self):
		# Leave the radio as found: unkey CAT PTT if active, restore auto-information, close.
		if not self.link.is_open:
			return
		try:
			if self.cat_ptt_active():
				self._cut_pending = False
				self.execute(req_ptt(False))
			if self.use_ai and self._ai_before is False:
				self.execute(req_simple("AI0;", "AI;", "auto information off"))
		except (serial.SerialException, OSError):
			pass
		self.link.close()

	# --- main loop -------------------------------------------------------------------------------

	def run(self):
		# I/O thread body: reconnect when needed, then serve requests and polls until stop().
		next_try = 0.0
		while not self._stop.is_set():
			if not self.link.is_open:
				if time.monotonic() < next_try:
					time.sleep(0.05)
					continue
				next_try = time.monotonic() + self.RECONNECT_EVERY
				try:
					self.connect()
				except (serial.SerialException, OSError) as e:
					self._lost(e)
				continue
			try:
				self._service()
			except (serial.SerialException, OSError) as e:
				self._lost(e)
			except Exception as e:		# a bug must not freeze the display: report, go on
				self.notify("error", f"internal error: {type(e).__name__}: {e}")
				self._log(None, None, "error", f"internal error: {type(e).__name__}: {e}")
				time.sleep(0.2)
		self.shutdown()

	def _service(self):
		# One step of the loop: PTT timeout, then one request, else one due poll, else listen.
		st = self.state
		now = time.monotonic()
		if self._cut_pending:
			self._cut_pending, self._cutting = False, True
			try:
				self.execute(req_ptt(False))
			finally:
				self._cutting = False
			if st.get("tx_set") == 1:		# the radio still reports CAT TX: again
				self._cut_pending = True
			return
		if st.ptt_deadline is not None and now >= st.ptt_deadline:
			self._cut_ptt(f"{self.ptt_timeout:.0f} s PTT timeout")
			return
		if self.ptt_watchdog and self.cat_ptt_active() and now - self._ptt_alive > 1.5:
			self._cut_ptt("CAT PTT on without the keyboard holding it")
			return
		req = None
		with self._qlock:
			if self._queue:
				req = self._queue.popleft()
		if req is not None:
			if req.cmd.startswith("TX1"):
				st.ptt_deadline = now + self.ptt_timeout
				self._ptt_alive = now
			elif req.cmd.startswith("TX0"):
				st.ptt_deadline = None
			self.execute(req)
			if req.cmd.startswith("TX1") and req.ok is False and st.get("tx_set") != 1:
				st.ptt_deadline = None	# refused, and the radio confirms it does not send
			if req.done:
				req.done.set()
			return
		poll = self._next_poll(now)
		if poll is not None:
			cmd = poll.command(st)
			poll.due = now + self._interval(poll)
			answer = self.read(cmd)
			if cmd == "AI;" and answer == "AI0" and self.use_ai:
				self.execute(req_simple("AI1;", "AI;", "auto information on"))
			return
		msg = self._receive(0.02)
		while msg is not None:		# unsolicited (auto-information) messages
			self._handle(msg, None)
			msg = self._receive(0.0)

	def _interval(self, poll: Poll) -> float:
		# Effective poll interval: settings are read less often with auto-information or in TX.
		k = 1.0
		if poll.slow and self.state.get("ai"):
			k *= 4
		if poll.slow and self.state.transmitting:
			k *= 3
		return poll.every * k

	def _next_poll(self, now: float) -> Poll | None:
		# The most overdue poll that applies in the current RX/TX state.  Out: poll or None.
		tx = self.state.transmitting
		best = None
		for p in self.polls:
			if p.when == "rx" and tx or p.when == "tx" and not tx or p.due > now:
				continue
			if best is None or p.due < best.due:
				best = p
		return best


def ensure_ai_poll(radio: Radio):
	# Add the periodic AI check (the radio resets AI to off when switched off).
	if radio.use_ai:
		radio.polls.append(Poll("AI;", 5.0))


# ---------------------------------------------------------------------------------------------
# Full-screen user interface (curses)
# ---------------------------------------------------------------------------------------------

TUNE_STEPS = [10, 50, 100, 500, 1000, 2500, 5000, 9000, 10_000, 12_500, 25_000, 100_000, 1_000_000]

HELP_LINES = [
	("↑ ↓  + -", "tune the active VFO up / down by the step"),
	("← →  [ ]", "smaller / larger tuning step"),
	("f", "enter frequency, e.g. 14.074, 7074k, 145.5m"),
	("PgUp PgDn", "band up / down"),
	("b", "select band: type it (20, 2m, 70cm) or pick with ← →"),
	("m", "select mode: type it (usb, cw, data) or pick with ← →"),
	("Tab", "make VFO A or B the active (operating) side"),
	("v / a / A", "swap A↔B / copy A→B / copy B→A"),
	("s", "split on / off"),
	("p", "RF power in W"),
	("t / T", "antenna tuner on-off / start a tune cycle (transmits)"),
	("x", "PTT mode: hold SPACE to transmit, ESC leaves"),
	("g / r / R", "AGC / preamp-IPO / attenuator"),
	("n / N / w", "NR level / NB level (type or pick with ← →) / narrow"),
	("c", "send a raw CAT command, e.g. FA; or VE0;"),
	("d", "show / hide the CAT trace"),
	("h ?", "this help (any key closes it)"),
	("q", "quit (Ctrl-C too)"),
]


class Glyphs:
	"""Drawing characters: Unicode by default, ASCII if the terminal cannot show it."""

	def __init__(self, unicode_ok: bool):
		# Pick the character set.  In: whether the terminal encoding is UTF-8.
		self.unicode_ok = unicode_ok
		# one-to-one ASCII stand-ins keep the column alignment of all texts
		self.ascii_map = str.maketrans("–—…→←↔↑↓≈·▶●○×", "--~><<^v~|>*ox")
		if unicode_ok:
			self.h, self.v, self.tl, self.tr, self.bl, self.br = "─│┌┐└┘"
			self.eighths = " ▏▎▍▌▋▊▉"
			self.full, self.dot_on, self.dot_off, self.arrow, self.peak = "█", "●", "○", "▶", "|"
		else:
			self.h, self.v, self.tl, self.tr, self.bl, self.br = "-|++++"
			self.eighths = "        "
			self.full, self.dot_on, self.dot_off, self.arrow, self.peak = "#", "*", "o", ">", "|"


class Screen:
	"""The curses screen: draws header, state, settings, meters, trace and the status line."""

	MAX_W = 110
	MIN_W, MIN_H = 64, 18
	TOP_H = 8			# height of the state/settings row
	STATE_W = 24

	PTT_REPEAT_GAP = 0.2		# SPACE counts as released when auto-repeat pauses this long

	def __init__(self, scr, radio: Radio, ptt_first_gap: float = 0.75, wheel: str = "off"):
		# Set up colours and the input state.  In: curses window, radio controller, seconds
		# to wait for the first auto-repeat of SPACE before treating it as released, mouse
		# wheel handling ("off", "tune" or "terminal", see WHEEL_MODES).
		import curses
		self.c = curses
		self.scr, self.radio = scr, radio
		# nl_langinfo reports what the C library (and so curses) really uses; Python's own
		# preferred encoding says UTF-8 even in a C locale (UTF-8 mode, PEP 540)
		self.g = Glyphs(locale.nl_langinfo(locale.CODESET).lower().replace("-", "") == "utf8")
		self.show_trace = False
		self.show_help = False
		self.step_idx = TUNE_STEPS.index(1000)
		self.input: dict | None = None	# {"prompt", "text", "submit"}
		self.ptt_mode = False		# x entered PTT mode; SPACE keys, ESC leaves
		self.ptt_keyed = False		# we asked the radio to transmit
		self.ptt_blocked = False	# PTT was cut: wait for SPACE to be released
		self.space_down = False		# SPACE held (auto-repeat still arriving)
		self.space_first = self.space_last = 0.0
		self.space_repeats = 0
		self.ptt_first_gap = ptt_first_gap
		self.seen_cuts = radio.ptt_cuts
		self.ignore_until = 0.0		# ignore keys briefly after ESC (split escape sequences)
		self.quit = False
		self.W = self.MAX_W
		self.local_msg: tuple[float, str, str] | None = None
		try:
			curses.curs_set(0)
		except curses.error:
			pass			# terminal cannot hide the cursor
		scr.idcok(False)		# no insert/delete-character tricks: robust on odd terminals
		scr.keypad(True)
		scr.timeout(100)
		curses.raw()
		self.wheel = wheel
		self.wheel_up = getattr(curses, "BUTTON4_PRESSED", 0)
		self.wheel_down = getattr(curses, "BUTTON5_PRESSED", 0)
		if wheel != "terminal":
			# Mouse reporting on: terminals then send wheel events instead of turning them
			# into Up/Down keys (alternate scroll) that would tune the radio. Reporting only
			# the wheel keeps clicks ignored; mouseinterval(0) avoids click-detection delays.
			try:
				curses.mousemask(self.wheel_up | self.wheel_down)
				curses.mouseinterval(0)
			except curses.error:
				pass		# terminal without mouse support: nothing to switch off
		self.col = {}
		if curses.has_colors():
			curses.start_color()
			try:
				curses.use_default_colors()
				bg = -1
			except curses.error:
				bg = curses.COLOR_BLACK
			pairs = {"green": (curses.COLOR_GREEN, bg), "red": (curses.COLOR_RED, bg),
				"yellow": (curses.COLOR_YELLOW, bg), "cyan": (curses.COLOR_CYAN, bg),
				"magenta": (curses.COLOR_MAGENTA, bg), "blue": (curses.COLOR_BLUE, bg)}
			for i, (name, (fg, b)) in enumerate(pairs.items(), start=1):
				curses.init_pair(i, fg, b)
				self.col[name] = curses.color_pair(i)
		for name in ("green", "red", "yellow", "cyan", "magenta", "blue"):
			self.col.setdefault(name, 0)

	# --- drawing primitives -------------------------------------------------------------------

	def put(self, y: int, x: int, text: str, attr: int = 0, right: int | None = None):
		# Write text clipped to the screen and to the right limit; ASCII-only terminals get
		# transliterated text.
		# In: row, column, text, attributes, exclusive right column (default: usable width).
		if not self.g.unicode_ok:
			text = text.translate(self.g.ascii_map).encode("ascii", "replace").decode()
		h, w = self.scr.getmaxyx()
		right = min(w, self.W if right is None else right)
		if y < 0 or y >= h or x < 0 or x >= right:
			return
		text = text[: right - x]
		if y == h - 1 and x + len(text) >= w:
			text = text[: w - x - 1]	# curses cannot write the bottom-right cell
		try:
			self.scr.addstr(y, x, text, attr)
		except self.c.error:
			pass

	def box(self, y: int, x: int, h: int, w: int, title: str = "", title_attr: int = 0):
		# Draw a box with an optional title in the top border.  In: position, size, title.
		g = self.g
		self.put(y, x, g.tl + g.h * (w - 2) + g.tr)
		for row in range(y + 1, y + h - 1):
			self.put(row, x, g.v)
			self.put(row, x + w - 1, g.v)
		self.put(y + h - 1, x, g.bl + g.h * (w - 2) + g.br)
		if title:
			self.put(y, x + 2, f" {title} "[: w - 4], title_attr or self.c.A_BOLD)

	def chip(self, y: int, x: int, text: str, colour: str) -> int:
		# Draw a small reverse-video label.  In: position, text, colour name.  Out: next column.
		self.put(y, x, f" {text} ", self.col[colour] | self.c.A_REVERSE | self.c.A_BOLD)
		return x + len(text) + 3

	def text(self, y: int, x: int, parts: list[tuple[str, int]], right: int | None = None) -> int:
		# Draw a sequence of (text, attribute) parts.  In: position, parts.  Out: next column.
		for s, attr in parts:
			self.put(y, x, s, attr, right)
			x += len(s)
		return x

	# --- panels ---------------------------------------------------------------------------------

	def draw(self):
		# Redraw the whole screen.
		c = self.c
		self.scr.erase()
		h, w = self.scr.getmaxyx()
		self.W = min(w, self.MAX_W)
		if w < self.MIN_W or h < self.MIN_H:
			self.put(0, 0, f"Terminal too small: {w}x{h}, need {self.MIN_W}x{self.MIN_H}.",
				c.A_BOLD, w)
			self.put(1, 0, "Resize the window, or press q to quit.", 0, w)
			self.scr.noutrefresh()
			c.doupdate()
			return
		self.draw_header()
		self.draw_state(1, 0, self.TOP_H, self.STATE_W)
		self.draw_settings(1, self.STATE_W + 1, self.TOP_H, self.W - self.STATE_W - 1)
		y = 1 + self.TOP_H
		avail = h - y - 1
		meters_h = min(10, avail if not self.show_trace else max(5, avail - 5))
		self.draw_meters(y, meters_h)
		y += meters_h
		if self.show_trace and h - 1 - y >= 3:
			self.draw_trace(y, h - 1 - y)
		self.draw_status(h - 1)
		if self.show_help:
			self.draw_help()
		self.scr.noutrefresh()
		c.doupdate()

	def draw_header(self):
		# Header: title, link activity and counters, clock; red banner when the link is down.
		c, st, g = self.c, self.radio.state, self.g
		clock = time.strftime("%H:%M:%S")
		if st.link == "down":
			msg = " CONNECTION LOST – waiting for the radio to come back, q quits "
			banner = f"{msg}{' ' * self.W}"[: self.W - len(clock) - 1] + clock + " "
			self.put(0, 0, banner, self.col["red"] | c.A_REVERSE | c.A_BOLD)
			return
		right = self.W - len(clock) - 2		# keep the clock visible on narrow screens
		port = self.radio.link.port
		if len(port) > 20:
			port = "…" + port[-19:]
		x = self.text(0, 0, [(" FTX-1 CAT ", c.A_REVERSE | c.A_BOLD), ("  ", 0)], right)
		alive = time.monotonic() - st.last_recv < 2.0
		dot = (g.dot_on, self.col["green"]) if alive else (g.dot_off, self.col["red"])
		x = self.text(0, x, [(dot[0], dot[1] | c.A_BOLD), (f" {port} {self.radio.link.baud}  ", 0)], right)
		for name, label in (("refused", "err"), ("junk", "junk"), ("timeout", "t/o")):
			n = st.counts[name]
			x = self.text(0, x, [(f"{label} {n}", self.col["red"] | c.A_BOLD if n else c.A_DIM), ("  ", 0)], right)
		if st.link == "noreply":
			self.text(0, x, [(" NO ANSWER ", self.col["yellow"] | c.A_REVERSE | c.A_BOLD)], right)
		elif st.get("ai"):
			self.text(0, x, [("AI", self.col["cyan"])], right)
		self.put(0, self.W - len(clock) - 1, clock)

	def draw_state(self, y: int, x: int, h: int, w: int):
		# State box: large TX/RX word, TX timer, PTT, warnings and tuner state.
		c, st = self.c, self.radio.state
		self.box(y, x, h, w, "state")
		inner = w - 2
		now = time.monotonic()
		txrx = st.get("txrx")
		if st.link != "up" or txrx is None:
			word, attr = "?", c.A_DIM
		elif txrx == 2:
			word, attr = "TX INHIBIT", self.col["magenta"] | c.A_REVERSE | c.A_BOLD
		elif st.transmitting:
			word, attr = "  TX  ", self.col["red"] | c.A_REVERSE | c.A_BOLD
		else:
			word, attr = "  RX  ", self.col["green"] | c.A_REVERSE | c.A_BOLD
		self.put(y + 1, x + 1 + (inner - len(word)) // 2, word, attr)
		row = y + 2
		if st.tx_since is not None:
			self.text(row, x + 2, [("TX on   ", 0), (f"{now - st.tx_since:6.1f} s", self.col["red"] | c.A_BOLD)])
		elif st.last_tx_len is not None:
			self.text(row, x + 2, [("last TX ", c.A_DIM), (f"{st.last_tx_len:6.1f} s", 0)])
		else:
			self.put(row, x + 2, "no TX yet", c.A_DIM)
		row += 1
		if st.radio_ptt:
			self.put(row, x + 2, "RADIO PTT", self.col["magenta"] | c.A_BOLD | c.A_REVERSE)
		elif st.ptt_deadline is not None:
			self.text(row, x + 2, [("CAT PTT ", self.col["red"] | c.A_BOLD),
				(f"{max(0.0, st.ptt_deadline - now):4.0f} s left", self.col["red"])])
		else:
			hot = st.get("hi_swr")
			self.text(row, x + 2, [("SWR     ", 0),
				("HIGH" if hot else "ok" if hot is not None else "–",
				self.col["red"] | c.A_BOLD | c.A_REVERSE if hot else 0)])
		row += 1
		tuner, p2 = st.get("tuner"), st.get("tuner_p2")
		if tuner is None:
			tuner_txt, attr = "–", c.A_DIM
		elif st.get("tuning") or (tuner == 3 and p2 != "2"):
			tuner_txt, attr = "TUNING", self.col["yellow"] | c.A_BOLD
		elif tuner == 1:
			tuner_txt, attr = "on", self.col["green"] | c.A_BOLD
		else:
			tuner_txt, attr = "off", 0
		kind = "ATAS " if p2 == "2" else "ext " if st.get("tuner_p1") == "1" else ""
		self.text(row, x + 2, [("tuner   ", 0), (kind + tuner_txt, attr)])
		row += 1
		result = st.tune_result
		if result:
			bad = result.startswith("HI")
			self.text(row, x + 2, [("result  ", 0), (result, self.col["red"] | c.A_BOLD if bad else 0)], x + w - 1)
		else:
			self.put(row, x + 2, "result  –", c.A_DIM)

	def draw_settings(self, y: int, x: int, h: int, w: int):
		# Settings box: both VFOs, mode, width, power and the main receiver settings.
		c, st = self.c, self.radio.state
		self.box(y, x, h, w, "settings")
		right = x + w - 1
		if st.get("freq_a") is None:
			msg = "no data from the radio yet" if st.link != "down" else "not connected"
			self.put(y + 1, x + 2, msg, c.A_DIM, right)
			return
		active, tx_side = st.side, st.get("tx_side")
		split = st.get("split")
		for i, s in enumerate("ab"):
			row = y + 1 + i
			freq, mode = st.get(f"freq_{s}"), st.get(f"mode_{s}")
			mark = self.g.arrow if active == i else " "
			col = self.text(row, x + 2, [
				(f"{'AB'[i]} {mark} ", c.A_BOLD if active == i else c.A_DIM),
				(f"{fmt_mhz(freq):>11} MHz", c.A_BOLD if active == i else 0), ("  ", 0),
				(f"{band_name(freq):<5}", self.col["cyan"]), (" ", 0),
				(f"{mode or '–':<9}", self.col["cyan"] | c.A_BOLD), (" ", 0),
				(f"{width_hz(mode, st.get(f'width_{s}')):<9}", 0), (" ", 0)], right)
			if st.get(f"narrow_{s}"):
				col = self.chip(row, col, "NAR", "yellow")
			if tx_side == i:
				self.chip(row, col, "TX", "red" if st.transmitting else "blue")
		row = y + 3
		head = st.get("power_head")
		power = st.get("power_w")
		ptxt = "–" if power is None else f"{power:g} W"
		col = self.text(row, x + 2, [("power ", 0), (f"{ptxt:<6}", c.A_BOLD),
			(f"{POWER_HEADS[head][0] if head in POWER_HEADS else '':<6}", c.A_DIM),
			("  step ", 0), (f"{fmt_step(TUNE_STEPS[self.step_idx]):<8}", c.A_BOLD), ("  ", 0)], right)
		col = self.chip(row, col, "SPLIT", "yellow") if split else self.text(row, col, [("split off ", c.A_DIM)], right)
		if st.get("lock"):
			col = self.chip(row, col + 1, "LOCK", "magenta")
		if st.get("busy"):
			self.chip(row, col + 1, "BUSY", "green")
		row += 1
		s = "ab"[active]
		pre_g = preamp_group(st.get(f"freq_{s}"))
		pre = st.get(f"preamp_{pre_g}")
		pre_txt = "–" if pre is None else PREAMP_NAMES[pre_g][pre]
		nr, nb = st.get(f"nr_{s}"), st.get(f"nb_{s}")
		parts = [("AGC ", 0), (f"{st.get(f'agc_{s}', '–'):<7}", c.A_BOLD),
			(" preamp ", 0), (f"{pre_txt:<5}", c.A_BOLD),
			(" ATT ", 0), ("on " if st.get("att") else "off", c.A_BOLD if st.get("att") else 0),
			("  NR ", 0), ("off" if not nr else f"{nr}", c.A_BOLD if nr else 0),
			("  NB ", 0), ("off" if not nb else f"{nb}", c.A_BOLD if nb else 0),
			("  DNF ", 0), ("on" if st.get(f"dnf_{s}") else "off", c.A_BOLD if st.get(f"dnf_{s}") else 0)]
		self.text(row, x + 2, parts, right)
		row += 1
		clar = st.get("clar_a")
		parts = []
		if clar is not None:
			on = [n for n, k in (("RX", "rxclar_a"), ("TX", "txclar_a")) if st.get(k)]
			parts += [("clar ", 0), (f"{clar:+d} Hz {'/'.join(on) or 'off'}", c.A_BOLD if on else 0), ("   ", 0)]
		chan = st.get("channel_a")
		memmode = {0: "VFO", 1: "memory", 2: "mem tune", 3: "QMB", 5: "PMS"}.get(st.get("memmode_a"), "")
		if memmode:
			parts += [(memmode, 0), (f" {chan}" if memmode not in ("VFO",) and chan else "", 0), ("   ", 0)]
		self.text(row, x + 2, parts, right)
		fw = st.get("fw_0")
		age = st.age("freq_a")
		info = []
		if fw:
			info.append(f"FW {int(fw[:2])}.{fw[2:]}" if fw.isdigit() and len(fw) == 4 else f"FW {fw}")
		if age is not None:
			info.append(f"freq read {age:.1f} s ago")
		txt = "  ".join(info)
		self.put(row + 1, right - len(txt) - 1, txt, c.A_DIM, right)

	def draw_meters(self, y: int, h: int):
		# Meters box: bar per meter with eighth-block resolution, peak hold, colour by range.
		c, st, g = self.c, self.radio.state, self.g
		self.box(y, 0, h, self.W, "meters")
		names = ["S", "PO", "SWR", "ALC", "COMP", "IDD", "VDD"]
		rows = h - 3 if h >= 5 else h - 2
		if rows < len(names):		# low screen: keep the most useful meters, in normal order
			prio = ["PO", "SWR", "ALC", "COMP", "IDD", "VDD", "S"] if st.transmitting else \
				["S", "SWR", "VDD", "PO", "ALC", "COMP", "IDD"]
			keep = set(prio[:max(1, rows)])
			names = [n for n in names if n in keep]
		bar_w = self.W - 32		# label 8, value and "stale" 23, border 1
		blink = int(time.monotonic() * 3) % 2 == 0
		for i, name in enumerate(names):
			row = y + 1 + i
			raw, peak, stale = st.meter(name)
			self.put(row, 2, f"{name:<5}", c.A_BOLD if not stale else c.A_DIM)
			if raw is None:
				self.put(row, 8, "–", c.A_DIM)
				continue
			level = meter_level(name, raw)
			attr = (self.col["green"], self.col["yellow"], self.col["red"])[level]
			if stale:
				attr = c.A_DIM
			elif name == "SWR" and level == 2 and blink:
				attr |= c.A_REVERSE
			eighths = raw * bar_w * 8 // 255
			bar = g.full * (eighths // 8) + (g.eighths[eighths % 8] if eighths % 8 else "")
			self.put(row, 8, bar, attr)
			if peak and not stale:
				px = 8 + min(bar_w - 1, peak * bar_w // 255)
				if px >= 8 + len(bar):
					self.put(row, px, g.peak, attr | c.A_BOLD)
			vx = 8 + bar_w + 1
			self.put(row, vx, f"{raw:3d}  {meter_text(name, raw):<9}", c.A_DIM if stale else attr | c.A_BOLD)
			if stale:
				self.put(row, vx + 15, "stale", c.A_DIM)
		if h >= 5:
			self.put(y + h - 2, 2, "raw 0–255 · ~ approximate, uncalibrated · PO ALC COMP IDD in % "
				"of full scale · TX meters read only in TX", c.A_DIM, self.W - 1)

	def draw_trace(self, y: int, h: int):
		# CAT trace box: time, command ⇒ reply, meaning; identical repeats folded into one line
		# with a counter and the time of the last occurrence.
		c, col = self.c, self.col
		self.box(y, 0, h, self.W, "CAT trace  ×n = repeats folded · d hides")
		right = self.W - 1
		styles = {		# kind: (attribute of the command, attribute of the reply)
			"read": (col["blue"], 0), "set": (col["blue"] | c.A_BOLD, col["green"] | c.A_BOLD),
			"ai": (col["cyan"], col["cyan"]), "raw": (col["magenta"] | c.A_BOLD, c.A_BOLD),
			"refused": (col["red"] | c.A_BOLD, col["red"] | c.A_BOLD),
			"timeout": (col["red"], col["red"]), "junk": (0, col["yellow"] | c.A_REVERSE),
			"error": (col["red"] | c.A_BOLD, col["red"] | c.A_BOLD)}
		for i, e in enumerate(list(self.radio.trace)[-(h - 2):]):
			row = y + 1 + i
			cmd_attr, reply_attr = styles.get(e.kind, (0, 0))
			sent = e.sent or ("AI" if e.kind == "ai" else "")
			reply = e.reply or ("no answer" if e.kind == "timeout" else "")
			fold = f"×{e.count} last {self.clock(e.last)}" if e.count > 1 else ""
			desc_right = right - (len(fold) + 2 if fold else 1)
			x = self.text(row, 2, [(self.clock(e.first) + "  ", c.A_DIM), (f"{sent:<13}", cmd_attr)], right)
			if reply:
				x = self.text(row, x, [("⇒ ", c.A_DIM), (f"{reply:<14}", reply_attr)], right)
			desc = f"toggling ({e.toggles} changes) – now {e.desc}" if e.toggles else e.desc
			self.put(row, x + 1, desc, cmd_attr if e.kind in ("refused", "timeout", "error") else 0, desc_right)
			if fold:
				self.put(row, right - len(fold) - 1, fold, c.A_DIM, right)

	@staticmethod
	def clock(t: float) -> str:
		# Wall-clock time with milliseconds.  In: time.time() value.  Out: "HH:MM:SS.mmm".
		return time.strftime("%H:%M:%S", time.localtime(t)) + f".{int(t * 1000) % 1000:03d}"

	def draw_status(self, y: int):
		# Bottom line: input prompt, PTT confirmation, or the latest message with key hints.
		c = self.c
		hint = "h help  q quit"
		if self.input is not None:
			self.draw_input(y)
			return
		banner = None
		if self.radio.state.radio_ptt:
			banner = (" RADIO PTT – keyboard locked, q quits ", self.col["magenta"])
		elif self.ptt_mode and self.ptt_blocked:
			banner = (" PTT CUT – release SPACE · ESC leaves PTT mode ", self.col["red"] | c.A_BLINK)
		elif self.ptt_mode and self.ptt_keyed:
			banner = (" TRANSMITTING – release SPACE to stop ", self.col["red"])
		elif self.ptt_mode:
			banner = (" PTT MODE – hold SPACE to transmit · ESC leaves · q quits ", self.col["yellow"])
		x = 1
		if banner:
			self.put(y, 0, banner[0], banner[1] | c.A_REVERSE | c.A_BOLD)
			x = len(banner[0]) + 1
		msg = self.latest_message()
		if msg:
			level, text = msg
			attr = {"info": self.col["green"], "warn": self.col["yellow"] | c.A_BOLD,
				"error": self.col["red"] | c.A_BOLD}[level]
			self.put(y, x, text, attr, self.W - len(hint) - 2)
		self.put(y, self.W - len(hint) - 1, hint, c.A_DIM)

	def draw_input(self, y: int):
		# Input line: prompt, text (reverse while preselected), and for preset inputs the
		# presets around the selection, scrolled to fit, with ‹ › where more are hidden.
		c, inp = self.c, self.input
		text_attr = c.A_BOLD | (c.A_REVERSE if inp["fresh"] else 0)
		x = self.text(y, 0, [(f" {inp['prompt']}: ", self.col["cyan"] | c.A_BOLD),
			(inp["text"], text_attr), ("_" if not inp["fresh"] else " ", c.A_BLINK), ("  ", 0)])
		choices = inp["choices"]
		hint = "←→ choose · Enter applies · Ctrl-C cancels" if choices else \
			"Enter applies · empty Enter or Ctrl-C cancels"
		right = self.W - 1
		if choices:
			if right - x - len(hint) - 2 >= 20:
				right -= len(hint) + 2
				self.put(y, right + 2, hint, c.A_DIM)
			self.draw_choices(y, x, right, choices, self.choice_index())
		else:
			self.put(y, x + 1, hint, c.A_DIM)

	def draw_choices(self, y: int, x: int, right: int, choices: list[str], sel: int | None):
		# Draw a window of presets between x and right, keeping the selection visible.
		# In: row, column range, presets, selected index or None.
		c = self.c
		width = lambda i: len(choices[i]) + 1
		lo = hi = sel if sel is not None else 0
		used = width(lo)
		avail = right - x - 4			# room for the ‹ › markers
		while True:			# grow the window right, then left, while it fits
			grown = False
			if hi + 1 < len(choices) and used + width(hi + 1) <= avail:
				hi += 1
				used += width(hi)
				grown = True
			if lo > 0 and used + width(lo - 1) <= avail:
				lo -= 1
				used += width(lo)
				grown = True
			if not grown:
				break
		x = self.text(y, x, [("‹ " if lo > 0 else "  ", c.A_DIM)])
		for i in range(lo, hi + 1):
			attr = self.col["cyan"] | c.A_REVERSE | c.A_BOLD if i == sel else 0
			x = self.text(y, x, [(choices[i], attr), (" ", 0)], right)
		if hi < len(choices) - 1:
			self.put(y, x, "›", c.A_DIM, right + 1)

	def latest_message(self) -> tuple[str, str] | None:
		# The newest status message younger than 5 s.  Out: (level, text) or None.
		now = time.monotonic()
		candidates = list(self.radio.messages)
		if self.local_msg:
			candidates.append(self.local_msg)
		recent = [m for m in candidates if now - m[0] < 5.0]
		if not recent:
			return None
		t, level, text = max(recent, key=lambda m: m[0])
		return level, text

	def draw_help(self):
		# Help overlay listing all keys.
		c = self.c
		h, w = self.scr.getmaxyx()
		bw = min(self.W - 4, 76)
		bh = min(h - 2, len(HELP_LINES) + 4)
		y0, x0 = max(1, (h - bh) // 2), max(0, (self.W - bw) // 2)
		for row in range(y0, y0 + bh):
			self.put(row, x0, " " * bw, 0, x0 + bw)
		self.box(y0, x0, bh, bw, "keys", self.col["cyan"] | c.A_BOLD)
		for i, (keys, text) in enumerate(HELP_LINES[: bh - 4]):
			self.text(y0 + 1 + i, x0 + 2, [(f"{keys:<11}", self.col["cyan"] | c.A_BOLD), (text, 0)], x0 + bw - 1)
		self.put(y0 + bh - 2, x0 + 2, "Radio PTT held: keys locked except q. Any key closes.", c.A_DIM, x0 + bw - 1)

	# --- input handling -----------------------------------------------------------------------

	def say(self, level: str, text: str):
		# Show a local status message.  In: level, text.
		self.local_msg = (time.monotonic(), level, text)

	def ask(self, prompt: str, submit: Callable[[str], None], choices: list[str] | None = None,
			current: str | None = None):
		# Open the input line.  In: prompt text, function called with the entered text,
		# optional presets to pick with ←/→, the current value (preselected if a preset).
		# A preselected value is "fresh": the first typed character replaces it.
		text = current if choices and current in choices else ""
		self.input = {"prompt": prompt, "text": text, "submit": submit, "choices": choices or [],
			"fresh": bool(text)}

	def choice_index(self) -> int | None:
		# Index of the preset matching the input text (case-insensitive).  Out: index or None.
		inp = self.input
		lowered = [ch.lower() for ch in inp["choices"]]
		t = inp["text"].strip().lower()
		return lowered.index(t) if t in lowered else None

	def pick_choice(self, step: int):
		# Select the previous/next preset (wrapping) into the input text.  In: -1 or +1.
		inp = self.input
		n = len(inp["choices"])
		idx = self.choice_index()
		idx = (0 if step > 0 else n - 1) if idx is None else (idx + step) % n
		inp["text"], inp["fresh"] = inp["choices"][idx], True

	def handle_key(self, key: int):
		# Dispatch one key press.  In: curses key code.
		c = self.c
		now = time.monotonic()
		quit_keys = (ord("q"), ord("Q"), 3)
		if key == 27:			# ESC: leaves PTT mode, else ignored; what follows is
			self.ignore_until = now + 0.08	# ignored briefly (split escape sequences)
			if self.ptt_mode:
				self.leave_ptt_mode()
			return
		if now < self.ignore_until:
			return
		if key == c.KEY_RESIZE:
			c.update_lines_cols()
			self.scr.clear()		# repaint everything on the next refresh
			return
		if key == c.KEY_MOUSE:
			self.mouse_event()
			return
		if self.radio.state.radio_ptt:	# the radio's PTT is held: only quitting works
			if key in quit_keys:
				self.quit = True
			return
		if self.ptt_mode:
			if key == ord(" "):
				self.space_pressed(now)
			elif key in quit_keys:
				self.quit = True
			return
		if self.show_help:
			self.show_help = False
			return
		if self.input is not None:
			self.edit_input(key)
			return
		if key in quit_keys:
			self.quit = True
			return
		st = self.radio.state
		action = self.KEYMAP.get(key) or self.KEYMAP.get(chr(key) if 0 <= key < 256 else "")
		if action:
			if st.link != "up" and action not in ("help", "trace", "step_down", "step_up"):
				self.say("warn", "not connected to the radio")
				return
			try:
				getattr(self, "do_" + action)()
			except ValueError as e:
				self.say("error", str(e))

	def edit_input(self, key: int):
		# Edit the input line.  In: key code. Enter submits, empty Enter or Ctrl-C/Ctrl-G cancel.
		c = self.c
		inp = self.input
		if key in (10, 13, c.KEY_ENTER):
			self.input = None
			text = inp["text"].strip()
			if not text:
				self.say("info", "cancelled")
				return
			try:
				inp["submit"](text)
			except ValueError as e:
				self.say("error", str(e))
		elif key in (3, 7):
			self.input = None
			self.say("info", "cancelled")
		elif key in (c.KEY_LEFT, c.KEY_RIGHT) and inp["choices"]:
			self.pick_choice(-1 if key == c.KEY_LEFT else 1)
		elif key in (c.KEY_BACKSPACE, 127, 8):
			inp["text"] = "" if inp["fresh"] else inp["text"][:-1]
			inp["fresh"] = False
		elif key == 21:			# Ctrl-U clears the line
			inp["text"], inp["fresh"] = "", False
		elif 32 <= key < 127 and (len(inp["text"]) < 40 or inp["fresh"]):
			inp["text"] = chr(key) if inp["fresh"] else inp["text"] + chr(key)
			inp["fresh"] = False

	KEYMAP = {
		"KEY_UP": "tune_up", "+": "tune_up", "=": "tune_up",
		"KEY_DOWN": "tune_down", "-": "tune_down",
		"KEY_LEFT": "step_down", "[": "step_down", "KEY_RIGHT": "step_up", "]": "step_up",
		"KEY_PPAGE": "band_up", "KEY_NPAGE": "band_down",
		"f": "freq", "b": "band", "m": "mode", "\t": "vfo", "v": "swap", "a": "a_to_b",
		"A": "b_to_a", "s": "split", "p": "power", "t": "tuner", "T": "tune", "x": "ptt_mode",
		"g": "agc", "r": "preamp", "R": "att", "n": "nr", "N": "nb", "w": "narrow",
		"c": "raw", "d": "trace", "h": "help", "?": "help",
	}

	def resolve_keymap(self):
		# Replace curses key names in KEYMAP by their codes (done once at start).
		c = self.c
		self.KEYMAP = {(getattr(c, k) if k.startswith("KEY_") else k): v for k, v in self.KEYMAP.items()}

	# --- actions --------------------------------------------------------------------------------

	def submit(self, req: Request):
		# Queue a request with the radio.
		self.radio.submit(req)

	def active_freq(self) -> int:
		# Frequency of the active VFO.  Out: Hz; ValueError while unknown.
		st = self.radio.state
		f = st.get("freq_b" if st.side else "freq_a")
		if f is None:
			raise ValueError("frequency not known yet")
		return f

	def tune(self, direction: int):
		# Step the active VFO to the next step-grid point.  In: +1 or -1.
		st = self.radio.state
		step = TUNE_STEPS[self.step_idx]
		new = step_freq(self.active_freq(), step, direction)
		st.values["freq_b" if st.side else "freq_a"] = new	# optimistic, confirmed by the read
		self.submit(req_freq(st.side, new))

	def mouse_event(self):
		# Handle a mouse report: with --wheel tune a wheel notch tunes one step, all other
		# reports (and everything in PTT mode, while the radio's PTT is held, while the
		# input line or help is open) are dropped.
		c = self.c
		try:
			_, _, _, _, bstate = c.getmouse()	# also consumes the event
		except c.error:
			return
		if self.wheel != "tune" or self.ptt_mode or self.radio.state.radio_ptt \
				or self.input is not None or self.show_help or self.radio.state.link != "up":
			return
		if bstate & self.wheel_up:
			self.tune(+1)
		elif self.wheel_down and bstate & self.wheel_down:
			self.tune(-1)

	def do_tune_up(self): self.tune(+1)		# Up/+ key: tune up
	def do_tune_down(self): self.tune(-1)		# Down/- key: tune down

	def do_step_down(self):
		# Smaller tuning step.
		self.step_idx = max(0, self.step_idx - 1)

	def do_step_up(self):
		# Larger tuning step.
		self.step_idx = min(len(TUNE_STEPS) - 1, self.step_idx + 1)

	def do_band_up(self): self.submit(req_band_step(self.radio.state.side, True))	# PgUp
	def do_band_down(self): self.submit(req_band_step(self.radio.state.side, False))	# PgDn

	def do_freq(self):
		# Ask for a frequency for the active VFO.
		side = self.radio.state.side
		self.ask(f"frequency VFO {side_letter(side)} (14.074, 7074k, 145.5m)",
			lambda t: self.submit(req_freq(side, parse_freq(t))))

	def do_band(self):
		# Ask for a band: type it (20, 2m, 70cm, ...) or pick one with ←/→.
		st = self.radio.state
		side = st.side
		self.ask("band", lambda t: self.submit(req_band(side, parse_band(t))),
			[name for name, _ in BAND_SELECT], band_name(st.get("freq_b" if side else "freq_a")))

	def do_mode(self):
		# Ask for a mode: type it (usb, cw, data, ...) or pick one with ←/→.
		st = self.radio.state
		side = st.side
		self.ask("mode", lambda t: self.submit(req_mode(side, parse_mode(t))),
			MODE_CHOICES, st.get(f"mode_{'ab'[side]}"))

	def do_vfo(self):
		# Make the other VFO the operating side (VS).
		new = 1 - self.radio.state.side
		self.submit(req_simple(f"VS{new};", "VS;", f"VFO {side_letter(new)} active",
			refresh=("FT", "SH", "NA", "GT", "RL", "NL", "BC", "PA")))

	def do_swap(self):
		# Swap VFO A and B (SV).
		self.submit(req_simple("SV;", "FA;", "swap A↔B", refresh=("FB", "MD", "SH", "NA", "IF")))

	def do_a_to_b(self):
		# Copy VFO A to B (AB).
		self.submit(req_simple("AB;", "FB;", "copy A→B", refresh=("MD1", "SH1")))

	def do_b_to_a(self):
		# Copy VFO B to A (BA).
		self.submit(req_simple("BA;", "FA;", "copy B→A", refresh=("MD0", "SH0", "IF")))

	def do_split(self):
		# Toggle split (ST).
		on = not self.radio.state.get("split")
		self.submit(req_simple(f"ST{int(on)};", "ST;", f"split {'on' if on else 'off'}", refresh=("FT",)))

	def do_power(self):
		# Ask for the RF power; the allowed range depends on the reported amplifier.
		head = self.radio.state.get("power_head")
		if head not in POWER_HEADS:
			raise ValueError("power setting not read yet")
		name, lo, hi = POWER_HEADS[head]
		self.ask(f"RF power in W ({name}: {lo}–{hi})", lambda t: self.submit(req_power(head, self._int(t))))

	def _tuner_ids(self) -> tuple[str, str]:
		# Tuner P1/P2 as reported by AC (defaults: internal tuner).  Out: (p1, p2).
		st = self.radio.state
		return st.get("tuner_p1", "0"), st.get("tuner_p2", "0")

	def do_tuner(self):
		# Toggle the antenna tuner on/off.
		p1, p2 = self._tuner_ids()
		on = self.radio.state.get("tuner") != 1
		self.submit(req_tuner(p1, p2, 1 if on else 0))

	def do_tune(self):
		# Start a tune cycle (this transmits a carrier).
		p1, p2 = self._tuner_ids()
		self.submit(req_tuner(p1, p2, 3))
		self.say("warn", "tune cycle started – transmitting")

	def do_ptt_mode(self):
		# Enter PTT mode: SPACE now keys the transmitter while held.
		self.ptt_mode = True
		self.seen_cuts = self.radio.ptt_cuts

	def leave_ptt_mode(self):
		# Leave PTT mode, releasing PTT if keyed.
		self.ptt_release()
		self.ptt_mode = self.space_down = self.ptt_blocked = False
		self.say("info", "PTT mode off")

	def space_pressed(self, now: float):
		# SPACE in PTT mode: the first one keys PTT, later ones are auto-repeats of the held key.
		if self.space_down:
			self.space_repeats += 1
			self.space_last = now
			return
		self.space_down, self.space_first, self.space_last, self.space_repeats = True, now, now, 0
		if self.ptt_blocked:
			return
		if self.radio.state.link != "up":
			self.say("warn", "not connected to the radio")
			return
		self.radio.ptt_keepalive()
		self.submit(req_ptt(True))
		self.ptt_keyed = True

	def ptt_release(self):
		# Release PTT if we keyed it.
		if self.ptt_keyed:
			self.submit(req_ptt(False))
			self.ptt_keyed = False

	def check_ptt(self, now: float):
		# Called every loop: notice a released SPACE (auto-repeat stopped), PTT cuts by the
		# I/O thread (SWR, timeout, watchdog), and keep the watchdog fed while keyed.
		# Terminals report no key releases: SPACE counts as released when the next auto-repeat
		# does not arrive within ptt_first_gap (before the first repeat) or PTT_REPEAT_GAP.
		if self.radio.ptt_cuts != self.seen_cuts:
			self.seen_cuts = self.radio.ptt_cuts
			if self.ptt_keyed:
				self.ptt_keyed = False
				self.ptt_blocked = self.space_down
		if self.space_down:
			gap = self.ptt_first_gap if self.space_repeats == 0 else self.PTT_REPEAT_GAP
			if now - self.space_last > gap:
				self.space_down = self.ptt_blocked = False
				self.ptt_release()
		if self.ptt_keyed:
			self.radio.ptt_keepalive()

	def do_agc(self):
		# Cycle AGC: AUTO → FAST → MID → SLOW → AUTO.
		st = self.radio.state
		cur = st.get(f"agc_{'ab'[st.side]}", "AUTO")
		order = ["AUTO", "FAST", "MID", "SLOW"]
		cur = "AUTO" if cur.startswith("AUTO") or cur not in order else cur
		nxt = order[(order.index(cur) + 1) % len(order)]
		self.submit(req_simple(f"GT{st.side}{AGC_SET[nxt]};", f"GT{st.side};", f"AGC {nxt}"))

	def do_preamp(self):
		# Cycle the preamp/IPO setting of the active band group.
		st = self.radio.state
		group = preamp_group(self.active_freq())
		names = PREAMP_NAMES[group]
		nxt = ((st.get(f"preamp_{group}") or 0) + 1) % len(names)
		self.submit(req_simple(f"PA{group}{nxt};", f"PA{group};", f"preamp {names[nxt]}"))

	def do_att(self):
		# Toggle the attenuator.
		on = not self.radio.state.get("att")
		self.submit(req_simple(f"RA0{int(on)};", "RA0;", f"ATT {'on' if on else 'off'}"))

	LEVEL_CHOICES = ["off"] + [str(n) for n in range(1, 11)]

	def _level_text(self, key: str) -> str | None:
		# Current NR/NB level as a preset text.  In: state key.  Out: "off", "1".."10" or None.
		v = self.radio.state.get(key)
		return None if v is None else "off" if v == 0 else str(v)

	def do_nr(self):
		# Ask for the DNR level: off, 1-10.
		side = self.radio.state.side
		self.ask("noise reduction level",
			lambda t: self.submit(req_simple(f"RL{side}{self._int(t, 0, 10):02d};", f"RL{side};", "NR")),
			self.LEVEL_CHOICES, self._level_text(f"nr_{'ab'[side]}"))

	def do_nb(self):
		# Ask for the noise blanker level: off, 1-10.
		side = self.radio.state.side
		self.ask("noise blanker level",
			lambda t: self.submit(req_simple(f"NL{side}{self._int(t, 0, 10):03d};", f"NL{side};", "NB")),
			self.LEVEL_CHOICES, self._level_text(f"nb_{'ab'[side]}"))

	def do_narrow(self):
		# Toggle narrow.
		st = self.radio.state
		on = not st.get(f"narrow_{'ab'[st.side]}")
		self.submit(req_simple(f"NA{st.side}{int(on)};", f"NA{st.side};", f"narrow {'on' if on else 'off'}",
			refresh=(f"SH{st.side}",)))

	def do_raw(self):
		# Ask for a raw CAT command; replies are shown in the status line and the trace.
		def send(text: str):
			req = req_raw(text)
			req.done = threading.Event()
			self.submit(req)
			threading.Thread(target=self._report_raw, args=(req,), daemon=True).start()
		self.ask("raw CAT command (e.g. FA; VE0; RM6;)", send)

	def _report_raw(self, req: Request):
		# Wait for a raw request and show its replies.  In: request.
		if not req.done.wait(3.0):
			return
		if req.ok is None and not req.replies:
			self.say("warn", f"{req.cmd} → no answer")
		else:
			replies = " ".join(r + ";" for r in req.replies) or "(no reply – accepted)"
			self.say("error" if "?" in req.replies else "info", f"{req.cmd} → {replies}")

	def do_trace(self):
		# Toggle the CAT trace box.
		self.show_trace = not self.show_trace

	def do_help(self):
		# Show the help overlay.
		self.show_help = True

	@staticmethod
	def _int(text: str, lo: int | None = None, hi: int | None = None) -> int:
		# Parse an integer with an optional range.  In: text, limits.  Out: int; ValueError otherwise.
		t = text.strip().lower()
		try:
			v = 0 if t == "off" else int(t.removesuffix("w").strip())
		except ValueError:
			raise ValueError(f"not a number: {text!r}") from None
		if lo is not None and not lo <= v <= hi:
			raise ValueError(f"value must be {lo}–{hi}")
		return v

	def loop(self):
		# Main UI loop: redraw ~10 times per second and handle keys until q.
		# In PTT mode keys are read every 20 ms so a released SPACE is noticed quickly.
		self.resolve_keymap()
		last_draw = 0.0
		while not self.quit:
			now = time.monotonic()
			self.check_ptt(now)
			if now - last_draw >= 0.1:
				self.draw()
				last_draw = now
			self.scr.timeout(20 if self.ptt_mode else 100)
			key = self.scr.getch()
			handled = False
			while key != -1 and not self.quit:	# then drain everything typed meanwhile
				self.handle_key(key)
				handled = True
				self.scr.timeout(0)
				key = self.scr.getch()
			if handled:
				last_draw = 0.0			# show the effect of keys at once


WHEEL_MODES = ("off", "tune", "terminal")


def run_ui(radio: Radio, ptt_first_gap: float = 0.75, wheel: str = "off") -> int:
	# Start the I/O thread and the curses screen.  In: radio, SPACE release delay before the
	# first auto-repeat, mouse wheel handling (WHEEL_MODES).  Out: exit code.
	import curses
	ensure_ai_poll(radio)
	radio.ptt_watchdog = True
	io = threading.Thread(target=radio.run, name="cat-io", daemon=True)
	io.start()
	os.environ.setdefault("ESCDELAY", "25")
	for var in ("LINES", "COLUMNS"):	# exported sizes would stop curses from following resizes
		os.environ.pop(var, None)
	try:
		curses.wrapper(lambda scr: Screen(scr, radio, ptt_first_gap, wheel).loop())
	except KeyboardInterrupt:
		pass
	finally:
		radio.stop()
		io.join(timeout=3.0)
	return 0


# ---------------------------------------------------------------------------------------------
# Command-line mode
# ---------------------------------------------------------------------------------------------

CLI_HELP = """commands (executed in order, e.g. "freq 14.074 mode USB power 20"):
  freq F | fa F       set VFO A (MAIN) frequency: 14.074, 7074k, 145.5m, 14074000
  fb F                set VFO B (SUB) frequency
  mode M | modeb M    set mode of VFO A / B: LSB USB CW CW-L FM FM-N AM DATA-U ...
  band B              select band on VFO A: 160 80 60 40 30 20 17 15 12 10 6 4 air 2m 70cm
  bandup | banddown   band up / down on VFO A
  power W             RF power in watts (range depends on field head / SPA-1)
  split on|off        split
  vfo a|b             make VFO A or B the operating side
  swap | atob | btoa  swap A/B, copy A to B, copy B to A
  tuner on|off        antenna tuner
  tune                start a tune cycle (transmits) and wait for the result
  agc off|fast|mid|slow|auto, preamp 0-2, att on|off, nr 0-10, nb 0-10, narrow on|off
  status              print the decoded radio state
  meters              print the current meter readings
  raw CMD             send a CAT command (e.g. "FA;") and print the reply
PTT is not available from the command line."""


def cli_status(radio: Radio) -> list[str]:
	# Read the main state and format it as lines.  In: connected radio.  Out: lines to print.
	for cmd in ("FA;", "FB;", "MD0;", "MD1;", "VS;", "ST;", "FT;", "SH0;", "SH1;", "PC;", "AC;",
			"RI0;", "GT0;", "RL0;", "NL0;", "RA0;", "IF;", "VE0;"):
		radio.read(cmd)
	st = radio.state
	radio.read(f"PA{preamp_group(st.get('freq_a'))};")
	lines = []
	for i, s in enumerate("ab"):
		f, m = st.get(f"freq_{s}"), st.get(f"mode_{s}")
		flags = [x for x, on in (("active", st.side == i), ("TX", st.get("tx_side") == i)) if on]
		lines.append(f"VFO {'AB'[i]}  {fmt_mhz(f)} MHz  {band_name(f):<5} {m or '–':<8} "
			f"{width_hz(m, st.get(f'width_{s}')):<9} {' '.join(flags)}")
	head = st.get("power_head")
	pw = st.get("power_w")
	lines.append(f"power {'–' if pw is None else f'{pw:g} W'} ({POWER_HEADS.get(head, ('?',))[0]})   "
		f"split {'on' if st.get('split') else 'off'}   "
		f"state {['RX', 'TX', 'TX INHIBIT'][st.get('txrx')] if st.get('txrx') is not None else '?'}")
	tuner = {0: "off", 1: "on", 3: "tuning"}.get(st.get("tuner"), "?")
	g = preamp_group(st.get("freq_a"))
	pre = st.get(f"preamp_{g}")
	lines.append(f"tuner {tuner}   AGC {st.get('agc_a', '?')}   preamp "
		f"{PREAMP_NAMES[g][pre] if pre is not None else '?'}   ATT {'on' if st.get('att') else 'off'}   "
		f"NR {st.get('nr_a') or 'off'}   NB {st.get('nb_a') or 'off'}")
	if st.get("fw_0"):
		lines.append(f"firmware MAIN {st.get('fw_0')}")
	return lines


def cli_meters(radio: Radio) -> list[str]:
	# Read all meters once.  In: connected radio.  Out: lines to print.
	radio.read("SM0;")
	for n in "345678":
		radio.read(f"RM{n};")
	lines = []
	for name in ("S", "COMP", "ALC", "PO", "SWR", "IDD", "VDD"):
		raw, _, _ = radio.state.meter(name)
		lines.append(f"{name:<5} {'–' if raw is None else f'{raw:3d}  {meter_text(name, raw)}'}")
	return lines


def cli_tune(radio: Radio) -> tuple[bool, str]:
	# Start a tune cycle and wait for it to finish (max 30 s).  Out: (ok, text).
	ac = radio.read("AC;")
	p1, p2 = (ac[2], ac[3]) if ac else ("0", "0")
	if radio.execute(req_tuner(p1, p2, 3)) is False:
		return False, "tune refused"
	start = time.monotonic()
	seen_tuning = False
	while time.monotonic() - start < 30:
		radio.read("RI0;")
		radio.read("AC;")
		radio.read("RM6;")
		if radio.state.get("tuning") or radio.state.get("tuner") == 3:
			seen_tuning = True
		elif seen_tuning or time.monotonic() - start > 3:
			break
		time.sleep(0.2)
	st = radio.state
	if not seen_tuning:
		return False, "the tuner did not start tuning"
	if st.get("tuning"):
		return False, "tuning still running after 30 s"
	return not st.get("hi_swr"), "tune: " + (st.tune_result or ("HI-SWR" if st.get("hi_swr") else "done"))


def run_cli(radio: Radio, words: list[str]) -> int:
	# Execute command-line actions in order.  In: radio, words.  Out: exit code (0 ok, 1 error).
	try:
		if not radio.connect():
			print(f"error: the radio does not answer on {radio.link.port}", file=sys.stderr)
			return 1
	except (serial.SerialException, OSError) as e:
		print(f"error: cannot open {radio.link.port}: {e}", file=sys.stderr)
		return 1
	failed = False
	try:
		i = 0
		while i < len(words):
			verb = words[i].lower()
			arg = words[i + 1] if i + 1 < len(words) else None
			needs_arg = verb in ("freq", "fa", "fb", "mode", "modeb", "band", "power", "split", "vfo",
				"tuner", "agc", "preamp", "att", "nr", "nb", "narrow", "raw")
			if needs_arg and arg is None:
				raise ValueError(f"{verb} needs a value")
			i += 2 if needs_arg else 1
			out, req = None, None
			if verb in ("freq", "fa", "fb"):
				req = req_freq(1 if verb == "fb" else 0, parse_freq(arg))
			elif verb in ("mode", "modeb"):
				req = req_mode(1 if verb == "modeb" else 0, parse_mode(arg))
			elif verb == "band":
				req = req_band(0, parse_band(arg))
			elif verb in ("bandup", "banddown"):
				req = req_band_step(0, verb == "bandup")
			elif verb == "power":
				pc = radio.read("PC;")
				if pc is None:
					raise ValueError("cannot read the power setting")
				req = req_power(pc[2], int(arg.lower().removesuffix("w")))
			elif verb == "split":
				req = req_simple(f"ST{int(parse_onoff(arg))};", "ST;", "split")
			elif verb == "vfo":
				if arg.lower() not in ("a", "b"):
					raise ValueError("vfo needs a or b")
				req = req_simple(f"VS{'ab'.index(arg.lower())};", "VS;", "VFO select")
			elif verb == "swap":
				req = req_simple("SV;", "FA;", "swap")
			elif verb == "atob":
				req = req_simple("AB;", "FB;", "copy A→B")
			elif verb == "btoa":
				req = req_simple("BA;", "FA;", "copy B→A")
			elif verb == "tuner":
				ac = radio.read("AC;")
				p1, p2 = (ac[2], ac[3]) if ac else ("0", "0")
				req = req_tuner(p1, p2, int(parse_onoff(arg)))
			elif verb == "tune":
				ok, out = cli_tune(radio)
				failed |= not ok
			elif verb == "agc":
				if arg.upper() not in AGC_SET:
					raise ValueError(f"agc: one of {' '.join(AGC_SET).lower()}")
				req = req_simple(f"GT0{AGC_SET[arg.upper()]};", "GT0;", "AGC")
			elif verb == "preamp":
				g = preamp_group(radio.state.get("freq_a") or _freq_a(radio))
				v = int(arg)
				if not 0 <= v < len(PREAMP_NAMES[g]):
					raise ValueError(f"preamp: 0–{len(PREAMP_NAMES[g]) - 1} on this band")
				req = req_simple(f"PA{g}{v};", f"PA{g};", "preamp")
			elif verb == "att":
				req = req_simple(f"RA0{int(parse_onoff(arg))};", "RA0;", "attenuator")
			elif verb in ("nr", "nb"):
				v = int(arg)
				if not 0 <= v <= 10:
					raise ValueError(f"{verb}: 0–10")
				req = req_simple(f"RL0{v:02d};", "RL0;", "NR") if verb == "nr" else \
					req_simple(f"NL0{v:03d};", "NL0;", "NB")
			elif verb == "narrow":
				req = req_simple(f"NA0{int(parse_onoff(arg))};", "NA0;", "narrow")
			elif verb == "status":
				out = "\n".join(cli_status(radio))
			elif verb == "meters":
				out = "\n".join(cli_meters(radio))
			elif verb == "raw":
				req = req_raw(arg)
			else:
				raise ValueError(f"unknown command {verb!r} (see --help)")
			if req is not None:
				ok = radio.execute(req)
				if req.raw:
					out = " ".join(r + ";" for r in req.replies) or ("(no reply)" if ok else "(no answer)")
					failed |= ok is False
				elif ok is False:
					out, failed = f"refused: {req.cmd} ({req.label})", True
				elif ok is None:
					out, failed = f"no answer after {req.cmd}", True
			if out:
				print(out)
	except ValueError as e:
		print(f"error: {e}", file=sys.stderr)
		failed = True
	except (serial.SerialException, OSError) as e:
		print(f"error: connection lost: {e}", file=sys.stderr)
		failed = True
	finally:
		radio.link.close()
	return 1 if failed else 0


def _freq_a(radio: Radio) -> int | None:
	# Read the VFO A frequency.  In: radio.  Out: Hz or None.
	radio.read("FA;")
	return radio.state.get("freq_a")


# ---------------------------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------------------------

def list_ports() -> str:
	# Describe the available serial ports.  Out: text, one port per line.
	ports = sorted(serial.tools.list_ports.comports(), key=lambda p: p.device)
	if not ports:
		return "no serial ports found"
	lines = []
	for p in ports:
		desc = " ".join(x for x in (p.description, p.interface) if x and x != "n/a")
		hint = ""
		if "CP210" in (p.description or "") or (p.vid, p.pid) == (0x10C4, 0xEA70):
			hint = "  <- CP2105: Enhanced port is CAT-1, Standard port is CAT-2"
		lines.append(f"  {p.device:<20} {desc}{hint}")
	return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
	# Parse the command line and run the UI or the command-line actions.  Out: exit code.
	ap = argparse.ArgumentParser(
		prog="ftxcli", formatter_class=argparse.RawDescriptionHelpFormatter,
		description="Monitor and control a Yaesu FTX-1 through its CAT port. Without commands, "
			"a full-screen status and control view starts.",
		epilog=CLI_HELP)
	ap.add_argument("-p", "--port", default=os.environ.get("FTXCLI_PORT"),
		help="serial port, e.g. /dev/ttyUSB0 or COM5 (default: $FTXCLI_PORT)")
	ap.add_argument("-b", "--baud", type=int, default=DEFAULT_BAUD, choices=BAUD_RATES,
		help=f"baud rate as set in the radio menu CAT-1 RATE (default {DEFAULT_BAUD})")
	ap.add_argument("--stopbits", type=int, default=DEFAULT_STOPBITS, choices=(1, 2),
		help=f"stop bits as set in the radio menu (default {DEFAULT_STOPBITS})")
	ap.add_argument("--no-ai", action="store_true",
		help="do not switch on auto-information; poll everything instead")
	ap.add_argument("--ptt-timeout", type=float, default=60.0, metavar="S",
		help="release CAT PTT after this many seconds (default 60)")
	ap.add_argument("--ptt-hold", type=float, default=0.75, metavar="S",
		help="PTT mode: SPACE counts as released if its first auto-repeat does not arrive "
			"within S seconds; set it a little above your keyboard repeat delay (default 0.75)")
	ap.add_argument("--wheel", choices=WHEEL_MODES, default=os.environ.get("FTXCLI_WHEEL", "off"),
		help="mouse wheel: off = ignored, tune = tunes one step per notch, terminal = left to "
			"the terminal, which may turn it into Up/Down keys (default off, or $FTXCLI_WHEEL)")
	ap.add_argument("--list", action="store_true", help="list serial ports and exit")
	ap.add_argument("--version", action="version", version=f"ftxcli {VERSION}")
	ap.add_argument("commands", nargs=argparse.REMAINDER, help="commands, see below")
	args = ap.parse_args(argv)
	if args.list:
		print(list_ports())
		return 0
	if not args.port:
		print("No port given (--port or $FTXCLI_PORT). Available ports:\n" + list_ports(), file=sys.stderr)
		return 2
	if not 5 <= args.ptt_timeout <= 600:
		ap.error("--ptt-timeout must be 5–600 s")
	if not 0.2 <= args.ptt_hold <= 2.0:
		ap.error("--ptt-hold must be 0.2–2 s")
	if args.wheel not in WHEEL_MODES:
		ap.error(f"--wheel / $FTXCLI_WHEEL must be one of {', '.join(WHEEL_MODES)}")
	radio = Radio(args.port, args.baud, args.stopbits, use_ai=not args.no_ai and not args.commands,
		ptt_timeout=args.ptt_timeout)
	if args.commands:
		return run_cli(radio, args.commands)
	locale.setlocale(locale.LC_ALL, "")
	return run_ui(radio, args.ptt_hold, args.wheel)


if __name__ == "__main__":
	sys.exit(main())
