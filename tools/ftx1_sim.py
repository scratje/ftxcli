#!/usr/bin/env python3
"""
ftx1_sim – a small FTX-1 CAT simulator on a pseudo terminal, for testing ftxcli without a radio.

Usage:
	tools/ftx1_sim.py [--link PATH]       creates a pty and a symlink PATH to it (default /tmp/ftx1sim)
	ftxcli.py --port /tmp/ftx1sim
	kill -USR1 <pid>                       simulate pulling the USB cable for 3 s
	kill -USR2 <pid>                       toggle a bad antenna (SWR about 4:1 in TX)
	kill -HUP <pid>                        toggle the radio's own PTT (held / released)

Implements the commands ftxcli uses, following the CAT manual's formats. Out-of-range or unknown
commands are answered with "?;". Linux/macOS only.

Change log:
	2026-12-09  Initial version.
"""

import argparse
import os
import random
import re
import signal
import time
import tty

MODES = "123456789ABCDEFHI"


class Sim:
	"""Simulated radio state and command handling."""

	def __init__(self):
		# Start with a plausible state: 40 m on A, 2 m on B, SPA-1 at 50 W.
		self.v = {
			"FA": 7_074_000, "FB": 144_300_000, "MD0": "2", "MD1": "4", "VS": 0, "ST": 0, "FT": 0,
			"PC": ("2", 50), "AC": ["0", "0", 1], "TX": 0, "SH0": 0, "SH1": 0, "NA0": 0, "NA1": 0,
			"GT0": 4, "GT1": 4, "PA0": 1, "PA1": 0, "PA2": 0, "RA0": 0, "RL0": 0, "RL1": 0,
			"NL0": 0, "NL1": 0, "BC0": 0, "BC1": 0, "LK": 0, "AI": 0,
		}
		self.tune_until = 0.0
		self.bad_swr = False		# bad antenna: high SWR and hi-SWR flag while transmitting
		self.radio_ptt = False		# the radio's own PTT is held
		self.out: list[str] = []

	def txrx(self) -> int:
		# 1 while transmitting (CAT TX or tuning).
		return 1 if self.v["TX"] == 1 or self.radio_ptt or time.monotonic() < self.tune_until else 0

	def ai(self, msg: str):
		# Queue an auto-information message if AI is on.
		if self.v["AI"]:
			self.out.append(msg + ";")

	def answer(self, code: str, p: str) -> str | None:
		# Build the read answer for a command.  In: code, read parameters.  Out: answer or None.
		v = self.v
		match code:
			case "FA" | "FB" if p == "":
				return f"{code}{v[code]:09d}"
			case "MD" | "SH" | "NA" | "GT" | "RL" | "NL" | "BC" if p in ("0", "1"):
				val = v[code + p]
				fmt = {"MD": "{}", "SH": "0{:02d}", "NA": "{}", "GT": "{}", "RL": "{:02d}",
					"NL": "{:03d}", "BC": "{}"}[code]
				if code == "GT":
					val = 5 if val == 4 else val	# AUTO reads back as AUTO-MID
				return f"{code}{p}{fmt.format(val)}"
			case "PA" if p in ("0", "1", "2"):
				return f"PA{p}{v['PA' + p]}"
			case "RA" if p == "0":
				return f"RA0{v['RA0']}"
			case "TX" if p == "":
				return "TX2" if self.radio_ptt else f"TX{v['TX']}"
			case "VS" | "ST" | "FT" | "LK" | "AI" if p == "":
				return f"{code}{v[code]}"
			case "PC" if p == "":
				return f"PC{v['PC'][0]}{v['PC'][1]:03d}"
			case "AC" if p == "":
				tuning = time.monotonic() < self.tune_until
				return f"AC{v['AC'][0]}{v['AC'][1]}{3 if tuning else v['AC'][2]}"
			case "RI" if p == "0":
				tuning = int(time.monotonic() < self.tune_until)
				hi = int(self.bad_swr and self.txrx() == 1)
				return f"RI0{hi}0{self.txrx()}0{tuning}0{random.randint(0, 1)}"
			case "SM" if p == "0":
				return f"SM0{0 if self.txrx() else random.randint(40, 140):03d}"
			case "RM" if p in "345678" and len(p) == 1:
				tx = self.txrx()
				swr = 180 if self.bad_swr else 40 if self.v["AC"][2] else 110
				val = {"3": 30, "4": 60, "5": 150, "6": swr, "7": 120, "8": 210}[p]
				if p != "8" and not tx:
					val = 0
				return f"RM{p}{max(0, min(255, val + random.randint(-8, 8) * tx)):03d}000"
			case "IF" if p == "":
				return f"IF00000{v['FA']:09d}+000000{v['MD0']}00000"
			case "ID" if p == "":
				return "ID0840"
			case "VE" if p in "012345" and len(p) == 1:
				return f"VE{p}0108"
		return None

	def handle(self, cmd: str) -> str | None:
		# Execute one command.  In: command without ';'.  Out: reply text or None.
		code, p = cmd[:2].upper(), cmd[2:]
		reply = self.answer(code, p)
		if reply is not None:
			return reply + ";"
		v = self.v
		try:
			match code:
				case "FA" | "FB" if re.fullmatch(r"\d{9}", p) and 30_000 <= int(p) <= 470_000_000:
					v[code] = int(p)
				case "MD" if len(p) == 2 and p[0] in "01" and p[1] in MODES:
					v["MD" + p[0]] = p[1]
				case "SH" if re.fullmatch(r"[01]0\d\d", p) and int(p[2:]) <= 23:
					v["SH" + p[0]] = int(p[2:])
				case "NA" | "BC" if re.fullmatch(r"[01][01]", p):
					v[code + p[0]] = int(p[1])
				case "GT" if re.fullmatch(r"[01][0-4]", p):
					v["GT" + p[0]] = int(p[1])
				case "RL" if re.fullmatch(r"[01]\d\d", p) and int(p[1:]) <= 10:
					v["RL" + p[0]] = int(p[1:])
				case "NL" if re.fullmatch(r"[01]\d{3}", p) and int(p[1:]) <= 10:
					v["NL" + p[0]] = int(p[1:])
				case "PA" if re.fullmatch(r"0[0-2]|[12][01]", p):
					v["PA" + p[0]] = int(p[1])
				case "RA" if re.fullmatch(r"0[01]", p):
					v["RA0"] = int(p[1])
				case "VS" | "ST" | "FT" | "LK" | "AI" if p in ("0", "1"):
					v[code] = int(p)
				case "TX" if p in ("0", "1"):
					v["TX"] = int(p)
				case "PC" if re.fullmatch(r"[12]\d{3}", p) and p[0] == v["PC"][0]:
					lo, hi = (5, 10) if p[0] == "1" else (5, 100)
					if not lo <= int(p[1:]) <= hi:
						return "?;"
					v["PC"] = (p[0], int(p[1:]))
				case "AC" if re.fullmatch(r"[01][02][013]", p):
					if p[2] == "3":
						self.tune_until = time.monotonic() + 2.5
						v["AC"][2] = 1
					else:
						v["AC"][2] = int(p[2])
				case "BS" if re.fullmatch(r"[01]\d\d", p) and int(p[1:]) <= 14:
					mhz = [1.84, 3.6, 5.36, 7.074, 10.136, 14.074, 18.1, 21.074, 24.915, 28.074,
						50.313, 70.2, 118.0, 145.5, 433.5][int(p[1:])]
					v["FA" if p[0] == "0" else "FB"] = round(mhz * 1e6)
				case "BU" | "BD" if p in ("0", "1"):
					key = "FA" if p == "0" else "FB"
					v[key] += 1_000_000 if code == "BU" else -1_000_000
				case "SV" if p == "":
					v["FA"], v["FB"] = v["FB"], v["FA"]
					v["MD0"], v["MD1"] = v["MD1"], v["MD0"]
				case "AB" if p == "":
					v["FB"], v["MD1"] = v["FA"], v["MD0"]
				case "BA" if p == "":
					v["FA"], v["MD0"] = v["FB"], v["MD1"]
				case _:
					return "?;"
		except (ValueError, KeyError):
			return "?;"
		if code in ("FA", "BS", "BU", "SV", "BA"):
			self.ai(f"FA{v['FA']:09d}")
		return None


def make_pty(link: str) -> int:
	# Create a pty in raw mode and point the symlink at it.  In: link path.  Out: master fd.
	master, slave = os.openpty()
	tty.setraw(slave)
	name = os.ttyname(slave)
	if os.path.islink(link):
		os.unlink(link)
	os.symlink(name, link)
	print(f"ftx1_sim: {link} -> {name}", flush=True)
	return master


def main():
	# Serve CAT commands on the pty until interrupted.
	ap = argparse.ArgumentParser(description="FTX-1 CAT simulator")
	ap.add_argument("--link", default="/tmp/ftx1sim")
	ap.add_argument("--drift", action="store_true", help="move VFO A by 10 Hz every second (AI test)")
	args = ap.parse_args()
	sim = Sim()
	unplug = {"flag": False}
	signal.signal(signal.SIGUSR1, lambda *_: unplug.update(flag=True))
	signal.signal(signal.SIGUSR2, lambda *_: setattr(sim, "bad_swr", not sim.bad_swr))
	signal.signal(signal.SIGHUP, lambda *_: setattr(sim, "radio_ptt", not sim.radio_ptt))
	master = make_pty(args.link)
	buf = b""
	last_drift = time.monotonic()
	print(f"ftx1_sim: pid {os.getpid()}; kill -USR1 to simulate a USB unplug", flush=True)
	try:
		while True:
			if unplug["flag"]:
				unplug["flag"] = False
				os.close(master)
				os.unlink(args.link)
				print("ftx1_sim: unplugged", flush=True)
				time.sleep(3)
				sim.v["AI"] = 0			# a fresh connection, as after power-up
				master = make_pty(args.link)
				buf = b""
			import select
			r, _, _ = select.select([master], [], [], 0.05)
			if r:
				try:
					buf += os.read(master, 1024)
				except OSError:
					time.sleep(0.05)
					continue
				*cmds, buf = buf.split(b";")
				for c in cmds:
					c = c.decode("ascii", "replace").strip()
					if c:
						reply = sim.handle(c)
						if reply:
							sim.out.append(reply)
			if args.drift and time.monotonic() - last_drift > 1.0:
				last_drift = time.monotonic()
				sim.v["FA"] += 10
				sim.ai(f"FA{sim.v['FA']:09d}")
			if sim.out:
				os.write(master, "".join(sim.out).encode())
				sim.out.clear()
	except KeyboardInterrupt:
		pass
	finally:
		if os.path.islink(args.link):
			os.unlink(args.link)


if __name__ == "__main__":
	main()
