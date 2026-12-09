"""
Tests for ftxcli: parsers, CAT decoders and command builders, plus command-line runs against the
simulator in tools/ftx1_sim.py (Linux/macOS).  Run:  python3 -m unittest discover -s tests

Change log:
	2026-12-09  Initial version.
"""

import os
import subprocess
import sys
import tempfile
import time
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import ftxcli  # noqa: E402


class ParserTests(unittest.TestCase):
	"""Typed input: frequencies, modes, bands."""

	def test_freq(self):
		# Units and unit-less heuristics.
		cases = {"14.074": 14_074_000, "7074k": 7_074_000, "7074.5 kHz": 7_074_500,
			"145.5m": 145_500_000, "14074000": 14_074_000, "7074": 7_074_000, "50": 50_000_000,
			"14,074": 14_074_000, "430.1MHz": 430_100_000, "137000hz": 137_000}
		for text, hz in cases.items():
			self.assertEqual(ftxcli.parse_freq(text), hz, text)
		for bad in ("", "abc", "999m", "10hz", "1.2.3"):
			with self.assertRaises(ValueError, msg=bad):
				ftxcli.parse_freq(bad)

	def test_step_freq(self):
		# Up and down snap to the step grid; on-grid values move one full step; range is clamped.
		f = ftxcli.step_freq
		self.assertEqual(f(7_074_000, 1000, +1), 7_075_000)
		self.assertEqual(f(7_074_000, 1000, -1), 7_073_000)
		self.assertEqual(f(7_074_300, 1000, +1), 7_075_000)
		self.assertEqual(f(7_074_300, 1000, -1), 7_074_000)
		self.assertEqual(f(14_074_010, 10, -1), 14_074_000)
		self.assertEqual(f(30_000, 1000, -1), ftxcli.FREQ_MIN)
		self.assertEqual(f(470_000_000, 1_000_000, +1), ftxcli.FREQ_MAX)

	def test_mode(self):
		# Manual names and aliases.
		self.assertEqual(ftxcli.parse_mode("usb"), "USB")
		self.assertEqual(ftxcli.parse_mode("cw"), "CW-U")
		self.assertEqual(ftxcli.parse_mode("data-u"), "DATA-U")
		self.assertEqual(ftxcli.parse_mode("DATA"), "DATA-U")
		self.assertEqual(ftxcli.parse_mode("nfm"), "FM-N")
		with self.assertRaises(ValueError):
			ftxcli.parse_mode("SSB")

	def test_band(self):
		# Band names, bare numbers and MHz.
		self.assertEqual(ftxcli.parse_band("20"), 5)
		self.assertEqual(ftxcli.parse_band("20m"), 5)
		self.assertEqual(ftxcli.parse_band("2m"), 13)
		self.assertEqual(ftxcli.parse_band("70cm"), 14)
		self.assertEqual(ftxcli.parse_band("160"), 0)
		self.assertEqual(ftxcli.parse_band("air"), 12)
		with self.assertRaises(ValueError):
			ftxcli.parse_band("11m")


class DecoderTests(unittest.TestCase):
	"""Answers in the manual's formats decode; malformed ones raise ValueError."""

	def test_examples(self):
		# One answer per decoded command.
		d = ftxcli.decode
		self.assertEqual(d("FA014250000"), {"freq_a": 14_250_000})
		self.assertEqual(d("FB144275000"), {"freq_b": 144_275_000})
		self.assertEqual(d("MD01"), {"mode_a": "LSB"})
		self.assertEqual(d("MD1C"), {"mode_b": "DATA-U"})
		self.assertEqual(d("SH0013"), {"width_a": 13})
		self.assertEqual(d("GT05"), {"agc_a": "AUTO-M"})
		self.assertEqual(d("PA02"), {"preamp_0": 2})
		self.assertEqual(d("PC2050"), {"power_head": "2", "power_w": 50.0})
		self.assertEqual(d("AC001"), {"tuner_p1": "0", "tuner_p2": "0", "tuner": 1})
		self.assertEqual(d("RM6041000"), {"meter:SWR": 41})
		self.assertEqual(d("SM0130"), {"meter:S": 130})
		self.assertEqual(d("RL003"), {"nr_a": 3})
		self.assertEqual(d("NL0005"), {"nb_a": 5})
		self.assertEqual(d("ST1"), {"split": True})
		self.assertEqual(d("TX2"), {"tx_set": 2})
		self.assertEqual(d("ID0840"), {"id": "0840"})
		ri = d("RI00010100")
		self.assertEqual((ri["txrx"], ri["tuning"], ri["hi_swr"]), (1, True, False))
		info = d("IF00000014074000-012010200000")
		self.assertEqual(info["freq_a"], 14_074_000)
		self.assertEqual(info["clar_a"], -120)
		self.assertTrue(info["rxclar_a"])
		self.assertEqual(info["mode_a"], "USB")
		self.assertEqual(d("XY123"), {})		# not decoded, not an error

	def test_malformed(self):
		# Wrong lengths and values are rejected.
		for bad in ("FA14250000", "MD0G", "MD2", "RI0001", "SM01300", "PC3050", "GT07", "TX3",
				"IF00000014074000+0120102000"):
			with self.assertRaises((ValueError, IndexError), msg=bad):
				ftxcli.decode(bad)


class BuilderTests(unittest.TestCase):
	"""Set commands use the manual's formats and reject out-of-range values."""

	def test_requests(self):
		# Formats and the confirming reads.
		r = ftxcli.req_freq(0, 14_074_000)
		self.assertEqual((r.cmd, r.sync), ("FA014074000;", "FA;"))
		self.assertEqual(ftxcli.req_freq(1, 145_500_000).cmd, "FB145500000;")
		self.assertEqual(ftxcli.req_mode(0, "CW-U").cmd, "MD03;")
		self.assertEqual(ftxcli.req_band(0, 5).cmd, "BS005;")
		self.assertEqual(ftxcli.req_power("2", 50).cmd, "PC2050;")
		self.assertEqual(ftxcli.req_power("1", 10).cmd, "PC1010;")
		self.assertEqual(ftxcli.req_tuner("0", "0", 3).cmd, "AC003;")
		self.assertEqual(ftxcli.req_ptt(True).cmd, "TX1;")
		self.assertEqual(ftxcli.req_raw("fa").cmd, "fa;")
		with self.assertRaises(ValueError):
			ftxcli.req_power("1", 20)		# field head: 5-10 W
		with self.assertRaises(ValueError):
			ftxcli.req_freq(0, 20_000)
		with self.assertRaises(ValueError):
			ftxcli.req_raw("F;")

	def test_meters(self):
		# Conversions stay within sensible bounds.
		self.assertEqual(ftxcli.meter_text("SWR", 0), "~1.0:1")
		self.assertEqual(ftxcli.meter_level("SWR", 200), 2)
		self.assertEqual(ftxcli.meter_text("S", ftxcli.S9_RAW), "~S9")
		self.assertEqual(ftxcli.meter_text("S", 255), "~S9+60")
		self.assertEqual(ftxcli.band_name(14_074_000), "20m")
		self.assertEqual(ftxcli.band_name(15_000_000), "GEN")


class TraceTests(unittest.TestCase):
	"""Trace descriptions and folding."""

	def test_describe(self):
		# Answers and set commands get readable descriptions.
		self.assertEqual(ftxcli.describe("FA014074000;"), "frequency MAIN: 14.074000 MHz")
		self.assertEqual(ftxcli.describe("MD02"), "mode A: USB")
		self.assertEqual(ftxcli.describe("RM6041000"), "SWR meter: 41 = ~1.4:1")
		self.assertEqual(ftxcli.describe("RI00010100"), "radio information: TX, tuning")
		self.assertEqual(ftxcli.describe("BS005;"), "band select A: 20m")
		self.assertEqual(ftxcli.describe("SV;"), "swap VFO")

	def test_folding(self):
		# Repeats fold, changes add lines, alternation becomes one toggling line, meters fold.
		r = ftxcli.Radio("/dev/null")
		log = r._log
		for _ in range(5):
			log("FA;", "FA014074000;", "read", "f")
		self.assertEqual((len(r.trace), r.trace[-1].count), (1, 5))
		log("FA;", "FA014075000;", "read", "f")		# a change: new line
		self.assertEqual(len(r.trace), 2)
		for reply in ("RI00000001;", "RI00000000;", "RI00000001;", "RI00000000;", "RI00000001;"):
			log("RI0;", reply, "read", "ri")
		self.assertEqual(len(r.trace), 4)			# two lines, the second one toggling
		self.assertEqual(r.trace[-1].toggles, 4)		# 1→0→1→0→1
		for v in range(3):
			log("RM5;", f"RM5{v:03d}000;", "read", "po")
		self.assertEqual((len(r.trace), r.trace[-1].reply), (5, "RM5002000;"))
		log("FA014076000;", "ok", "set", "f")
		log("FA;", "FA014076000;", "read", "f", confirm=True)	# confirmation: no new line
		log("FA014077000;", "ok", "set", "f")			# tuning step: folds into the set
		self.assertEqual(len(r.trace), 6)
		self.assertEqual((r.trace[-1].sent, r.trace[-1].count), ("FA014077000;", 2))


class MeterTests(unittest.TestCase):
	"""TX meter bars and peak hold after PTT release."""

	def test_tx_meters_return_to_zero(self):
		# PO reads 0 at once after TX ends, its peak marker only lingers briefly.
		st = ftxcli.RadioState()
		now = time.monotonic()
		st.apply({"tx_set": 1}, now - 1.0)
		st.apply({"meter:PO": 200}, now - 0.5)
		st.apply({"meter:VDD": 210}, now - 0.5)
		self.assertEqual(st.meter("PO")[:2], (200, 200))
		st.apply({"tx_set": 0}, now)
		self.assertEqual(st.meter("PO"), (0, 200, False))
		self.assertEqual(st.meter("VDD")[0], 210)		# RX meters keep their reading
		st.tx_end = now - 1.0
		self.assertEqual(st.meter("PO"), (0, 0, False))


class FakeLink:
	"""Stands in for CatLink: records writes; an optional radio function returns the replies
	to each command (list of messages without ';')."""
	port, baud, is_open = "fake", 38400, True

	def __init__(self, radio=None):
		self.sent, self.inbox, self.radio = [], [], radio

	def write(self, cmd):
		self.sent.append(cmd)
		if self.radio:
			self.inbox += self.radio(cmd)

	def read(self, timeout):
		out, self.inbox = self.inbox, []
		return out


class FakeTx:
	"""Minimal radio for PTT tests: TX state, SWR in TX, optional stray '?' after TX1."""

	def __init__(self, swr_raw=150, stray_refusal=False, ignore_tx0=0):
		self.tx, self.swr_raw = 0, swr_raw
		self.stray_refusal = stray_refusal	# answer '?' before the TX read-back (misattributed)
		self.ignore_tx0 = ignore_tx0		# number of TX0 commands that have no effect

	def __call__(self, cmd):
		# Replies to one command.
		if cmd == "TX1;":
			self.tx = 1
			return ["?"] if self.stray_refusal else []
		if cmd == "TX0;":
			if self.ignore_tx0:
				self.ignore_tx0 -= 1
			else:
				self.tx = 0
			return []
		if cmd == "TX;":
			return [f"TX{self.tx}"]
		if cmd == "RM6;":
			return [f"RM6{self.swr_raw if self.tx else 0:03d}000"]
		return []


class PttSafetyTests(unittest.TestCase):
	"""PTT is cut on high SWR, by the timeout and by the keyboard watchdog, every time."""

	def radio(self, fake=None, keyed: bool = True) -> ftxcli.Radio:
		# A radio on a fake link, with CAT PTT held by our bookkeeping if keyed.
		r = ftxcli.Radio("fake")
		r.link = FakeLink(fake)
		r.READ_TIMEOUT = r.SET_WINDOW = 0.02
		if keyed:
			r.state.ptt_deadline = time.monotonic() + 60
			r._ptt_alive = time.monotonic()
		return r

	def key(self, r: ftxcli.Radio):
		# Key CAT PTT through the request queue, as the UI does.
		r.submit(ftxcli.req_ptt(True))
		r._service()

	def test_swr_meter_cut(self):
		# SWR above 3:1 cuts at once; below it does not; the confirmed TX0 goes out next.
		r = self.radio()
		r._check_swr({"meter:SWR": 60})			# ~1.6:1
		self.assertEqual(r.ptt_cuts, 0)
		r._check_swr({"meter:SWR": 150})		# ~3.5:1
		self.assertEqual(r.ptt_cuts, 1)
		self.assertIsNone(r.state.ptt_deadline)
		r._service()
		self.assertEqual(r.link.sent[:2], ["TX0;", "TX;"])

	def test_hi_swr_flag_cut(self):
		# The radio's hi-SWR flag cuts as well.
		r = self.radio()
		r._check_swr({"hi_swr": True, "txrx": 1})
		self.assertEqual(r.ptt_cuts, 1)

	def test_not_our_ptt(self):
		# Without CAT PTT (e.g. the radio's own PTT or a tune cycle) nothing is cut.
		r = self.radio(keyed=False)
		r._check_swr({"meter:SWR": 200, "hi_swr": True})
		self.assertEqual((r.link.sent, r.ptt_cuts), ([], 0))

	def test_cut_on_every_press(self):
		# Regression: the cut must work on every press, not only the first.
		fake = FakeTx()
		r = self.radio(fake, keyed=False)
		for n in range(1, 4):
			self.key(r)
			self.assertEqual(fake.tx, 1)
			r.read("RM6;")				# high SWR reading
			self.assertEqual(r.ptt_cuts, n)
			r._service()				# confirmed TX0
			self.assertEqual(fake.tx, 0, f"press {n}")

	def test_misattributed_refusal(self):
		# Regression: a stray '?' taken as refusal of TX1 must not switch the protection off
		# while the radio reports CAT TX on.
		fake = FakeTx(stray_refusal=True)
		r = self.radio(fake, keyed=False)
		self.key(r)
		self.assertEqual((fake.tx, r.state.get("tx_set")), (1, 1))
		r.read("RM6;")
		self.assertEqual(r.ptt_cuts, 1)
		r._service()
		self.assertEqual(fake.tx, 0)

	def test_tx0_repeated_until_off(self):
		# If the radio still reports CAT TX after the cut's TX0, TX0 is sent again.
		fake = FakeTx(ignore_tx0=1)
		r = self.radio(fake, keyed=False)
		self.key(r)
		r.read("RM6;")
		r._service()
		self.assertEqual(fake.tx, 1)			# first TX0 ignored by the radio
		r._service()
		self.assertEqual(fake.tx, 0)
		self.assertEqual(r.link.sent.count("TX0;"), 2)

	def test_no_message_loss(self):
		# Messages arriving in the same serial read as an awaited answer are all handled.
		r = self.radio(lambda cmd: ["FA014074000", "MD02", "ST1"] if cmd == "FA;" else [], keyed=False)
		self.assertEqual(r.read("FA;"), "FA014074000")
		r._service()					# idle step handles the rest
		self.assertEqual((r.state.get("mode_a"), r.state.get("split")), ("USB", True))

	def test_watchdog(self):
		# Without keep-alives from the UI, PTT is released after 1.5 s.
		r = self.radio()
		r.ptt_watchdog = True
		r._ptt_alive = time.monotonic() - 2.0
		r._service()
		self.assertEqual(r.ptt_cuts, 1)
		r._service()
		self.assertIn("TX0;", r.link.sent)

	def test_watchdog_unowned_cat_tx(self):
		# CAT TX reported by the radio that the keyboard does not hold is released too.
		r = self.radio(keyed=False)
		r.ptt_watchdog = True
		r.state.values["tx_set"] = 1
		r._service()
		self.assertEqual(r.ptt_cuts, 1)

	def test_timeout(self):
		# The PTT timeout cuts too.
		r = self.radio()
		r.state.ptt_deadline = time.monotonic() - 0.1
		r._service()
		self.assertEqual(r.ptt_cuts, 1)


@unittest.skipIf(os.name != "posix", "the simulator needs a pty")
class SimulatorTests(unittest.TestCase):
	"""End-to-end command-line runs against the simulator."""

	@classmethod
	def setUpClass(cls):
		# Start the simulator on a fresh pty link.
		cls.tmp = tempfile.mkdtemp()
		cls.link = os.path.join(cls.tmp, "ftx1")
		cls.sim = subprocess.Popen([sys.executable, os.path.join(ROOT, "tools", "ftx1_sim.py"),
			"--link", cls.link], stdout=subprocess.DEVNULL)
		for _ in range(50):
			if os.path.exists(cls.link):
				break
			time.sleep(0.05)

	@classmethod
	def tearDownClass(cls):
		# Stop the simulator.
		cls.sim.terminate()
		cls.sim.wait()

	def run_cli(self, *words: str) -> tuple[int, str]:
		# Run ftxcli with the given commands.  Out: (exit code, stdout + stderr).
		p = subprocess.run([sys.executable, os.path.join(ROOT, "ftxcli.py"), "--port", self.link, *words],
			capture_output=True, text=True, timeout=30)
		return p.returncode, p.stdout + p.stderr

	def test_set_and_status(self):
		# Settings made from the command line show up in the status.
		rc, out = self.run_cli("freq", "21.074", "mode", "usb", "power", "25", "status")
		self.assertEqual(rc, 0, out)
		self.assertIn("21.074000 MHz  15m", out)
		self.assertIn("power 25 W (SPA-1)", out)

	def test_refused(self):
		# A refused raw command fails with exit code 1 and shows '?;'.
		rc, out = self.run_cli("raw", "ZZ9;")
		self.assertEqual(rc, 1)
		self.assertIn("?;", out)

	def test_raw_read(self):
		# A raw read prints the answer.
		rc, out = self.run_cli("raw", "ID;")
		self.assertEqual((rc, out.strip()), (0, "ID0840;"))

	def test_tune(self):
		# A tune cycle runs and reports its result.
		rc, out = self.run_cli("tune")
		self.assertEqual(rc, 0, out)
		self.assertIn("tune: ok", out)


if __name__ == "__main__":
	unittest.main()
