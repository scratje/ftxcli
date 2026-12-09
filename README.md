# ftxcli – FTX-1 CAT console

A lightweight terminal program to monitor and control a Yaesu FTX-1 through its own CAT port
(USB virtual serial port). It shows the radio's state live in a full-screen view and lets you
change frequency, band, mode, power and other settings, or start the antenna tuner, from the
keyboard. There is also a command-line mode for scripts.

The protocol follows Yaesu's *FTX-1 Series CAT Operation Reference Manual* (2507-B). The CAT
port needs MAIN firmware 1.08 or later.

## Requirements

- Python 3.13 or newer
- [pyserial](https://pypi.org/project/pyserial/) (`pip install pyserial`)
- curses: included on Linux and macOS; on Windows `pip install windows-curses`

## Connecting

The FTX-1 shows up as two serial ports (Silicon Labs CP2105). Use the **Enhanced** port (CAT-1);
on Linux this is usually `/dev/ttyUSB0`. `ftxcli.py --list` lists the ports.

Defaults match the radio's factory settings: 38400 Bd, 8 data bits, 2 stop bits
(menu OPERATION SETTING → GENERAL → CAT-1 RATE / CAT-1 CAT-3 STOP BIT). If you changed them,
pass `--baud` and `--stopbits`. You can set the port once with `export FTXCLI_PORT=/dev/ttyUSB0`.

## Full-screen mode

```
./ftxcli.py --port /dev/ttyUSB0
```

| Key | Action |
| --- | --- |
| ↑ ↓ or + - | tune the active VFO by the step |
| ← → or [ ] | smaller / larger step |
| f | type a frequency: `14.074`, `7074k`, `145.5m`, `14074000` |
| PgUp PgDn | band up / down |
| b | select a band: `20`, `2m`, `70cm`, `air` … |
| m | select a mode: `USB`, `LSB`, `CW` (= CW-U), `CW-L`, `FM`, `DATA-U` … |
| Tab | make VFO A or B the operating side |
| v / a / A | swap A↔B / copy A→B / copy B→A |
| s | split on/off |
| p | RF power in watts |
| t / T | tuner on/off / start a tune cycle (transmits) |
| x | CAT PTT – asks for confirmation; `x` or space releases |
| g / r / R | AGC / preamp-IPO / attenuator |
| n / N / w | noise reduction level / noise blanker level / narrow |
| c | send a raw CAT command, e.g. `RM6;` |
| d | show/hide the CAT trace |
| h or ? | help |
| q or Ctrl-C | quit |

ESC does nothing on purpose: arrow keys send escape sequences that could otherwise be mistaken
for it. In the input line, empty Enter or Ctrl-C cancels.

## Command-line mode

Commands run in order; the exit code is 1 if the radio refused anything.

```
./ftxcli.py --port /dev/ttyUSB0 freq 14.074 mode USB power 20
./ftxcli.py --port /dev/ttyUSB0 status
./ftxcli.py --port /dev/ttyUSB0 meters
./ftxcli.py --port /dev/ttyUSB0 tune
./ftxcli.py --port /dev/ttyUSB0 raw "FA;"
```

`./ftxcli.py --help` lists all commands. PTT is not available from the command line.

## Behaviour worth knowing

- **Safety.** Nothing transmits without an explicit key press. CAT PTT needs a confirmation and
  is released after `--ptt-timeout` seconds (default 60), when you quit, and on any error path
  that still has a connection. DTR and RTS are held low when the port opens, so a radio set to
  RTS/DTR PTT (menu RPTT SELECT) is not keyed by opening the port.
- **Port load.** The full-screen mode switches the radio's auto-information (AI) on, so changes
  made on the radio arrive without polling. Settings are still polled slowly as a safety net,
  meters quickly (S meter in RX, PO/SWR/ALC/COMP/IDD in TX). On exit, AI is set back to what it
  was. `--no-ai` polls everything instead.
- **Errors.** When the radio answers `?;`, the status line names the refused command.
- **CAT trace** (`d`). Each line shows the time, the command, the reply and what it means.
  Repeats with an unchanged reply are counted on one line (`×n last …`), meters keep one line
  each, and a value flipping back and forth becomes one "toggling" line. New lines therefore
  mean something changed.
- **Connection loss.** Pulling the USB cable or switching the radio off shows a notice; the
  program reconnects on its own. `q` always quits.
- **Meters.** The CAT manual only gives raw values 0–255. SWR, S-units and supply voltage are
  shown as approximations (marked `~`); PO, ALC, COMP and IDD are shown in % of full scale.
  The conversion tables at the top of `ftxcli.py` (`SWR_TABLE`, `S9_RAW`,
  `VDD_VOLTS_PER_COUNT`) still need calibrating against a real FTX-1.

## Development

`tools/ftx1_sim.py` simulates the radio on a pseudo-terminal (Linux/macOS), so you can work
without a radio:

```
tools/ftx1_sim.py --link /tmp/ftx1sim &
./ftxcli.py --port /tmp/ftx1sim
kill -USR1 %1          # simulate pulling the USB cable for 3 s
```

Tests: `python3 -m unittest discover -s tests`
