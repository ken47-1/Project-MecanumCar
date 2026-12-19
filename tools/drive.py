#!/usr/bin/env python3
"""
Keyboard driver for Project MecanumCar over Bluetooth serial.

Streams a command to the HC-05/HC-06 every 50 ms. Motion keys stream while
held; X streams when idle; B streams while held. X and B are continuous
commands, so they are streamed, not latched.

Uses GetAsyncKeyState so press-and-hold works without OS key-repeat delay.

Fixes:
  1. Drains the console input buffer so keys do not leak to the shell prompt.
  2. Locks the controls at the top of the terminal using ANSI scroll regions,
     so telemetry updates below without scrolling the controls out of view.

Usage:
    python drive.py COM5
    python drive.py COM5 --baud 9600
    python drive.py COM5 --log-file session.log
    python drive.py COM5 --quiet --log-file session.log   (--quiet needs --log-file)
    python drive.py COM5 --no-timestamps

Keys (hold for continuous motion, combine freely):
    W A S D     forward, strafe left, backward, strafe right
    Q E Z C     diagonals (FL, FR, BL, BR)
    I J K L     forward, spin CCW, backward, spin CW
    SPACE       soft stop (hold, streams X; overrides motion)
    B           short-brake / hard stop (hold, streams B; overrides SPACE)

System (one-shot):
    1           manual mode
    2           autonomous mode
    T           toggle arc turn mode
    P           toggle closed-loop PID
    F1          EMERGENCY STOP (latching)
    F2          reset / clear user faults

Speed (one-shot):
    =  or  +    speed up
    -           speed down
    R           rough step mode (10%)
    N           normal step mode (5%)
    F           fine step mode (1%)

Log channels (hold SHIFT, tap a letter):
    SHIFT + C/I/M/R/P/S/F/W     toggle CH_*
    SHIFT + G                   verbose dump
    SHIFT + =                   all channels ON
    SHIFT + -                   all channels OFF

Log levels (hold SHIFT, tap a digit):
    SHIFT + 1/2/3/4             toggle D/I/W/E level

Quit:
    ESC                         sends stop, closes port
"""

import argparse
import ctypes
import sys
import time
import threading
from datetime import datetime

import serial

WINDOWS = sys.platform == 'win32'

if WINDOWS:
    import msvcrt
    # Enable ANSI escape sequences in Windows terminal
    kernel32 = ctypes.windll.kernel32
    kernel32.SetConsoleMode(kernel32.GetStdHandle(-11), 7)

    VK = {
        'W': 0x57, 'A': 0x41, 'S': 0x53, 'D': 0x44,
        'Q': 0x51, 'E': 0x45, 'Z': 0x5A, 'C': 0x43,
        'I': 0x49, 'J': 0x4A, 'K': 0x4B, 'L': 0x4C,
        'SPACE': 0x20, 'B': 0x42,
        'ONE': 0x31, 'TWO':   0x32,
        'THREE': 0x33, 'FOUR': 0x34,
        'T': 0x54, 'P': 0x50,
        'F1': 0x70, 'F2': 0x71,
        'PLUS':  0xBB, 'MINUS': 0xBD,
        'R': 0x52, 'N': 0x4E, 'F': 0x46,
        'SHIFT': 0x10,
        'G': 0x47,
        'M': 0x4D,
        'ESC': 0x1B,
    }
else:
    msvcrt = None
    VK = {}

LOG_KEYS = {
    'C': 'GC', 'I': 'GI', 'M': 'GM', 'R': 'GR',
    'P': 'GP', 'S': 'GS', 'F': 'GF', 'W': 'GW',
    'G': 'GG', 'ONE': 'GLD', 'TWO': 'GLI',
    'THREE': 'GLW', 'FOUR': 'GLE',
}

LOG_SPECIAL = {
    'PLUS':  'G+',
    'MINUS': 'G-',
}

MOTION_KEYS = [
    ('W', 'W'), ('A', 'A'), ('S', 'S'), ('D', 'D'),
    ('Q', 'Q'), ('E', 'E'), ('Z', 'Z'), ('C', 'C'),
    ('I', 'W'), ('J', 'J'), ('K', 'S'), ('L', 'L'),
]

ONESHOTS = {
    'ONE':   '0',  # Key 1 sends Manual (0)
    'TWO':   '1',  # Key 2 sends Autonomous (1)
    'T':     'T',
    'P':     'P',
    'F1':    '!',
    'F2':    '?',
    'PLUS':  '%+',
    'MINUS': '%-',
    'R':     '%R',
    'N':     '%N',
    'F':     '%F',
}

EDGE_ONLY = set(ONESHOTS.keys())

TX_INTERVAL_MS = 50
KEY_POLL_MS = 20
READ_IDLE_SLEEP = 0.01

CONTROLS_TEXT = """\
================================================================================
  MOTION:  W A S D   Q E Z C   I J K L    |    SPACE soft stop   B hard stop
  MODE:    1 Manual   2 Autonomous        |    T Arc turn   P PID
  SPEED:   = / -     STEP: R / N / F      |    SAFETY:  F1 E-stop    F2 Reset
  LOG:     Shift + C I M R P S F W G = channels / Shift + 1 2 3 4 = levels
  QUIT:    ESC
================================================================================
"""


class Driver:
    def __init__(self, port, baud, quiet, timestamps, log_file=None):
        self.quiet = quiet
        self.timestamps = timestamps
        self.lock = threading.Lock()
        self.active_keys = 'X'
        self.pending_oneshots = []
        self.stop = False
        self._tx_thread = None
        self._reader_thread = None

        # Terminal layout — validate console before touching the serial port
        self._is_console = self._stdout_is_console()
        self.scroll_start = 8
        self.scroll_end = (self._visible_rows() - 1) if self._is_console else 24

        self.ser = serial.Serial(port, baud, timeout=0, write_timeout=0.1)

        # Open log file if requested (append mode); close serial on failure
        self.log_fh = None
        if log_file:
            try:
                self.log_fh = open(log_file, 'a', encoding='utf-8')
            except OSError:
                self.ser.close()
                raise

    def _pressed(self, name):
        if not WINDOWS:
            return False
        return ctypes.windll.user32.GetAsyncKeyState(VK[name]) & 0x8000 != 0

    def _stdout_is_console(self):
        """True if stdout is a real console (not a pipe or file redirect)."""
        handle = ctypes.windll.kernel32.GetStdHandle(-11)
        mode = ctypes.c_uint32()
        return bool(ctypes.windll.kernel32.GetConsoleMode(handle, ctypes.byref(mode)))

    def _visible_rows(self):
        """Return the number of visible rows in the console window."""
        class COORD(ctypes.Structure):
            _fields_ = [("X", ctypes.c_short), ("Y", ctypes.c_short)]

        class SMALL_RECT(ctypes.Structure):
            _fields_ = [
                ("Left", ctypes.c_short), ("Top", ctypes.c_short),
                ("Right", ctypes.c_short), ("Bottom", ctypes.c_short),
            ]

        class CONSOLE_SCREEN_BUFFER_INFO(ctypes.Structure):
            _fields_ = [
                ("dwSize", COORD),
                ("dwCursorPosition", COORD),
                ("wAttributes", ctypes.c_ushort),
                ("srWindow", SMALL_RECT),
                ("dwMaximumWindowSize", COORD),
            ]

        info = CONSOLE_SCREEN_BUFFER_INFO()
        handle = ctypes.windll.kernel32.GetStdHandle(-11)
        if not ctypes.windll.kernel32.GetConsoleScreenBufferInfo(handle, ctypes.byref(info)):
            raise OSError("GetConsoleScreenBufferInfo failed; no console window")
        return info.srWindow.Bottom - info.srWindow.Top + 1

    def _drain_stdin(self):
        """Consume console input buffer so keystrokes do not appear on the prompt."""
        while not self.stop:
            if msvcrt:
                while msvcrt.kbhit():
                    msvcrt.getch()
            time.sleep(0.01)

    def _setup_terminal(self):
        if not (WINDOWS and self._is_console):
            return
        # Clear screen, move to home
        sys.stdout.write("\033[2J\033[H")
        # Print controls
        print(CONTROLS_TEXT)
        # Set scroll region for telemetry
        sys.stdout.write(f"\033[{self.scroll_start};{self.scroll_end}r")
        sys.stdout.write(f"\033[{self.scroll_start};1H")
        sys.stdout.flush()

    def _restore_terminal(self):
        if not (WINDOWS and self._is_console):
            return
        # Reset scroll region and move cursor to bottom
        sys.stdout.write("\033[r")
        sys.stdout.write(f"\033[{self._visible_rows()};1H\n")
        sys.stdout.flush()

    def _keyboard_poll(self):
        prev = {k: False for k in VK}
        prev.update({('LOG_' + k): False for k in LOG_KEYS})
        prev['LOG_PLUS']  = False
        prev['LOG_MINUS'] = False

        while not self.stop:
            shift = self._pressed('SHIFT')

            if shift:
                keys = 'B'
            elif self._pressed('B'):
                keys = 'B'
            elif self._pressed('SPACE'):
                keys = 'X'
            else:
                held = [char for name, char in MOTION_KEYS if self._pressed(name)]
                keys = ''.join(held) if held else 'X'

            with self.lock:
                self.active_keys = keys

            for letter, cmd in LOG_KEYS.items():
                now = self._pressed(letter)
                pkey = 'LOG_' + letter
                if shift and now and not prev[pkey]:
                    with self.lock:
                        self.pending_oneshots.append(('cmd', cmd))
                prev[pkey] = now

            for name, cmd in LOG_SPECIAL.items():
                now = self._pressed(name)
                pkey = 'LOG_' + name
                if shift and now and not prev[pkey]:
                    with self.lock:
                        self.pending_oneshots.append(('cmd', cmd))
                prev[pkey] = now

            # Edge-only keys: prev updates unconditionally so a key held across
            # a SHIFT release does not re-fire on release.
            for name in EDGE_ONLY:
                now = self._pressed(name)
                if not shift and now and not prev.get(name, False):
                    with self.lock:
                        self.pending_oneshots.append(('cmd', ONESHOTS[name]))
                prev[name] = now

            now = self._pressed('ESC')
            if now and not prev.get('ESC', False):
                with self.lock:
                    self.pending_oneshots.append(('quit', None))
            prev['ESC'] = now

            time.sleep(KEY_POLL_MS / 1000.0)

    def _tx_loop(self):
        while not self.stop:
            with self.lock:
                keys = self.active_keys
                oneshots = self.pending_oneshots
                self.pending_oneshots = []

            payload = keys.encode('ascii')

            for kind, cmd in oneshots:
                if kind == 'quit':
                    self.stop = True
                    break
                else:
                    payload += cmd.encode('ascii')

            try:
                self.ser.write(payload)
            except serial.SerialException as e:
                print(f"Serial error (write): {e}", file=sys.stderr, flush=True)
                self.stop = True
                return

            if self.stop:
                return

            time.sleep(TX_INTERVAL_MS / 1000.0)

    def _reader(self):
        buf = b''
        while not self.stop:
            try:
                chunk = self.ser.read(64)
            except serial.SerialException as e:
                print(f"Serial error (read): {e}", file=sys.stderr, flush=True)
                self.stop = True
                return
            if not chunk:
                # timeout=0 makes read() non-blocking; without this sleep the
                # loop spins at 100% CPU when no telemetry is arriving.
                time.sleep(READ_IDLE_SLEEP)
                continue
            buf += chunk
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                text = line.decode('ascii', errors='ignore').strip()
                if not text:
                    continue

                if self.timestamps:
                    now = datetime.now()
                    line_out = f"[{now.strftime('%H:%M:%S')}.{now.microsecond // 1000:03d}] {text}"
                else:
                    line_out = text

                # Always write to file (even when --quiet); console only if not quiet
                fh = self.log_fh
                if fh is not None:
                    try:
                        fh.write(line_out + '\n')
                        fh.flush()
                    except ValueError:
                        pass
                if not self.quiet:
                    print(line_out, flush=True)

    def run(self):
        self._setup_terminal()

        self._tx_thread = threading.Thread(target=self._tx_loop, daemon=True)
        self._reader_thread = threading.Thread(target=self._reader, daemon=True)
        threads = [
            threading.Thread(target=self._drain_stdin, daemon=True),
            self._tx_thread,
            self._reader_thread,
            threading.Thread(target=self._keyboard_poll, daemon=True),
        ]
        for t in threads:
            t.start()

        try:
            while not self.stop:
                time.sleep(0.1)
        except KeyboardInterrupt:
            pass
        finally:
            self._shutdown()

    def _shutdown(self):
        self.stop = True
        # Join reader before closing log so no line hits a closed handle
        if self._reader_thread is not None:
            self._reader_thread.join(timeout=0.5)
        # Null before close so a late-waking reader sees None instead of a
        # closed handle
        fh = self.log_fh
        self.log_fh = None
        if fh is not None:
            try:
                fh.close()
            except Exception:
                pass
        if self._tx_thread is not None:
            self._tx_thread.join(timeout=1.0)
        # _restore_terminal calls _visible_rows which can raise on a dead
        # console; don't let that skip the serial close.
        try:
            self._restore_terminal()
        except Exception:
            pass
        try:
            for _ in range(10):
                self.ser.write(b'B')
                time.sleep(0.03)
        except Exception:
            pass
        finally:
            try:
                self.ser.close()
            except Exception:
                pass
            print("Closed.")


def main():
    ap = argparse.ArgumentParser(description="Keyboard driver for MecanumCar")
    ap.add_argument('port', help='Serial port (e.g. COM5)')
    ap.add_argument('--baud', type=int, default=9600)
    ap.add_argument('--quiet', action='store_true',
                    help='Suppress incoming telemetry on console (still written to --log-file)')
    ap.add_argument('--no-timestamps', dest='timestamps',
                    action='store_false', default=True,
                    help='Disable timestamps on telemetry lines')
    ap.add_argument('--log-file', metavar='PATH',
                    help='Append incoming telemetry to this file (created if missing)')
    args = ap.parse_args()

    if args.quiet and not args.log_file:
        ap.error("--quiet without --log-file discards all telemetry")

    if not WINDOWS:
        print("This script uses Windows GetAsyncKeyState.", file=sys.stderr)
        sys.exit(1)

    try:
        drv = Driver(args.port, args.baud, args.quiet, args.timestamps,
                     log_file=args.log_file)
    except serial.SerialException as e:
        print(f"Could not open {args.port}: {e}", file=sys.stderr)
        sys.exit(1)
    except OSError as e:
        print(f"Could not initialize: {e}", file=sys.stderr)
        sys.exit(1)

    drv.run()


if __name__ == '__main__':
    main()