#!/usr/bin/env python3
"""
Clock-synced logger for imu_usb_timesync.ino: three ESP32-C3 boards, connected
either with three USB cables or wirelessly over Bluetooth Low Energy (BLE).

How the sync works:
  * 10x per second the laptop pings each board ("S<seq>"). The board replies
    with its own microsecond clock at the moment it got the ping.
  * Round trip time (RTT) is measured on the laptop. The board's timestamp
    corresponds to the middle of the round trip. Pings with the shortest RTT
    are the most trustworthy, so only the fastest 25% are used.
  * A straight-line fit (laptop_time = a + b * board_time) over the last 30 s
    handles both the offset between clocks and each board's clock running
    slightly fast or slow.
  * Every sample is converted to laptop time. Bicep and waist samples are
    then interpolated to the exact moment of each forearm sample, so each CSV
    row is one instant in time.

Over BLE the same pings are used, but BLE only delivers packets every
15-30 ms, so the sync is coarser (a few ms instead of well under 1 ms).
If a board drops out over BLE, the script reconnects on its own. Rows that
fall in the gap are left out rather than filled in with made-up values.

Usage (USB):
    pip install pyserial
    python imu_logger_timesync.py --list
    python imu_logger_timesync.py COM5 COM6 COM7 --label good_form

Usage (Bluetooth):
    pip install pyserial bleak
    python imu_logger_timesync.py --ble --list
    python imu_logger_timesync.py --ble --label good_form
"""
import argparse
import asyncio
import csv
import importlib.util
import math
import queue
import statistics
import threading
import time
from collections import deque
from datetime import datetime

import serial
import serial.tools.list_ports

NAMES = ["fore", "bicep", "waist"]
FIELDS = ["ax", "ay", "az", "gx", "gy", "gz"]
SYNC_HZ = 10           # pings per second per board
FIT_WINDOW_S = 30      # seconds of pings used for the clock fit
WARMUP_PINGS = 20      # pings needed per board before logging starts
MAX_GAP_S = 0.1        # a hole bigger than this in a board's data is a dropout: don't interpolate across it

# BLE identifiers. Must match imu_usb_timesync.ino.
BLE_PREFIX = "FormFlex-"                                  # boards advertise as FormFlex-fore etc.
SERVICE_UUID = "7a5b1001-4f6f-4d6f-9e7a-464f4c455800"
DATA_UUID = "7a5b1002-4f6f-4d6f-9e7a-464f4c455800"        # board -> laptop: D lines
SYNC_UUID = "7a5b1003-4f6f-4d6f-9e7a-464f4c455800"        # board -> laptop: S ping replies
PING_UUID = "7a5b1004-4f6f-4d6f-9e7a-464f4c455800"        # laptop -> board: "S<seq>\n"


def now_us():
    return time.perf_counter_ns() / 1000.0


# Which sensor axis points DOWN in the starting position (arm hanging,
# standing straight). This is the 0-degree reference for every tilt angle.
DOWN_AXIS = 1    # 0 = X, 1 = Y, 2 = Z
DOWN_SIGN = +1   # +1 if that axis's arrow points down at the start, -1 if it points up


def tilt_from_down(ax, ay, az):
    """Segment angle from the starting (hanging) position:
    0 = hanging down, 90 = horizontal, 180 = pointing straight up."""
    a = [ax, ay, az]
    down = a[DOWN_AXIS] * DOWN_SIGN
    others = [a[i] for i in range(3) if i != DOWN_AXIS]
    return math.degrees(math.atan2(math.hypot(*others), -down))


# ----------------------------------------------------------------------
# Connections
#
# A board can be reached over a USB cable (SerialLink) or over Bluetooth
# (BleLink). Both offer the same four things, so the rest of the script
# doesn't care which one it's talking to:
#   read_line()   -> (one line as bytes, laptop time it arrived). Returns
#                    b"" after ~0.5 s with nothing. Raises if the link is gone.
#   write(data)   send bytes to the board (used for pings)
#   flush_input() throw away anything received so far
#   close()
# and a .port attribute with a human-readable name for messages.
# ----------------------------------------------------------------------

class SerialLink:
    """A board on a USB cable."""

    def __init__(self, port, baud):
        self.port = port
        self.ser = serial.Serial(port, baud, timeout=0.5)

    def read_line(self):
        raw = self.ser.readline()            # waits for one full line (or 0.5 s timeout)
        return raw, now_us()                 # note the arrival time immediately

    def write(self, data):
        self.ser.write(data)

    def flush_input(self):
        self.ser.reset_input_buffer()

    def close(self):
        self.ser.close()


class BleLoop:
    """The BLE library (bleak) is asyncio-based. All BLE work runs on one
    asyncio event loop in a background thread, so the rest of the script can
    stay ordinary threads like the USB version."""

    def __init__(self):
        self.loop = asyncio.new_event_loop()
        threading.Thread(target=self.loop.run_forever, daemon=True).start()

    def run(self, coro, timeout=None):
        """Run a coroutine on the BLE thread and wait for its result."""
        return asyncio.run_coroutine_threadsafe(coro, self.loop).result(timeout)

    def submit(self, coro):
        """Start a coroutine on the BLE thread without waiting for it."""
        return asyncio.run_coroutine_threadsafe(coro, self.loop)


async def ble_scan(seconds):
    """Look for advertising FormFlex boards. Returns a list of (name, device)."""
    from bleak import BleakScanner
    found = await BleakScanner.discover(timeout=seconds, return_adv=True,
                                        service_uuids=[SERVICE_UUID])
    boards = []
    for device, adv in found.values():
        if SERVICE_UUID not in [u.lower() for u in adv.service_uuids]:
            continue
        boards.append((adv.local_name or device.name, device))
    return boards


def ble_scan_or_exit(ble, seconds):
    """ble_scan(), but if Bluetooth itself isn't usable, stop with a plain message."""
    from bleak.exc import BleakError
    try:
        return ble.run(ble_scan(seconds))
    except BleakError as e:
        raise SystemExit(f"Bluetooth isn't available ({e}). Turn Bluetooth on. On a Mac, also allow "
                         "your terminal app under System Settings > Privacy & Security > Bluetooth.")


def ble_find_boards(ble, scan_s=5.0, tries=4):
    """Find exactly one FormFlex-fore, FormFlex-bicep and FormFlex-waist.
    Returns a list of (name, device), or exits with a message saying what's wrong."""
    wanted = [BLE_PREFIX + n for n in NAMES]
    for attempt in range(tries):
        print(f"Scanning for Bluetooth boards ({scan_s:.0f} s)...")
        boards = ble_scan_or_exit(ble, scan_s)
        names = [name for name, _ in boards]

        doubles = sorted({n for n in names if n in wanted and names.count(n) > 1})
        if doubles:
            raise SystemExit(f"More than one board is advertising as {doubles}. "
                             "Switch off the other set of sensors and try again.")
        if all(n in names for n in wanted):
            return [(n, d) for n, d in boards if n in wanted]

        missing = [n for n in wanted if n not in names]
        print(f"  not found yet: {missing}" + (f"  (saw: {names})" if names else ""))

    raise SystemExit("Could not find all three boards. Check that they're powered on, "
                     "flashed with the BLE version of the sketch, and not connected to "
                     "another computer. (Run with --ble --list to see what's nearby.)")


class BleLink:
    """A board over Bluetooth.

    The board sends its lines as notifications on two characteristics: DATA
    (IMU samples) and SYNC (ping replies). A notification can hold less than
    a full line, so bytes are collected per characteristic until a '\\n'
    arrives, then the complete line is queued for read_line().

    If the connection drops, this keeps trying to reconnect in the background.
    """

    def __init__(self, ble, name, device):
        self.ble = ble
        self.name = name
        self.device = device
        self.port = name                     # used in messages, like a COM port name
        self.lines = queue.Queue()           # (line bytes, laptop arrival time)
        self.partial = {DATA_UUID: b"", SYNC_UUID: b""}
        self.client = None
        self.connected = False
        self.closing = False
        self.reconnecting = False

    def connect(self):
        """First connection. A few tries, then give up with a clear message."""
        for attempt in range(3):
            try:
                self.ble.run(asyncio.wait_for(self._connect(), timeout=20))
                return
            except Exception as e:
                err = e
                print(f"  couldn't connect to {self.name} ({e!r}), retrying...")
        raise SystemExit(f"Could not connect to {self.name}: {err!r}")

    async def _connect(self):
        from bleak import BleakClient
        # bleak's own timeout (15 s) is shorter than the wait_for() around this (20 s),
        # so a slow attempt is cleaned up by bleak instead of finishing later unseen
        client = BleakClient(self.device, disconnected_callback=self._on_disconnect, timeout=15)
        await client.connect()
        try:
            # Fresh connection: drop any half line left over from the last one
            self.partial = {DATA_UUID: b"", SYNC_UUID: b""}
            await client.start_notify(DATA_UUID, lambda _c, d: self._on_bytes(DATA_UUID, d))
            await client.start_notify(SYNC_UUID, lambda _c, d: self._on_bytes(SYNC_UUID, d))
        except BaseException:
            await client.disconnect()        # half set up is no use; the caller will retry
            raise
        self.client = client
        if not client.is_connected:          # dropped during setup, before we were watching
            raise ConnectionError("disconnected during setup")
        self.connected = True

    def _on_bytes(self, uuid, data):
        """Runs on the BLE thread each time a notification arrives."""
        t_recv = now_us()                    # arrival time first: it matters for ping replies
        buf = self.partial[uuid] + bytes(data)
        *complete, rest = buf.split(b"\n")
        for line in complete:
            self.lines.put((line, t_recv))
        self.partial[uuid] = rest[-512:]     # a line is ~60 bytes; never let junk grow forever

    def _on_disconnect(self, client):
        if client is not self.client:
            return                           # an old or half-made connection, not the live one
        self.connected = False
        if self.closing or self.reconnecting:
            return
        self.reconnecting = True
        print(f"\n# lost Bluetooth connection to {self.name}, reconnecting...")
        # safe to call from any thread; keep the task, asyncio only weakly references it
        self.reconnect_task = self.ble.submit(self._reconnect())

    async def _reconnect(self):
        from bleak import BleakScanner
        try:
            while not self.closing:
                try:
                    # The board re-advertises after a disconnect. Look it up again
                    # (helps on Windows/Linux), then connect.
                    found = await BleakScanner.find_device_by_address(self.device.address, timeout=5)
                    if found is not None:
                        self.device = found
                    await asyncio.wait_for(self._connect(), timeout=20)
                    print(f"\n# reconnected to {self.name}")
                    return
                except Exception:
                    await asyncio.sleep(1)
        finally:
            self.reconnecting = False

    def read_line(self):
        try:
            return self.lines.get(timeout=0.5)
        except queue.Empty:
            return b"", now_us()

    def write(self, data):
        if not self.connected:
            return                           # mid-reconnect: this ping is simply lost
        client = self.client
        # Write Without Response: goes out at the next BLE connection event.
        # Don't wait for it; send_ping() already noted the send time.
        self.ble.submit(client.write_gatt_char(PING_UUID, data, response=False))

    def flush_input(self):
        while not self.lines.empty():
            self.lines.get_nowait()

    def close(self):
        self.closing = True
        if self.client is not None:
            try:
                self.ble.run(self.client.disconnect(), timeout=5)
            except Exception:
                pass


class Board:
    """Everything the laptop knows about ONE ESP32 board.

    There is one Board object per connection. It holds:
      * the connection (USB cable or Bluetooth)
      * the clock-sync data (pings and the fitted board->laptop formula)
      * a queue of IMU samples waiting to be lined up with the other boards
    """

    def __init__(self, link):
        self.link = link             # the open connection to this board (SerialLink or BleLink)
        self.name = None             # "fore", "bicep" or "waist" (learned from the board's messages)

        # Several threads touch this object at once (the reader thread adds data,
        # the pinger thread sends pings, the main thread reads samples). The lock
        # makes sure only one of them changes things at a time. RLock means the
        # same thread can take the lock again without freezing (needed because
        # some methods that hold the lock call to_laptop(), which also locks).
        self.lock = threading.RLock()

        self.pending = {}            # pings sent but not answered yet: seq number -> laptop time it was sent
        self.sync_pts = deque()      # answered pings: (board time, laptop time, round-trip time), all in microseconds
        self.fit = None              # the clock formula (a, b):  laptop_us = a + b * board_us
        self.err_ms = None           # rough sync accuracy in ms (half the typical round trip)
        self.samples = deque()       # IMU readings not yet written to the CSV: (board time, [ax..gz])
        self.last_us = -1            # board time of the newest sample, used to spot a reboot

    # ------------------------------------------------------------------
    # Clock sync
    #
    # Each board has its own clock that started at 0 when it powered on, so
    # "board time 5,000,000 us" means something different on every board.
    # To compare them we convert every board's time into LAPTOP time.
    #
    # The trick: the laptop sends "S<seq>", the board immediately replies with
    # what its clock says. The laptop notes when it sent and when the reply came
    # back. The board's timestamp must have happened somewhere in between, so
    # we assume it happened right in the middle.
    #
    #   laptop:  send ---------------------------------- receive
    #                            ^ board stamped its time ~here (the midpoint)
    #
    # A short round trip means less room for error, so short ones are trusted most.
    # ------------------------------------------------------------------

    def send_ping(self, seq):
        """Send one ping to the board and remember when it was sent."""
        with self.lock:
            # Note the laptop time BEFORE sending. When the reply comes back
            # we'll look this up by its sequence number.
            self.pending[seq] = now_us()

            # If a reply ever gets lost, its entry would sit here forever.
            # Keep only the 50 most recent pings so the dict doesn't grow.
            if len(self.pending) > 50:
                for k in sorted(self.pending)[:-50]:
                    del self.pending[k]
        try:
            # Ping format the board expects: "S" + sequence number + newline, e.g. "S42\n"
            self.link.write(f"S{seq}\n".encode())
        except Exception:
            pass  # cable unplugged, Bluetooth dropped etc.; the reader thread reports that

    def add_ping_reply(self, seq, board_us, t_recv):
        """Handle the board's answer to a ping and update the clock formula.

        seq      = which ping this answers
        board_us = what the board's clock said when it got the ping
        t_recv   = laptop time when the reply arrived
        """
        with self.lock:
            # Find (and remove) the matching ping we sent. If we don't have it
            # (too old, or a garbled number), ignore this reply.
            t_send = self.pending.pop(seq, None)
            if t_send is None:
                return

            # Round-trip time: how long from send to reply, in microseconds.
            rtt = t_recv - t_send

            # Save this sync point. The middle of the round trip is our best
            # guess of the laptop time that matches board_us.
            self.sync_pts.append((board_us, (t_send + t_recv) / 2, rtt))

            # Only keep the last FIT_WINDOW_S seconds (30 s) of sync points, so
            # the formula follows slow changes in the board's clock speed.
            while self.sync_pts[-1][0] - self.sync_pts[0][0] > FIT_WINDOW_S * 1e6:
                self.sync_pts.popleft()

            # Need a handful of points before a formula makes sense.
            if len(self.sync_pts) < 5:
                return

            # Keep only the most trustworthy pings: the 25% with the shortest
            # round trip (at least 5 of them). Slow round trips got delayed
            # somewhere in USB and would throw the formula off.
            best = sorted(self.sync_pts, key=lambda p: p[2])
            best = best[:max(5, len(best) // 4)]

            xs = [p[0] for p in best]   # board times
            ys = [p[1] for p in best]   # matching laptop times
            mx, my = statistics.fmean(xs), statistics.fmean(ys)   # averages

            # Fit a straight line: laptop_time = a + b * board_time
            #   a = the offset between the two clocks
            #   b = how fast the board's clock runs compared to the laptop's
            #       (1.0 = same speed; cheap crystals are off by ~0.00003)
            if max(xs) - min(xs) < 5e6:
                # Less than 5 s of data: too short to measure clock speed
                # reliably, so assume same speed and only work out the offset.
                b = 1.0
            else:
                # Standard least-squares slope (the "line of best fit" formula).
                sxx = sum((x - mx) ** 2 for x in xs)
                sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
                b = sxy / sxx

            # Offset chosen so the line passes through the average point.
            self.fit = (my - b * mx, b)

            # Accuracy estimate: half the typical round trip of the good pings,
            # converted from microseconds to milliseconds (/1000, then /2).
            self.err_ms = statistics.median(p[2] for p in best) / 2000.0

    def to_laptop(self, board_us):
        """Convert a time on this board's clock into laptop time (microseconds)."""
        with self.lock:
            a, b = self.fit
            return a + b * board_us

    def ready(self):
        """True once there's a clock formula built from enough pings (about 2 s worth)."""
        with self.lock:
            return self.fit is not None and len(self.sync_pts) >= WARMUP_PINGS

    # ------------------------------------------------------------------
    # Incoming IMU data
    # ------------------------------------------------------------------

    def add_sample(self, board_us, vals):
        """Store one IMU reading until the main loop writes it to the CSV.

        board_us = board clock when the sample was taken
        vals     = [ax, ay, az, gx, gy, gz]
        """
        with self.lock:
            # A board's clock only ever counts up. If it suddenly jumps back by
            # more than a second, the board restarted (loose cable, power dip)
            # and its clock began again at 0. The old formula is now wrong, so
            # throw away all sync data and samples and start syncing over.
            if board_us < self.last_us - 1e6:
                print(f"\n# {self.name} rebooted, re-syncing")
                self.sync_pts.clear()
                self.samples.clear()
                self.pending.clear()
                self.fit = None
            self.last_us = board_us
            self.samples.append((board_us, vals))


def reader(board, stop):
    """Runs in its own thread, one per board. Reads lines from the board
    (USB or Bluetooth) forever and sends each one to the right place.

    The board sends three kinds of lines:
      "D,fore,123456,ax,ay,az,gx,gy,gz"   an IMU sample  (D = data)
      "S,fore,42,123456"                  a ping reply   (S = sync, 42 = ping number)
      "# ERROR: ..."                      a message for a human, just printed
    """
    while not stop.is_set():                     # until Ctrl+C sets the stop flag
        try:
            # One full line (or b"" after a 0.5 s timeout), plus the laptop time
            # it arrived. The arrival time is noted as early as possible: for
            # ping replies, every microsecond of delay makes the sync worse.
            raw, t_recv = board.link.read_line()
        except Exception:                        # SerialException, or termios errors while the port closes
            if stop.is_set():                    # ports are closing on Ctrl+C: expected, stay quiet
                return
            print(f"\n# lost connection on {board.link.port}")
            return

        line = raw.decode(errors="ignore").strip()   # bytes -> text, drop the newline
        if not line:
            continue                             # timeout with nothing received

        if line.startswith("#"):                 # status/error message from the board
            print(f"\n[{board.link.port}] {line}")
            continue

        parts = line.split(",")
        try:
            if parts[0] == "S" and len(parts) == 4:
                # Ping reply: S, name, ping number, board time
                board.name = parts[1]
                board.add_ping_reply(int(parts[2]), int(parts[3]), t_recv)
            elif parts[0] == "D" and len(parts) == 9:
                # IMU sample: D, name, board time, then 6 numbers (accel xyz, gyro xyz)
                board.name = parts[1]
                board.add_sample(int(parts[2]), [float(x) for x in parts[3:]])
            # Anything else (half a line at startup, garbage) is ignored.
        except ValueError:
            continue                             # a number didn't parse; skip the line


def pinger(boards, stop):
    """Runs in its own thread. Pings every board SYNC_HZ times per second
    (10 by default) for as long as the program runs, so the clock formulas
    keep updating throughout the recording."""
    seq = 0                                      # ping number, so replies can be matched to pings
    while not stop.is_set():
        for b in boards:
            b.send_ping(seq)
        seq += 1
        time.sleep(1.0 / SYNC_HZ)                # 0.1 s between rounds of pings


def interpolate(board, T):
    """Value of this board's signal at laptop time T.
    Returns ('ok', vals), ('wait', None) if data isn't here yet,
    or ('skip', None) if this board has no data for that moment (none that
    early, or T falls in a dropout)."""
    with board.lock:
        if board.fit is None:                    # just rebooted, clock not synced again yet
            return "wait", None
        s = board.samples
        while len(s) >= 2 and board.to_laptop(s[1][0]) <= T:
            s.popleft()
        if not s:
            return "wait", None
        t0 = board.to_laptop(s[0][0])
        if t0 > T:
            return "skip", None
        if len(s) < 2:
            return "wait", None
        t1 = board.to_laptop(s[1][0])
        if t1 - t0 > MAX_GAP_S * 1e6:            # T is inside a hole (e.g. Bluetooth dropped out):
            return "skip", None                  # don't invent values by drawing a line across it
        w = (T - t0) / (t1 - t0) if t1 > t0 else 0.0
        v0, v1 = s[0][1], s[1][1]
        return "ok", [a + w * (b - a) for a, b in zip(v0, v1)]


def main():
    # ---- Command-line options ----
    p = argparse.ArgumentParser()
    p.add_argument("ports", nargs="*")                     # the three serial ports, any order
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--label", default="trial")             # test-case name, used in the file name
    p.add_argument("--list", action="store_true")          # just show available ports (or BLE boards with --ble)
    p.add_argument("--ble", action="store_true")           # connect over Bluetooth instead of USB
    args = p.parse_args()

    if args.ble:
        if importlib.util.find_spec("bleak") is None:     # only needed for Bluetooth
            raise SystemExit("Bluetooth needs the bleak package:  pip install bleak")
        if args.ports:
            raise SystemExit("With --ble, don't give ports: the boards are found by name.")
        ble = BleLoop()

        # With --list, show the FormFlex boards that are advertising and quit
        if args.list:
            print("Scanning for Bluetooth boards (5 s)...")
            found = ble_scan_or_exit(ble, 5.0)
            for name, device in found:
                print(f"  {name}  ({device.address})")
            if not found:
                print("  none found")
            return

    # With --list (or without exactly 3 ports), show the ports and quit
    elif args.list or len(args.ports) != 3:
        print("Available ports:")
        for port in serial.tools.list_ports.comports():
            print(port)
            print(f"  {port.device}  {port.description}")
        if not args.list:
            print("\nGive exactly three ports.")
        return

    # ---- Connect to the boards ----
    if args.ble:
        boards = []
        for name, device in ble_find_boards(ble):
            print(f"Connecting to {name}...")
            link = BleLink(ble, name, device)
            link.connect()              # one at a time: connecting while busy confuses some Bluetooth stacks
            boards.append(Board(link))
        hint = "Check the board is on and the sketch with BLE support is uploaded."
    else:
        boards = [Board(SerialLink(pt, args.baud)) for pt in args.ports]
        print("Waiting for boards to boot...")
        time.sleep(2.5)                 # opening a port can restart some boards
        hint = "Check sketch upload and 'USB CDC On Boot'."
    for b in boards:
        b.link.flush_input()            # throw away anything sent during boot

    # Start the background threads: one reader per board, plus one pinger
    stop = threading.Event()            # set on exit to tell the threads to stop
    for b in boards:
        threading.Thread(target=reader, args=(b, stop), daemon=True).start()
    threading.Thread(target=pinger, args=(boards, stop), daemon=True).start()

    # ---- Warm up: wait until every board has said its name and has a clock formula ----
    print("Syncing clocks...")
    t_start = time.time()
    while not all(b.ready() and b.name for b in boards):
        time.sleep(0.1)
        if time.time() - t_start > 15:  # nag every 15 s if a board isn't responding
            missing = [b.link.port for b in boards if not (b.ready() and b.name)]
            print(f"Still no sync from {missing}. {hint}")
            t_start = time.time()

    # Match boards to body parts by the name each one reports (this is why port order doesn't matter)
    by_name = {b.name: b for b in boards}
    if sorted(by_name) != sorted(NAMES):
        print(f"Expected boards {NAMES}, got {list(by_name)}. Check BODY_PART on each board.")
        stop.set()
        for b in boards:
            b.link.close()
        return
    fore, bicep, waist = by_name["fore"], by_name["bicep"], by_name["waist"]

    # ---- Set up the CSV file ----
    fname = f"{args.label}_{datetime.now():%Y%m%d_%H%M%S}.csv"
    header = (["label", "t_s"]
              + [f"{n}_{f}" for n in NAMES for f in FIELDS]
              + ["fore_tilt", "bicep_tilt", "waist_tilt", "elbow_deg"])

    T0 = None           # laptop time of the first row (so the CSV time starts at 0)
    baseline = None     # starting bicep/waist tilt, for the live drift/lean readout
    last_print = 0.0

    with open(fname, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        print(f"Logging to {fname}. Stand straight, arm hanging, for the first second.")
        print("Ctrl+C to stop.\n")
        try:
            # ---- Main loop: one CSV row per forearm sample ----
            while True:
                # Look at the oldest forearm sample that hasn't been written yet,
                # and convert its time to laptop time (inside the lock, because a
                # reboot or reconnect can reset the clock formula at any moment)
                with fore.lock:
                    if not fore.samples or fore.fit is None:
                        item = None
                    else:
                        item = fore.samples[0]
                        T = fore.to_laptop(item[0])
                if item is None or bicep.fit is None or waist.fit is None:
                    time.sleep(0.002)   # nothing to do yet
                    continue

                # Get the bicep and waist readings at that exact moment
                f_us, f_vals = item
                sb, b_vals = interpolate(bicep, T)
                sw, w_vals = interpolate(waist, T)

                if "wait" in (sb, sw) and "skip" not in (sb, sw):
                    time.sleep(0.002)            # other board's data still in transit
                    continue
                with fore.lock:
                    # Done with this sample: written below, or skipped because another
                    # board has no data for that moment. (Only remove it if it's still
                    # the oldest one; a forearm reboot may have cleared the queue.)
                    if fore.samples and fore.samples[0] is item:
                        fore.samples.popleft()
                if "skip" in (sb, sw):
                    continue

                if T0 is None:
                    T0 = T

                # Work out the angles (0 = hanging down) and the elbow angle between them
                fore_t  = tilt_from_down(*f_vals[:3])
                bicep_t = tilt_from_down(*b_vals[:3])
                waist_t = tilt_from_down(*w_vals[:3])
                elbow = fore_t - bicep_t

                # Write the row: label, time in seconds, raw data for all 3 boards, angles
                w.writerow([args.label, round((T - T0) / 1e6, 4)]
                           + f_vals
                           + [round(x, 3) for x in b_vals]
                           + [round(x, 3) for x in w_vals]
                           + [round(fore_t, 2), round(bicep_t, 2),
                              round(waist_t, 2), round(elbow, 2)])

                if baseline is None:
                    baseline = (bicep_t, waist_t)

                # Update the live readout 5 times per second
                # (and push rows to disk, so the live bridge sees them right away)
                if time.time() - last_print >= 0.2:
                    last_print = time.time()
                    f.flush()
                    err = max(b.err_ms or 0 for b in boards)
                    print(f"\relbow {elbow:6.1f} deg | "
                          f"upper-arm drift {bicep_t - baseline[0]:+6.1f} | "
                          f"torso lean {waist_t - baseline[1]:+6.1f} | "
                          f"sync +/-{err:.1f} ms   ", end="", flush=True)
        except KeyboardInterrupt:       # Ctrl+C ends the recording
            print(f"\nSaved {fname}")
        finally:                        # always stop threads and release the ports
            stop.set()
            for b in boards:
                b.link.close()


if __name__ == "__main__":
    main()