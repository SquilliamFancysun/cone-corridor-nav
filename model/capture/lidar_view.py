"""Live Foxglove view of an LDRobot lidar, with gamepad-triggered recording.

Runs on the car in its own pane, alongside DonkeyCar driving by wire — the
lidar is not the camera, so nothing here contends with capture_cones.py and all
three can run at once.

    python lidar_view.py --session-label lot-A

Then connect Foxglove Studio on the laptop to ws://<car-ip>:8765 — the car's IP
or its .local name, never the ssh alias, which only ssh can resolve.

Not a ROS node, for the same reason capture_cones.py is not one: a recording
that needs the class container up to replay is a recording a teammate cannot
use on a laptop. ld06.py decodes the wire format into a plain Scan, which is
what cone_perception/clustering.py consumes.

Only one process may hold the serial port. Do not run the container's lidar
driver at the same time as this.

The LD06 is the default. The v2 car's STL-27L speaks the same packets at four
times the baud, and on a bench there is no gamepad and nothing worth recording:

    python lidar_view.py --lidar stl27l --view-only --port /dev/cu.usbserial-0001
"""

import argparse
import math
import os
import select
import sys
import time
from contextlib import ExitStack

import calibrate
from ld06 import LD06Decoder, ScanAssembler, bin_scan
from session import ScanSessionWriter

try:
    from joystick import DEFAULT_DEVICE, Joystick, JoystickNotFound
except ImportError:  # pragma: no cover - joystick.py ships beside this file
    DEFAULT_DEVICE = "/dev/input/js0"
    Joystick = JoystickNotFound = None

# By-id, never ttyUSB0: the positional name renumbers the moment anything else
# joins the bus. See docs/hardware-baseline.md.
DEFAULT_PORT = ("/dev/serial/by-id/"
                "usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0")
# The LDRobot units this tool has met. Both put the same 47-byte packet on the
# wire, so ld06.py decodes either; what differs is the baud, how many points a
# revolution holds, and what a silent port usually means. The STL-27L figures
# are the 2026-12-02 bench measurement: packets decode at 921600 and at nothing
# slower, ~84.6 KB/s, 2160-2172 points a revolution at 9.95 Hz.
LIDARS = {
    "ld06": {
        "name": "LDRobot LD06",
        "baud": 230400,
        "bins": 450,  # ~0.8 deg, close to the sensor's own angular resolution
        "min_bytes_per_s": 15000,
        "nominal": "~19 KB/s",
        "baseline": "docs/hardware-baseline.md",
        "silent": ("  Not a single byte arrived. The LD06 is powered but not "
                   "talking — suspect a\n  charge-only micro-USB cable, which "
                   "spins the motor and lights both LEDs\n  while carrying no "
                   "data. Test the cable on a phone or USB stick."),
    },
    "stl27l": {
        "name": "LDRobot STL-27L",
        "baud": 921600,
        "bins": 2160,  # 0.167 deg, one bin per point
        "min_bytes_per_s": 67000,
        "nominal": "~85 KB/s",
        "baseline": "the STL-27L bench figures in docs/v2-setup.md",
        # Its adapter is a bare USB-to-TTL board on loose leads, so the failure
        # is a wiring one: the board's pins are named from its own side.
        "silent": ("  Not a single byte arrived. If the motor is spinning, "
                   "power is fine and the\n  data lead is on the wrong pin: the "
                   "lidar's Tx goes to the adapter's RXD,\n  not TXD. The "
                   "fourth lead is PWM, a speed input that carries no data."),
    },
}
# The v1 drive tools (fusion_view, drive_corridor, drive_junction) open the
# LD06 with this, so it stays the LD06's.
BAUD = LIDARS["ld06"]["baud"]

# Declared rather than left to the SDK's placeholder, so the MCAP is
# self-describing: /scan_raw is the lossless copy of the scan, and a copy that
# only Foxglove can interpret is not much of an archive.
RAW_SCHEMA = {
    "type": "object",
    "title": "LD06RawScan",
    "description": "One revolution, sensor bearings uncorrected for mount sign or yaw.",
    "properties": {
        "t": {"type": "number", "description": "seconds since the first scan"},
        "speed_hz": {"type": "number"},
        "angles_deg": {"type": "array", "items": {"type": "number"},
                       "description": "sensor bearing, clockwise from above"},
        "ranges_mm": {"type": "array", "items": {"type": "integer"},
                      "description": "0 means no return, not a hit at the origin"},
        "intensities": {"type": "array", "items": {"type": "integer"}},
    },
}

STATUS_SCHEMA = {
    "type": "object",
    "title": "LidarLinkHealth",
    "properties": {
        "bytes_per_s": {"type": "integer"},
        "packets_per_s": {"type": "number"},
        "packets_ok": {"type": "integer"},
        "packets_bad": {"type": "integer"},
        "crc_drop_rate": {"type": "number"},
        "scans": {"type": "integer"},
        "points_per_scan": {"type": "integer"},
        "recording": {"type": "boolean"},
    },
}


def open_serial(port, baud):
    """Open the lidar port, or exit with the diagnosis that usually applies."""
    try:
        import serial
    except ImportError:
        raise SystemExit(
            "error: needs pyserial.\n"
            "       source ~/env/bin/activate  (donkeycar already depends on it)\n"
            "       or: pip install pyserial")
    try:
        return serial.Serial(port, baud, timeout=0.05)
    except serial.SerialException as exc:
        raise SystemExit(
            f"error: cannot open {port}\n"
            f"       {exc}\n"
            f"       ls -l /dev/serial/by-id/ to see what is actually attached.\n"
            f"       A spinning motor and lit LEDs prove nothing: a charge-only\n"
            f"       micro-USB cable powers the LD06 while carrying no data, and\n"
            f"       the port then never appears. See docs/hardware-baseline.md.")


class Sinks:
    """Foxglove channels feeding the live server and the MCAP file.

    Degrades to a no-op if foxglove-sdk is missing rather than taking the run
    down with it: a failed pip install at the track must not cost the data.
    scans.jsonl is written either way.
    """

    def __init__(self, frame_id="lidar", parent_frame="base_link", mount=(0.0, 0.0, 0.0),
                 mount_yaw=0.0):
        self.frame_id = frame_id
        self.parent_frame = parent_frame
        self.mount = mount
        self.mount_yaw = mount_yaw
        self.available = False
        self.reason = None
        try:
            import foxglove
            try:
                from foxglove import messages as schemas
            except ImportError:  # SDKs before the messages/schemas rename
                from foxglove import schemas
            from foxglove.channels import FrameTransformChannel, LaserScanChannel
        except ImportError as exc:
            self.reason = str(exc)
            return

        self._foxglove = foxglove
        self._s = schemas
        self.scan_ch = LaserScanChannel("/scan")
        self.tf_ch = FrameTransformChannel("/tf")
        self.raw_ch = foxglove.Channel("/scan_raw", schema=RAW_SCHEMA)
        self.status_ch = foxglove.Channel("/lidar_status", schema=STATUS_SCHEMA)
        self.available = True

    def open_mcap(self, path):
        return self._foxglove.open_mcap(path)

    def start_server(self, host, port):
        return self._foxglove.start_server(name="cone-car lidar", host=host, port=port)

    def _stamp(self, wall_s):
        return self._s.Timestamp.from_epoch_secs(wall_s)

    def log_transform(self, wall_s):
        """base_link -> lidar, so the scan sits where the sensor actually is."""
        x, y, z = self.mount
        half = self.mount_yaw / 2.0
        self.tf_ch.log(self._s.FrameTransform(
            timestamp=self._stamp(wall_s),
            parent_frame_id=self.parent_frame,
            child_frame_id=self.frame_id,
            translation=self._s.Vector3(x=x, y=y, z=z),
            rotation=self._s.Quaternion(x=0.0, y=0.0, z=math.sin(half), w=math.cos(half)),
        ))

    def log_scan(self, scan, wall_s, bins, mirror, angle_offset):
        log_time = int(wall_s * 1e9)
        ranges = bin_scan(scan, bins=bins, mirror=mirror, angle_offset_deg=angle_offset)
        self.scan_ch.log(self._s.LaserScan(
            timestamp=self._stamp(wall_s),
            frame_id=self.frame_id,
            start_angle=0.0,
            end_angle=2 * math.pi * (bins - 1) / bins,
            ranges=ranges,
            intensities=[],
        ), log_time=log_time)
        # Binning is for what gets drawn. The raw bearings go in untouched, so
        # the MCAP is not a lossy version of scans.jsonl.
        self.raw_ch.log({
            "t": round(scan.t, 4),
            "speed_hz": round(scan.speed_hz, 3),
            "angles_deg": [round(a, 2) for a in scan.angles_deg],
            "ranges_mm": list(scan.ranges_mm),
            "intensities": list(scan.intensities),
        }, log_time=log_time)
        self.log_transform(wall_s)

    def log_status(self, status, wall_s):
        self.status_ch.log(status, log_time=int(wall_s * 1e9))


def health(decoder, elapsed, scans, points):
    """The numbers docs/hardware-baseline.md calls a healthy LD06."""
    return {
        "bytes_per_s": int(decoder.bytes_in / elapsed) if elapsed else 0,
        "packets_per_s": round(decoder.packets_ok / elapsed, 1) if elapsed else 0.0,
        "packets_ok": decoder.packets_ok,
        "packets_bad": decoder.packets_bad,
        "crc_drop_rate": round(decoder.drop_rate, 5),
        "scans": scans,
        "points_per_scan": points,
    }


def run_selftest(port, seconds, lidar="ld06", baud=None):
    """Three seconds of link stats, then exit. The §3 re-verification check."""
    preset = LIDARS[lidar]
    baud = preset["baud"] if baud is None else baud
    handle = open_serial(port, baud)
    time.sleep(0.3)
    handle.reset_input_buffer()
    decoder, assembler = LD06Decoder(), ScanAssembler()
    scans, last = 0, 0
    t0 = time.monotonic()
    speeds = []
    while time.monotonic() - t0 < seconds:
        for packet in decoder.feed(handle.read(4096)):
            speeds.append(packet.speed_hz)
            scan = assembler.add(packet)
            if scan is not None:
                scans += 1
                last = len(scan)
    handle.close()
    elapsed = time.monotonic() - t0
    stats = health(decoder, elapsed, scans, last)
    hz = sum(speeds) / len(speeds) if speeds else 0.0

    print(f"{stats['bytes_per_s']} B/s  {stats['packets_per_s']} packets/s  "
          f"{hz:.2f} Hz  {scans} scans  {last} points/scan")
    print(f"CRC: {decoder.packets_ok} ok, {decoder.packets_bad} bad "
          f"({stats['crc_drop_rate'] * 100:.2f}%)")

    if decoder.packets_ok == 0:
        # The failure that costs the most time on this car, and it does not
        # look like a data problem: the motor spins and both LEDs light.
        print("  The port opened but produced no valid packets.")
        if decoder.bytes_in == 0:
            print(preset["silent"])
        else:
            print(f"  {decoder.bytes_in} bytes arrived but none decoded "
                  f"({decoder.packets_bad} failed CRC).\n"
                  f"  Wrong baud ({baud}) or wrong --lidar for this unit, or "
                  f"something else is on this port.")
        return 1

    ok = True
    if not 9.9 <= hz <= 10.1:
        print(f"  warning: rotation {hz:.2f} Hz is outside the 9.9-10.1 baseline. "
              f"Check the lidar's 5 V rail — the hub, not the Pi.")
        ok = False
    if decoder.drop_rate > 0.01:
        print(f"  warning: {stats['crc_drop_rate'] * 100:.1f}% of packets fail CRC. "
              f"Suspect the cable before the code.")
        ok = False
    if stats["bytes_per_s"] < preset["min_bytes_per_s"]:
        print(f"  warning: {stats['bytes_per_s']} B/s is below the "
              f"{preset['nominal']} baseline.")
        ok = False
    if ok:
        print(f"  matches {preset['baseline']}.")
    return 0 if ok else 1


def collect_scans(handle, count, timeout=20.0):
    """Read `count` whole revolutions, or as many as arrive before the timeout.

    Fresh decoder and assembler each time: the assembler discards its first
    revolution by design, and joining mid-rotation is exactly what happens when
    a pose starts, so reusing one across poses would fold half a revolution of
    the previous pose into this one.
    """
    decoder, assembler = LD06Decoder(), ScanAssembler()
    scans = []
    t0 = time.monotonic()
    while len(scans) < count and time.monotonic() - t0 < timeout:
        chunk = handle.read(4096)
        if not chunk:
            time.sleep(0.002)
            continue
        for packet in decoder.feed(chunk):
            scan = assembler.add(packet)
            if scan is not None:
                scans.append(scan)
    return scans, decoder


def wait_for_go(prompt, handle, joystick, button):
    """Block until Enter or the record button, draining the port meanwhile.

    The draining matters: the kernel buffer fills in a couple of seconds at
    19 KB/s, and a pose measured from bytes captured while the cone was still
    being carried into place is worse than no measurement, because it looks
    fine.
    """
    sys.stdout.write(prompt)
    sys.stdout.flush()
    while True:
        handle.read(4096)
        if joystick is not None and joystick.connected:
            for event in joystick.poll():
                if event.pressed and event.number == button:
                    print()
                    return
        if select.select([sys.stdin], [], [], 0)[0]:
            sys.stdin.readline()
            return


def parse_bearings(text):
    """"45,-45" -> [45.0, -45.0], car bearings, counterclockwise from forward."""
    try:
        values = [float(part) for part in text.split(",") if part.strip()]
    except ValueError:
        raise ValueError(f"cannot read --cal-bearings {text!r} as a list of degrees")
    if len(values) < 2:
        raise ValueError(
            "--cal-bearings needs at least two poses: one cone cannot separate a "
            "mirrored sign from a yaw offset, since both fit a single point exactly")
    return values


def run_calibration(args):
    """Measure the bearing convention from cones at known bearings.

    The procedure README.md describes by eye, done with arithmetic and written
    down. Prints the flags, and saves them so the next recording run picks them
    up without anyone retyping a sign at a track.
    """
    joystick = None
    if not args.no_joystick and Joystick is not None:
        try:
            joystick = Joystick(args.device)
        except JoystickNotFound:
            # Not fatal here: unlike recording, this loop has a keyboard.
            print("note: no gamepad; press Enter at each pose instead.")

    try:
        bearings = parse_bearings(args.cal_bearings)
    except ValueError as exc:
        raise SystemExit(f"error: {exc}")

    for flag in ("mount_x", "mount_y", "mount_z", "mount_yaw"):
        if getattr(args, flag) is None:
            setattr(args, flag, 0.0)

    target_mm = args.cal_range * 1000.0
    tol_mm = args.cal_tolerance * 1000.0
    handle = open_serial(args.port, args.baud)
    time.sleep(0.3)
    handle.reset_input_buffer()

    print(f"Bearing calibration — {len(bearings)} poses, cone at "
          f"{args.cal_range:.2f} m, accepting {(target_mm - tol_mm) / 1000:.2f}"
          f"-{(target_mm + tol_mm) / 1000:.2f} m.")
    print("Clear everything else out of that range band, and stand outside it.")

    observations = []
    all_scans = []
    last_decoder = None
    try:
        for bearing in bearings:
            side = "LEFT" if bearing > 0 else "RIGHT" if bearing < 0 else "AHEAD"
            wait_for_go(
                f"\n  Place the cone {args.cal_range:.2f} m away, "
                f"{abs(bearing):.0f} deg {side} of straight ahead.\n"
                f"  Stand clear, then press Enter"
                + (f" or button {args.record_button}" if joystick else "") + ": ",
                handle, joystick, args.record_button)

            handle.reset_input_buffer()
            scans, last_decoder = collect_scans(handle, args.cal_scans)
            all_scans.extend(scans)
            if not scans:
                raise SystemExit(
                    "error: no complete revolutions arrived. Run --selftest.")

            obs = calibrate.measure_pose(scans, bearing, target_mm, tol_mm)
            if obs is None:
                raise SystemExit(
                    f"error: nothing found between "
                    f"{(target_mm - tol_mm) / 1000:.2f} and "
                    f"{(target_mm + tol_mm) / 1000:.2f} m in any of "
                    f"{len(scans)} scans.\n"
                    f"       The cone is outside the range band, too small a "
                    f"target at this\n       distance, or below the scan plane. "
                    f"Widen with --cal-tolerance, or\n       check the height of "
                    f"the lidar against the height of the cone.")

            print(f"    sensor bearing {obs.bearing_deg:7.2f} deg   "
                  f"{obs.range_mm / 1000:.3f} m   "
                  f"{obs.points:.1f} pts/scan   "
                  f"+-{obs.spread_deg:.2f} deg over {obs.scans} scans")
            if obs.spread_deg > 2.0:
                print(f"    warning: {obs.spread_deg:.1f} deg of scatter across "
                      f"scans. Something moved, or a different\n"
                      f"             object won on some scans.")
            if obs.ambiguous_scans:
                print(f"    warning: a second object was in the range band on "
                      f"{obs.ambiguous_scans}/{obs.scans} scans.\n"
                      f"             The larger one was taken. Clear the area "
                      f"and re-run.")
            observations.append(obs)
    finally:
        handle.close()
        if joystick is not None:
            joystick.close()

    try:
        solution = calibrate.solve_convention(observations)
    except ValueError as exc:
        raise SystemExit(f"error: {exc}")

    arcs = calibrate.chassis_arcs(all_scans)

    print("\n" + "-" * 68)
    print(f"  mirror        {solution.mirror}")
    print(f"  angle offset  {solution.angle_offset_deg:+.2f} deg")
    print(f"  residual      {solution.residual_deg:.2f} deg "
          f"(the opposite sign: {solution.rival_residual_deg:.2f} deg)")
    print("-" * 68)

    for obs in observations:
        got = solution.car_bearing(obs.bearing_deg)
        print(f"  cone at {obs.expected_deg:+6.1f} deg reads "
              f"{got:+6.1f} deg   (off by {abs(calibrate.wrap180(got - obs.expected_deg)):.2f} deg)")

    ok = True
    if not solution.decisive:
        # Both signs fit about as well, which means the poses did not actually
        # test the thing this whole procedure exists to test.
        print("\n  warning: the two signs fit almost equally well "
              f"({solution.residual_deg:.1f} vs {solution.rival_residual_deg:.1f} deg).")
        print("           The poses did not separate them. Use one cone well "
              "left and one well right.")
        ok = False
    if solution.residual_deg > 5.0:
        print(f"\n  warning: {solution.residual_deg:.1f} deg residual — the poses "
              f"disagree about the offset.")
        print("           Check that the cone really sat at the bearings you "
              "told the tool, measured\n           from the lidar, not from the "
              "bumper.")
        ok = False

    if arcs:
        print("\n  Self-returns (the car, not the world), sensor bearings:")
        for arc in arcs:
            print(f"    {arc.start_deg:5.0f}-{arc.end_deg:5.0f} deg  "
                  f"{arc.near_mm:.0f}-{arc.far_mm:.0f} mm   "
                  f"-> car bearing {solution.car_bearing(arc.mid_deg):+.0f} deg "
                  f"+-{arc.width_deg / 2:.0f} deg")
        widest = max(arcs, key=lambda a: a.width_deg)
        skew = calibrate.wrap180(solution.car_bearing(widest.mid_deg) - 180.0)
        print("\n  The chassis should sit behind the lidar: car bearing 180 deg.")
        print(f"  The widest arc is centred {abs(skew):.0f} deg "
              f"{'left' if skew > 0 else 'right'} of that.")
        if abs(skew) > 20.0:
            print("  That is a lot. Either the lidar is mounted well off the "
                  "car's centreline\n  (say so with --mount-y) or the offset "
                  "above is wrong.")
    else:
        print("\n  No persistent near returns: nothing of the car is in the "
              "scan plane.")

    mount = {"x": args.mount_x, "y": args.mount_y, "z": args.mount_z,
             "yaw_deg": args.mount_yaw}
    health_stats = None
    if last_decoder is not None:
        health_stats = {"crc_drop_rate": round(last_decoder.drop_rate, 5)}
    record = calibrate.build_record(
        solution, arcs=arcs, mount=mount, health=health_stats,
        notes=args.notes, git_commit=tool_commit(), target_mm=target_mm)
    path = calibrate.save(record, args.calibration)

    print(f"\n  Saved to {path}")
    print("  lidar_view.py now uses these unless you override them. "
          "Explicitly, they are:")
    print(f"\n      python lidar_view.py --session-label lot-A "
          f"{solution.flags()}\n")
    print("  Copy that line into model/capture/README.md, under "
          "'verified mount flags'.")
    return 0 if ok else 1


def tool_commit():
    """Commit stamped in by deploy.sh, since the car has no git repo."""
    version_file = os.path.join(os.path.dirname(os.path.abspath(__file__)), "VERSION")
    try:
        with open(version_file) as fh:
            return fh.read().strip() or None
    except OSError:
        return None


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--session-label", default="session",
                        help="describes the conditions, e.g. lot-A; becomes the "
                             "session directory name")
    parser.add_argument("--out-root", default="~/lidar_capture")
    parser.add_argument("--port", default=DEFAULT_PORT,
                        help="lidar serial device; by-id by default because "
                             "ttyUSB0 is positional and renumbers")
    parser.add_argument("--lidar", choices=sorted(LIDARS), default="ld06",
                        help="which LDRobot unit is on the port; sets the baud "
                             "and the default --bins (default: ld06)")
    parser.add_argument("--baud", type=int, default=None,
                        help="serial baud, overriding the --lidar preset")
    parser.add_argument("--host", default="0.0.0.0",
                        help="Foxglove server bind address; the SDK default of "
                             "127.0.0.1 is unreachable from the laptop (default: 0.0.0.0)")
    parser.add_argument("--port-ws", type=int, default=8765, help="Foxglove server port")
    # None so the --lidar preset can fill it: 450 bins would throw away four
    # of every five STL-27L points before they were drawn.
    parser.add_argument("--bins", type=int, default=None,
                        help="angular bins for the drawn scan (default: from "
                             "--lidar, 450 for the LD06 and 2160 for the STL-27L)")
    # Both default to None, not to False/0.0, so "not given" is
    # distinguishable from "deliberately zero" — that is what lets
    # calibration.json fill them in without overriding an explicit flag.
    parser.add_argument("--mirror", action="store_true", default=None,
                        help="flip the bearing sign; set by --calibrate, not by "
                             "reasoning about the mount")
    parser.add_argument("--angle-offset", type=float, default=None,
                        help="degrees of yaw between the lidar's zero and forward")
    # None, not 0.0, for the same reason as --mirror: a mount measured once
    # with a tape belongs in calibration.json, not retyped every run.
    parser.add_argument("--mount-x", type=float, default=None,
                        help="lidar position in base_link, metres (default: from "
                             "calibration.json, else 0)")
    parser.add_argument("--mount-y", type=float, default=None)
    parser.add_argument("--mount-z", type=float, default=None)
    parser.add_argument("--mount-yaw", type=float, default=None, help="degrees")
    parser.add_argument("--device", default=DEFAULT_DEVICE, help="joystick device node")
    parser.add_argument("--record-button", type=int, default=2,
                        help="joystick button that toggles recording; 2 = X, the same "
                             "button capture_cones.py uses, so one press starts and "
                             "stops both sensors together (default: 2)")
    parser.add_argument("--no-joystick", action="store_true",
                        help="record immediately without a gamepad; needs --duration")
    parser.add_argument("--view-only", action="store_true",
                        help="live view with no gamepad and nothing recorded, "
                             "for a lidar on a bench; Ctrl+C to finish")
    parser.add_argument("--duration", type=float, default=None,
                        help="stop after this many seconds of recording")
    parser.add_argument("--no-live", action="store_true",
                        help="skip the Foxglove server; record only")
    parser.add_argument("--no-mcap", action="store_true", help="skip the MCAP file")
    parser.add_argument("--no-jsonl", action="store_true", help="skip scans.jsonl")
    parser.add_argument("--selftest", action="store_true",
                        help="3s of link stats against the hardware baseline, then exit")
    parser.add_argument("--calibrate", action="store_true",
                        help="measure --mirror and --angle-offset from cones at "
                             "known bearings, then save them and exit")
    parser.add_argument("--cal-bearings", default="45,-45",
                        help="car bearings of the calibration poses, degrees "
                             "counterclockwise from forward, left positive "
                             "(default: 45,-45)")
    parser.add_argument("--cal-range", type=float, default=1.0,
                        help="metres from the lidar to the calibration cone")
    parser.add_argument("--cal-tolerance", type=float, default=0.4,
                        help="metres of range either side of --cal-range in which "
                             "the cone is looked for")
    parser.add_argument("--cal-scans", type=int, default=20,
                        help="revolutions measured per pose (default: 20, ~2 s)")
    parser.add_argument("--calibration", default=None,
                        help="path to calibration.json (default: beside this tool)")
    parser.add_argument("--no-calibration", action="store_true",
                        help="ignore calibration.json; use the flags as given")
    parser.add_argument("--dump-raw", default=None,
                        help="also write raw serial bytes here, for test fixtures")
    parser.add_argument("--notes", default=None, help="free text into session.json")
    args = parser.parse_args(argv)

    preset = LIDARS[args.lidar]
    if args.baud is None:
        args.baud = preset["baud"]
    if args.bins is None:
        args.bins = preset["bins"]

    if args.view_only:
        if args.no_live:
            parser.error("--view-only with --no-live would show nothing and record nothing")
        if args.duration is not None:
            parser.error("--duration counts recorded seconds, and --view-only records none")
    if (args.no_joystick and args.duration is None
            and not (args.selftest or args.calibrate or args.view_only)):
        # Recording without a gamepad has nothing to end it. Calibration ends
        # itself after the last pose, so there it is a normal way to run.
        parser.error("--no-joystick needs --duration (nothing would ever stop it)")
    if args.no_mcap and args.no_jsonl:
        parser.error("--no-mcap and --no-jsonl together would record nothing")
    if args.bins < 8:
        parser.error(f"--bins {args.bins} is too coarse to be worth drawing")
    if args.calibration is None:
        args.calibration = calibrate.default_path()
    if args.calibrate:
        if args.cal_scans < 1:
            parser.error("--cal-scans must be at least 1")
        if args.cal_tolerance <= 0 or args.cal_range <= 0:
            parser.error("--cal-range and --cal-tolerance are metres, and positive")
    return args


def resolve_mount(args, record):
    """Fill the mount offsets from calibration.json, or zero them.

    Zero is a real answer, not a missing one: it declares base_link to be the
    lidar itself, which is fine for a single sensor and wrong the moment the
    scan is put beside the camera's point cloud.
    """
    saved = (record or {}).get("mount") or {}
    measured = False
    for flag, key in (("mount_x", "x"), ("mount_y", "y"), ("mount_z", "z"),
                      ("mount_yaw", "yaw_deg")):
        if getattr(args, flag) is None:
            value = saved.get(key)
            setattr(args, flag, 0.0 if value is None else float(value))
        else:
            measured = True
    if any((args.mount_x, args.mount_y, args.mount_z)):
        measured = True
    if not measured:
        print("note: lidar mount offsets are all zero, so base_link IS the "
              "lidar. Fine on its own;")
        print("      measure --mount-x/-y/-z before comparing a scan with the "
              "camera's cloud.")
    return {"x": args.mount_x, "y": args.mount_y, "z": args.mount_z,
            "yaw_deg": args.mount_yaw}


def resolve_convention(args):
    """Settle mirror and angle offset, and say where they came from.

    Recorded into session.json: "these are the numbers" is not provenance, and
    a session captured against an unverified sign should announce itself as one
    rather than be indistinguishable from a calibrated run.
    """
    given = args.mirror is not None or args.angle_offset is not None
    record = None
    if not args.no_calibration:
        try:
            record = calibrate.load(args.calibration)
        except ValueError as exc:
            raise SystemExit(f"error: {exc}")

    if given:
        args.mirror = bool(args.mirror)
        args.angle_offset = args.angle_offset or 0.0
        source = "command line"
        args._calibration_record = record
        if record and (record["mirror"] != args.mirror
                       or abs(record["angle_offset_deg"] - args.angle_offset) > 0.5):
            print(f"note: overriding {args.calibration} "
                  f"(mirror={record['mirror']}, "
                  f"offset={record['angle_offset_deg']:+.1f} deg).")
        return source

    if record:
        args.mirror = bool(record["mirror"])
        args.angle_offset = float(record["angle_offset_deg"])
        stamp = record.get("measured_utc", "unknown date")
        print(f"Bearing convention from {args.calibration} ({stamp}): "
              f"mirror={args.mirror}, offset={args.angle_offset:+.1f} deg")
        args._calibration_record = record
        return f"calibration.json {stamp}"

    args.mirror = False
    args.angle_offset = 0.0
    args._calibration_record = record
    # Not fatal — the raw bearings go into the recording untouched, so this is
    # fixable at a desk. But it is the error that looks like nothing.
    if args.no_calibration:
        print("warning: --no-calibration, and no --mirror/--angle-offset to replace it.")
    else:
        print("warning: no calibration found and no --mirror/--angle-offset given.")
    print("         The bearing sign is unverified: a mirrored corridor looks "
          "entirely correct")
    print("         until the centerline steers into the wrong boundary. Run:")
    print("           python lidar_view.py --calibrate")
    return "uncalibrated"


def main(argv=None):
    args = parse_args(argv)

    if args.selftest:
        return run_selftest(args.port, 3.0, args.lidar, args.baud)

    if args.calibrate:
        return run_calibration(args)

    convention_source = resolve_convention(args)
    mount = resolve_mount(args, getattr(args, "_calibration_record", None))
    if args.angle_offset and args.mount_yaw:
        # log_scan rotates the bearings by --angle-offset and log_transform
        # rotates the whole frame by --mount-yaw, so setting both applies the
        # yaw twice and the scan lands at double the angle.
        print(f"warning: --angle-offset {args.angle_offset:+.1f} and --mount-yaw "
              f"{args.mount_yaw:+.1f} both rotate the scan.")
        print("         The calibrated offset already points the bearings "
              "forward; leave --mount-yaw at 0.")

    joystick = None
    if not (args.no_joystick or args.view_only):
        if Joystick is None:
            raise SystemExit("error: joystick.py not importable; use --no-joystick --duration N")
        try:
            joystick = Joystick(args.device)
        except JoystickNotFound as exc:
            raise SystemExit(
                f"error: {exc}\n"
                f"       (or run with --no-joystick --duration N to record without one)")

    sinks = Sinks(mount=(args.mount_x, args.mount_y, args.mount_z),
                  mount_yaw=math.radians(args.mount_yaw))
    if not sinks.available:
        if args.view_only:
            raise SystemExit(
                f"error: foxglove-sdk is not available ({sinks.reason}), and the\n"
                f"       live view is all --view-only does.\n"
                f"       pip install foxglove-sdk   (needs Python 3.10+)")
        if args.no_jsonl:
            raise SystemExit(
                f"error: foxglove-sdk is not available ({sinks.reason}), so the MCAP\n"
                f"       cannot be written, and --no-jsonl disables the other half.\n"
                f"       This run would record nothing. Drop --no-jsonl, or:\n"
                f"       pip install foxglove-sdk   (needs Python 3.10+)")
        print(f"note: foxglove-sdk not available ({sinks.reason}).")
        print("      No live view and no MCAP; scans.jsonl still records.")
        print("      pip install foxglove-sdk   (needs Python 3.10+)")

    handle = open_serial(args.port, args.baud)
    decoder, assembler = LD06Decoder(), ScanAssembler()
    # Scans carry monotonic time; Foxglove wants wall clock. One offset, taken
    # once, keeps the two consistent across the session.
    wall_offset = time.time() - time.monotonic()

    meta = {
        "port": args.port,
        "baud": args.baud,
        "lidar": LIDARS[args.lidar]["name"],
        "direction": "cw_native",
        "mirrored": args.mirror,
        "angle_offset_deg": args.angle_offset,
        "convention_source": convention_source,
        "mount": mount,
        "bins": args.bins,
        "track": "data/layouts/track_v1.md",
        "git_commit": tool_commit(),
    }

    with ExitStack() as stack:
        stack.callback(handle.close)
        if joystick is not None:
            stack.callback(joystick.close)
        raw_dump = None
        if args.dump_raw:
            raw_dump = stack.enter_context(open(os.path.expanduser(args.dump_raw), "wb"))

        if sinks.available and not args.no_live:
            server = sinks.start_server(args.host, args.port_ws)
            stack.callback(server.stop)
            print(f"Foxglove: ws://{args.host}:{args.port_ws}  "
                  f"(connect Studio to ws://<car>:{args.port_ws})")

        time.sleep(0.3)
        handle.reset_input_buffer()

        writer = None
        mcap = None
        recording = False
        recorded_s = 0.0
        started_at = None
        exit_code = 0
        t_start = time.monotonic()
        last_status = 0.0
        last_scan_len = 0
        scans_seen = 0

        def start():
            nonlocal recording, started_at, writer, mcap
            if writer is None:
                writer = ScanSessionWriter(args.out_root, args.session_label, meta,
                                           jsonl=not args.no_jsonl)
                if sinks.available and not args.no_mcap:
                    mcap = stack.enter_context(sinks.open_mcap(writer.mcap_path))
                print(f"\nSession: {writer.dir}")
            started_at = time.monotonic()
            recording = True

        def stop():
            nonlocal recording, recorded_s
            if recording and started_at is not None:
                recorded_s += time.monotonic() - started_at
            recording = False

        if args.view_only:
            print("\nView only: nothing is recorded. Ctrl+C to finish.")
        elif args.no_joystick:
            start()
        else:
            print(f"\nReady. Button {args.record_button} toggles recording. "
                  f"Ctrl+C to finish.")
            print("Live view runs whether or not you are recording.")

        try:
            while True:
                if joystick is not None:
                    if not joystick.connected:
                        print("\nJoystick disconnected — stopping recording.")
                        stop()
                        break
                    for event in joystick.poll():
                        if event.pressed and event.number == args.record_button:
                            stop() if recording else start()
                            state = "REC" if recording else "paused"
                            count = writer.count if writer else 0
                            print(f"\r{state:>6}  {count} scans" + " " * 24)

                chunk = handle.read(4096)
                if chunk:
                    if raw_dump is not None:
                        raw_dump.write(chunk)
                    for packet in decoder.feed(chunk):
                        scan = assembler.add(packet)
                        if scan is None:
                            continue
                        scans_seen += 1
                        last_scan_len = len(scan)
                        wall = scan.t + wall_offset
                        # The live view is always on; recording is what the
                        # button gates. Watching the scan is how you decide
                        # whether a run is worth recording at all.
                        if sinks.available:
                            sinks.log_scan(scan, wall, args.bins, args.mirror,
                                           args.angle_offset)
                        if recording:
                            elapsed = recorded_s + (time.monotonic() - started_at)
                            writer.add_scan(scan)
                            sys.stdout.write(
                                f"\rREC ● {writer.name}  {writer.count} scans  "
                                f"{elapsed:6.1f}s  {scan.speed_hz:5.2f} Hz")
                            sys.stdout.flush()

                now = time.monotonic()
                if sinks.available and now - last_status >= 1.0:
                    stats = health(decoder, now - t_start, scans_seen, last_scan_len)
                    stats["recording"] = recording
                    sinks.log_status(stats, now + wall_offset)
                    last_status = now
                    if not recording:
                        sys.stdout.write(
                            f"\r   live  {scans_seen} scans  "
                            f"{stats['packets_per_s']:.0f} pkt/s  "
                            f"{stats['crc_drop_rate'] * 100:.2f}% CRC drops" + " " * 8)
                        sys.stdout.flush()

                if args.duration is not None and recording:
                    if recorded_s + (time.monotonic() - started_at) >= args.duration:
                        stop()
                        break

                if not chunk:
                    time.sleep(0.002)
        except KeyboardInterrupt:
            stop()
            print("\nInterrupted.")
        finally:
            elapsed = time.monotonic() - t_start
            if writer is not None:
                writer.set_health(**health(decoder, elapsed, scans_seen, last_scan_len))
                path = writer.close(args.notes)
                print(f"\nWrote {writer.count} scans to {path}")
                if decoder.drop_rate > 0.01:
                    print(f"  warning: {decoder.drop_rate * 100:.1f}% of packets failed "
                          f"CRC this session. Check the cable before trusting the data.")
                if mcap is not None:
                    print("Open scans.mcap in Foxglove to scrub it.")
                if not args.no_jsonl:
                    print("scans.jsonl replays with no dependencies installed.")
            elif args.view_only:
                print("\nView closed. Nothing was recorded, as asked.")
            else:
                print("\nNothing recorded.")
                exit_code = 1

    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
