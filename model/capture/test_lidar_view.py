"""The flags that let one tool serve both lidars, and a bench with no gamepad.

The LD06 stays the default, so every command in docs/data-collection.md means
what it meant on the v1 car. `--lidar stl27l` is the v2 unit: same packets,
four times the baud, five times the points. `--view-only` is for a sensor on a
desk, where there is no gamepad to start a recording and nothing worth keeping.
"""

import pytest

import lidar_view
from ld06 import HEADER, PACKET_LEN, POINTS_PER_PACKET, VERLEN, crc8

PACKETS_PER_REV = 180  # x12 points = 2160, the STL-27L's revolution at 10 Hz


def build_packet(start_deg, end_deg):
    body = bytearray((HEADER, VERLEN))
    body += (3600).to_bytes(2, "little")
    body += int(round(start_deg * 100)).to_bytes(2, "little")
    for _ in range(POINTS_PER_PACKET):
        body += (2000).to_bytes(2, "little")
        body.append(200)
    body += int(round(end_deg * 100)).to_bytes(2, "little")
    body += (0).to_bytes(2, "little")
    body.append(crc8(body))
    assert len(body) == PACKET_LEN
    return bytes(body)


def revolutions(count):
    """Whole STL-27L-sized revolutions as one byte string."""
    step = 360.0 / PACKETS_PER_REV
    span = step * (POINTS_PER_PACKET - 1) / POINTS_PER_PACKET
    one = b"".join(build_packet(i * step, i * step + span)
                   for i in range(PACKETS_PER_REV))
    return one * count


class FakePort:
    """Stands in for pyserial: hands over its bytes, then Ctrl+C."""

    def __init__(self, data=b"", interrupt=True):
        self._data = data
        self._interrupt = interrupt
        self.closed = False

    def reset_input_buffer(self):
        pass

    def read(self, size):
        if self._data:
            chunk, self._data = self._data[:size], self._data[size:]
            return chunk
        if self._interrupt:
            raise KeyboardInterrupt
        return b""

    def close(self):
        self.closed = True


class FakeSinks:
    """Records what would have gone to Foxglove, with no SDK and no socket."""

    last = None

    def __init__(self, **kwargs):
        self.available = True
        self.reason = None
        self.scans = []
        self.served = None
        self.stopped = False
        FakeSinks.last = self

    def start_server(self, host, port):
        self.served = (host, port)
        return self

    def stop(self):
        self.stopped = True

    def open_mcap(self, path):
        raise AssertionError("a view-only run must not open an MCAP")

    def log_scan(self, scan, wall_s, bins, mirror, angle_offset):
        self.scans.append((len(scan), bins))

    def log_status(self, status, wall_s):
        pass


# --- presets ------------------------------------------------------------

def test_the_ld06_is_still_the_default():
    """The v1 runbooks pass no --lidar. They must keep getting the LD06."""
    a = lidar_view.parse_args([])
    assert (a.lidar, a.baud, a.bins) == ("ld06", 230400, 450)


def test_the_stl27l_preset_sets_baud_and_bins_together():
    """One bin per point: 450 bins would discard four of every five."""
    a = lidar_view.parse_args(["--lidar", "stl27l"])
    assert (a.baud, a.bins) == (921600, 2160)


def test_explicit_baud_and_bins_beat_the_preset():
    a = lidar_view.parse_args(["--lidar", "stl27l", "--baud", "230400", "--bins", "720"])
    assert (a.baud, a.bins) == (230400, 720)


# --- view only ----------------------------------------------------------

def test_view_only_needs_neither_gamepad_nor_duration():
    a = lidar_view.parse_args(["--view-only"])
    assert a.view_only and a.duration is None


@pytest.mark.parametrize("extra", [["--no-live"], ["--duration", "5"]])
def test_view_only_refuses_flags_that_only_mean_something_when_recording(extra):
    with pytest.raises(SystemExit):
        lidar_view.parse_args(["--view-only"] + extra)


def test_no_joystick_still_needs_a_duration_without_view_only():
    with pytest.raises(SystemExit):
        lidar_view.parse_args(["--no-joystick"])


def test_view_only_streams_scans_and_writes_nothing(monkeypatch, tmp_path, capsys):
    opened = []

    def fake_open(port, baud):
        opened.append((port, baud))
        return FakePort(revolutions(4))

    monkeypatch.setattr(lidar_view, "open_serial", fake_open)
    monkeypatch.setattr(lidar_view, "Sinks", FakeSinks)

    code = lidar_view.main([
        "--lidar", "stl27l", "--view-only", "--no-calibration",
        "--port", "/dev/fake", "--out-root", str(tmp_path)])

    sinks = FakeSinks.last
    assert code == 0
    assert opened == [("/dev/fake", 921600)]
    assert sinks.served is not None and sinks.stopped
    # Four revolutions in: the first is dropped as partial and the last is
    # never closed by a following packet, so two whole ones reach the view.
    assert sinks.scans == [(2160, 2160), (2160, 2160)]
    assert list(tmp_path.iterdir()) == []
    assert "Nothing was recorded, as asked" in capsys.readouterr().out


# --- selftest -----------------------------------------------------------

@pytest.mark.parametrize("lidar, clue", [("ld06", "charge-only"), ("stl27l", "RXD")])
def test_a_silent_port_names_the_cause_that_fits_the_unit(monkeypatch, capsys, lidar, clue):
    """The LD06 goes silent over a charge-only cable. The STL-27L's adapter is
    a bare USB-to-TTL board, and it goes silent with the data lead on TXD."""
    monkeypatch.setattr(lidar_view, "open_serial",
                        lambda port, baud: FakePort(interrupt=False))
    monkeypatch.setattr(lidar_view.time, "sleep", lambda s: None)
    assert lidar_view.run_selftest("/dev/fake", 0.05, lidar) == 1
    assert clue in capsys.readouterr().out


def test_bytes_that_do_not_decode_point_at_the_baud(monkeypatch, capsys):
    """An STL-27L read at the LD06's 230400 delivers plenty of bytes and no packets."""
    monkeypatch.setattr(lidar_view, "open_serial",
                        lambda port, baud: FakePort(b"\x05\x63\xc6\x0c" * 500, interrupt=False))
    monkeypatch.setattr(lidar_view.time, "sleep", lambda s: None)
    assert lidar_view.run_selftest("/dev/fake", 0.05, "ld06") == 1
    assert "Wrong baud (230400)" in capsys.readouterr().out
