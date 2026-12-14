"""The UDP transport of ADR-005: the Python sender, and the C++ receiver seen end to end.

Byte-identical tracks over UDP and from file is checked by ``scripts/udp_replay.sh``
in CI on three scenarios. What is checked here is what that cannot reach: that the
sender sends each line unchanged and paces by ``t_s``, and that when datagrams are
late, junk or lost the tracker still finishes and *says so* -- on stdout and in
run.log -- rather than producing tracks from an unknown subset of the input.
"""

from __future__ import annotations

import json
import re
import socket
import subprocess
import time
from pathlib import Path

import pytest

from mstt.io.udp_sender import end_marker, send_run
from mstt.sim.generate import generate_run, summary_as_dict
from mstt.sim.scenario import Scenario

REPO = Path(__file__).resolve().parents[2]
TRACKER = REPO / "build" / "apps" / "tracker"


def _record(meas_id: int, t_s: float) -> str:
    # Deliberately unusual spacing and number forms: a sender that re-encoded the
    # JSON would change them, and the test would see it.
    return (
        f'{{"meas_id":{meas_id},  "t_s":{t_s!r}, "sensor_id":"radar_0", '
        '"sensor_type":"radar", "frame":"sensor_polar", '
        '"values":{"range_m":4.00e2, "bearing_rad":0.5}, '
        '"covariance":[[4.0,0.0],[0.0,1e-4]]}'
    )


@pytest.fixture
def listener():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", 0))
    sock.settimeout(2.0)
    yield sock
    sock.close()


def _drain(sock: socket.socket) -> list[bytes]:
    received = []
    while True:
        datagram = sock.recv(65536)
        received.append(datagram)
        if b"end_of_stream" in datagram:
            return received


def test_each_line_is_sent_byte_for_byte_then_the_end_marker(tmp_path, listener):
    lines = [_record(1, 0.0), _record(2, 0.1), _record(3, 0.1)]
    path = tmp_path / "measurements.jsonl"
    path.write_text("\n".join(lines) + "\n\n")  # a trailing blank line is not a record

    sent = send_run(path, listener.getsockname()[1], speed=0.0)

    received = _drain(listener)
    assert sent == 3
    assert received[:3] == [line.encode() for line in lines]
    assert json.loads(received[3]) == {"end_of_stream": True, "records_sent": 3}


def test_the_end_marker_is_repeated_so_one_dropped_copy_does_not_hide_the_losses(
    tmp_path, listener
):
    path = tmp_path / "measurements.jsonl"
    path.write_text(_record(1, 0.0) + "\n")
    waits = []
    send_run(path, listener.getsockname()[1], speed=0.0, sleep=waits.append)

    markers = [listener.recv(65536) for _ in range(4)][1:]
    assert [json.loads(m) for m in markers] == [{"end_of_stream": True, "records_sent": 1}] * 3
    assert waits == [0.2, 0.2], "copies spaced, so a backlog can drain between them"


def test_records_are_released_at_t_s_divided_by_speed(tmp_path, listener):
    path = tmp_path / "measurements.jsonl"
    path.write_text("\n".join([_record(1, 0.0), _record(2, 1.0), _record(3, 3.0)]) + "\n")
    now = [100.0]
    waits = []

    def sleep(seconds):
        waits.append(seconds)
        now[0] += seconds

    send_run(path, listener.getsockname()[1], speed=2.0, clock=lambda: now[0], sleep=sleep)

    # Due at 100.0, 100.5 and 101.5: the first is not waited for at all. Then the end
    # marker's spacing.
    assert waits == pytest.approx([0.5, 1.0, 0.2, 0.2])


def test_speed_zero_never_waits_between_records(tmp_path, listener):
    path = tmp_path / "measurements.jsonl"
    path.write_text(_record(1, 0.0) + "\n" + _record(2, 50.0) + "\n")
    waits = []
    send_run(path, listener.getsockname()[1], speed=0.0, sleep=waits.append)
    assert waits == [0.2, 0.2], "only the end marker's spacing"


@pytest.mark.parametrize("speed", [-1.0, float("inf"), float("nan")])
def test_an_unusable_speed_is_refused(tmp_path, speed):
    path = tmp_path / "measurements.jsonl"
    path.write_text(_record(1, 0.0) + "\n")
    with pytest.raises(ValueError, match="speed"):
        send_run(path, 9, speed=speed)


def test_a_line_without_a_time_is_refused_when_pacing(tmp_path, listener):
    path = tmp_path / "measurements.jsonl"
    path.write_text('{"meas_id": 1}\n')
    with pytest.raises(ValueError, match=":1: no usable t_s"):
        send_run(path, listener.getsockname()[1], speed=1.0)


# --- through the real tracker -------------------------------------------------------


def _start_tracker(run: Path) -> tuple[subprocess.Popen, int]:
    process = subprocess.Popen(
        [str(TRACKER), "--run", str(run), "--udp", "0", "--udp-idle-timeout", "5"],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    line = process.stdout.readline()
    match = re.match(r"listening on udp 127\.0\.0\.1:(\d+)", line)
    if not match:
        process.kill()
        raise AssertionError(f"tracker did not report a port: {line!r}")
    return process, int(match.group(1))


@pytest.fixture(scope="module")
def g_source(tmp_path_factory):
    """G generated here rather than read from data/runs, which is git-ignored and, in
    the Docker image, not yet generated when the unit tests run."""
    if not TRACKER.is_file():
        pytest.skip("C++ tracker not built")
    source = tmp_path_factory.mktemp("G_source")
    scenario = Scenario.from_yaml(REPO / "config" / "scenarios" / "G_single_clean.yaml")
    summary = generate_run(scenario, source)
    (source / "run_summary.json").write_text(json.dumps(summary_as_dict(summary)))
    return source


@pytest.fixture
def g_run(g_source, tmp_path):
    """A fresh run directory for the UDP tracker: G's summary, no measurements file."""
    (tmp_path / "run_summary.json").write_bytes((g_source / "run_summary.json").read_bytes())
    return g_source, tmp_path


def test_late_junk_and_lost_datagrams_are_reported_and_the_run_still_finishes(g_run):
    source, run = g_run
    lines = (source / "measurements.jsonl").read_bytes().splitlines()
    process, port = _start_tracker(run)

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        for index, line in enumerate(lines):
            if index == 100:
                continue  # lost
            if index == 200:
                sock.sendto(b"\x00 not a record", ("127.0.0.1", port))
            sock.sendto(line, ("127.0.0.1", port))
            if index == 300:
                sock.sendto(lines[10], ("127.0.0.1", port))  # a duplicate, long late
            if index % 50 == 0:
                time.sleep(0.001)  # stay well inside a small receive buffer
        sock.sendto(end_marker(len(lines) + 2), ("127.0.0.1", port))

    stdout, _ = process.communicate(timeout=30)
    assert process.returncode == 0, stdout
    accepted = len(lines) - 1
    assert (
        f"udp               : {accepted} accepted of {len(lines) + 1} datagrams; "
        "1 late, 1 malformed, 1 lost"
    ) in stdout

    log = [json.loads(line) for line in (run / "run.log").read_text().splitlines()]
    warnings = [r["message"] for r in log if r["component"] == "udp" and r["severity"] == "warning"]
    assert warnings == [
        "1 datagram(s) dropped as late, each earlier than a record already processed",
        "1 datagram(s) dropped as malformed, not a measurement record",
        "1 datagram(s) lost, sent but never received",
    ]
    assert len((run / "tracks.jsonl").read_text().splitlines()) == accepted


def test_without_an_end_marker_the_tracker_stops_on_its_idle_timeout_and_says_so(g_run):
    source, run = g_run
    lines = (source / "measurements.jsonl").read_bytes().splitlines()[:50]
    process, port = _start_tracker(run)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        for line in lines:
            sock.sendto(line, ("127.0.0.1", port))

    stdout, _ = process.communicate(timeout=30)
    assert process.returncode == 0, stdout
    assert "unknown lost (no end marker: idle timeout)" in stdout
    log = (run / "run.log").read_text()
    assert "stream ended by the idle timeout; losses cannot be counted" in log
