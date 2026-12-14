"""Replay a run's measurement stream over UDP: the sending half of ADR-005's transport.

Each line of ``measurements.jsonl`` is sent as one datagram, byte for byte, so the
receiver parses exactly the record the file reader would. Nothing is re-encoded: a
sender that rebuilt the JSON could round a float differently and the two transports
would quietly disagree.

Sent to 127.0.0.1 only. V0.9's transport is a loopback demonstration of the adapter
boundary, not a network service.

**Pacing.** A live feed arrives at the speed of the world, so records are released at
their ``t_s`` divided by ``speed``: 1.0 is real time, 20.0 is twenty times faster.
``speed=0`` sends as fast as the socket allows -- which on Linux, whose default receive
buffer is about 200 KB, can overflow the receiver on a large run. Those losses are
real and counted, not hidden, but they make the run differ from file replay.

**End of stream** is ``{"end_of_stream": true, "records_sent": N}``, outside the
measurement schema, so the receiver can count what never arrived. It is sent
``END_MARKER_COPIES`` times, ``END_MARKER_SPACING_S`` apart. A receiver that has fallen
behind has a full buffer, and the kernel drops whatever arrives next -- including a
single marker, which would leave the losses uncountable (first seen in CI: a sanitizer
build at 20x lost 81 records and the marker). By the later copies the receiver has
drained some of its backlog. It stops at the first copy it reads.

Usage::

    python -m mstt.io.udp_sender --run data/runs/I_radar_camera --port 50000 --speed 20
"""

from __future__ import annotations

import argparse
import json
import socket
import sys
import time
from pathlib import Path

LOOPBACK = "127.0.0.1"
END_MARKER_COPIES = 3
END_MARKER_SPACING_S = 0.2


def end_marker(records_sent: int) -> bytes:
    """The control datagram that closes a stream."""
    return json.dumps({"end_of_stream": True, "records_sent": records_sent}).encode()


def send_run(
    measurements: Path,
    port: int,
    speed: float = 1.0,
    *,
    clock=time.monotonic,
    sleep=time.sleep,
) -> int:
    """Send every record of ``measurements`` to 127.0.0.1:``port``, then the end marker.

    Args:
        measurements: A JSON Lines measurement file (``docs/conventions.md`` 6.2).
        port: The receiver's UDP port.
        speed: Simulation seconds per wall-clock second; 0 for no pacing.
        clock, sleep: Injectable for tests, so pacing can be checked without waiting.

    Returns:
        The number of records sent, which the end marker also reports.

    Raises:
        ValueError: if ``speed`` is negative or not finite, or a line has no ``t_s``.
    """
    if not (speed >= 0.0) or speed == float("inf"):
        raise ValueError(f"speed must be a finite number >= 0, got {speed}")
    if not 0 < port < 65536:
        raise ValueError(f"port must be 1 to 65535, got {port}")

    sent = 0
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock, measurements.open("rb") as f:
        start = clock()
        for line_number, raw in enumerate(f, start=1):
            line = raw.rstrip(b"\r\n")
            if not line:
                continue
            if speed > 0.0:
                try:
                    t_s = float(json.loads(line)["t_s"])
                except (ValueError, KeyError, TypeError) as error:
                    raise ValueError(f"{measurements}:{line_number}: no usable t_s") from error
                due = start + t_s / speed
                wait = due - clock()
                if wait > 0.0:
                    sleep(wait)
            sock.sendto(line, (LOOPBACK, port))
            sent += 1
        for copy in range(END_MARKER_COPIES):
            if copy > 0:
                sleep(END_MARKER_SPACING_S)
            sock.sendto(end_marker(sent), (LOOPBACK, port))
    return sent


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--run", type=Path, required=True, help="run directory")
    parser.add_argument("--port", type=int, required=True, help="receiver's UDP port")
    parser.add_argument(
        "--speed", type=float, default=1.0, help="x real time; 0 sends unpaced (default 1)"
    )
    args = parser.parse_args(argv)
    sent = send_run(args.run / "measurements.jsonl", args.port, args.speed)
    print(f"sent {sent} records to udp {LOOPBACK}:{args.port}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
