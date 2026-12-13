"""Check the running Catchy trial without taking QGC's UDP 14550 socket."""

from __future__ import annotations

import argparse
import re
import subprocess
import sys
import time
from pathlib import Path

from pymavlink import mavutil


FRESHNESS_SECONDS = 5.0


def gcs_heartbeat_valid(status: str) -> bool:
    """Require a received heartbeat on the GCS link, not an offboard link.

    The received-message check also avoids PX4's initial heartbeat grace
    period being mistaken for an actual GCS connection.
    """
    for block in re.split(r"instance #\d+:", status):
        if "UDP (18570, remote port: 14550)" not in block:
            continue
        heartbeat = re.search(r"msgid:\s*0,.*?last ([\d.]+)s ago", block)
        return (
            "GCS heartbeat valid" in block
            and heartbeat is not None
            and float(heartbeat.group(1)) < FRESHNESS_SECONDS
        )
    return False


class TelemetryHealth:
    def __init__(self) -> None:
        self.last_heartbeat: float | None = None
        self.last_attitude: float | None = None
        self.parameter_received = False

    def observe(self, message, now: float) -> None:
        if message.get_srcSystem() != 1 or message.get_srcComponent() != 1:
            return
        kind = message.get_type()
        if kind == "HEARTBEAT" and message.autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4:
            self.last_heartbeat = now
        elif kind == "ATTITUDE":
            self.last_attitude = now
        elif kind == "PARAM_VALUE":
            name = message.param_id
            if isinstance(name, bytes):
                name = name.decode("ascii")
            # PX4 may encode integer parameters bytewise in the float field.
            # The requested name proves the round trip; heartbeat verifies ID 1.
            if name.rstrip("\x00") == "MAV_SYS_ID":
                self.parameter_received = True

    def missing(self, now: float) -> list[str]:
        missing = []
        if self.last_heartbeat is None or now - self.last_heartbeat >= FRESHNESS_SECONDS:
            missing.append("PX4 heartbeat")
        if self.last_attitude is None or now - self.last_attitude >= FRESHNESS_SECONDS:
            missing.append("PX4 attitude telemetry")
        if not self.parameter_received:
            missing.append("MAV_SYS_ID parameter response")
        return missing


def capture_panes(session: str, log_directory: Path) -> str:
    bridge_log = ""
    for window in ("CatchyDrone", "qgc"):
        result = subprocess.run(
            ["tmux", "capture-pane", "-p", "-S", "-20000", "-t", f"{session}:{window}"],
            capture_output=True, text=True, timeout=3,
        )
        (log_directory / f"{window}.log").write_text(result.stdout + result.stderr)
        if result.returncode:
            raise RuntimeError(f"tmux pane {session}:{window} is unavailable")
        if window == "CatchyDrone":
            bridge_log = result.stdout
    return bridge_log


def check_connection(args) -> None:
    health = TelemetryHealth()
    args.log_directory.mkdir(parents=True, exist_ok=True)
    started = time.monotonic()
    deadline = started + args.seconds
    startup_deadline = started + min(args.startup_timeout, args.seconds)
    next_check = started
    next_request = started
    ready = False
    actuator_connected = False
    missing = ["startup"]
    # This is a passive offboard listener, except for a parameter read. It never
    # emits a GCS heartbeat, so it cannot make the QGC check pass by itself.
    capture_panes(args.session, args.log_directory)
    connection = mavutil.mavlink_connection(
        args.connection, source_system=245, source_component=191,
    )
    try:
        while time.monotonic() < deadline:
            message = connection.recv_match(blocking=True, timeout=0.2)
            now = time.monotonic()
            if message is not None:
                health.observe(message, now)
            if health.last_heartbeat is not None and not health.parameter_received and now >= next_request:
                connection.mav.param_request_read_send(1, 1, b"MAV_SYS_ID", -1)
                next_request = now + 1.0
            if now < next_check:
                continue
            next_check = now + 1.0
            bridge_log = capture_panes(args.session, args.log_directory)
            result = subprocess.run(
                [str(args.px4_mavlink), "status"],
                capture_output=True, text=True, timeout=3,
            )
            # Some PX4 builds use printf for status, which goes to the daemon's
            # terminal instead of the CLI socket. Read that terminal after the
            # command has completed and keep only its newest status snapshot.
            bridge_log = capture_panes(args.session, args.log_directory)
            status = result.stdout
            if not status:
                start = bridge_log.rfind("instance #0:")
                status = bridge_log[start:] if start >= 0 else ""
            (args.log_directory / "mavlink_status.log").write_text(status + result.stderr)
            missing = health.missing(time.monotonic())
            if result.returncode or not gcs_heartbeat_valid(status):
                missing.append("QGC heartbeat on UDP 14550")
            connected_at = bridge_log.rfind("PX4 actuator stream connected")
            timed_out_at = bridge_log.rfind("PX4 actuator stream timed out")
            # Keep state after old startup lines leave tmux's scrollback.
            if connected_at >= 0 or timed_out_at >= 0:
                actuator_connected = connected_at > timed_out_at
            if not actuator_connected:
                missing.append("PX4 actuator stream")
            if missing:
                if ready or now >= startup_deadline:
                    raise RuntimeError("Connection check failed: " + ", ".join(missing))
            elif not ready:
                ready = True
                print("PASS: PX4 heartbeat, attitude, parameter round trip, QGC heartbeat and actuator stream", flush=True)
        if not ready:
            raise RuntimeError("Startup timed out waiting for: " + ", ".join(missing))
        print(f"PASS: connections remained healthy for the {args.seconds:g}s trial", flush=True)
    finally:
        connection.close()
        try:
            capture_panes(args.session, args.log_directory)
        except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
            print(f"Could not capture final panes: {exc}", file=sys.stderr)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, required=True)
    parser.add_argument("--startup-timeout", type=float, default=30.0)
    parser.add_argument("--connection", default="udpin:127.0.0.1:14540")
    parser.add_argument("--session", required=True)
    parser.add_argument("--px4-mavlink", type=Path, required=True)
    parser.add_argument("--log-directory", type=Path, required=True)
    args = parser.parse_args()
    if args.seconds <= 0 or args.startup_timeout <= 0:
        parser.error("durations must be positive")
    try:
        check_connection(args)
    except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
