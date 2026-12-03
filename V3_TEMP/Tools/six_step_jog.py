"""Read SIX_STEP_JOG status or trigger one brief open-loop six-step run."""

import argparse
import math
import struct
import sys
import time
from typing import NamedTuple

import serial

from uart_jog import command


class Status(NamedTuple):
    mode: int
    reason: int
    sector: int
    flags: int
    bus_v: float
    command_rpm: float
    commutations: int


TAG = b"SIX1"
LAYOUT = struct.Struct("<4BffI")
MODES = ("unavailable", "ready", "precharge", "align", "ramp", "complete", "stopped", "fault")
REASONS = ("none", "setup", "gate", "bus", "heartbeat", "output", "stop", "timeout")
UNAVAILABLE, READY, COMPLETE, STOPPED, FAULT = 0, 1, 5, 6, 7
GATE_FRESH, BRIDGE_ON, BUS_VALID, RUN_USED = 1, 2, 4, 8


def read_status(port, buffer):
    buffer.extend(port.read(port.in_waiting))
    latest = None
    while True:
        start = buffer.find(TAG)
        if start < 0:
            del buffer[:-(len(TAG) - 1)]
            return latest
        del buffer[:start]
        size = len(TAG) + LAYOUT.size
        if len(buffer) < size:
            return latest
        state = Status(*LAYOUT.unpack_from(buffer, len(TAG)))
        if (state.mode < len(MODES) and state.reason < len(REASONS) and state.flags < 16
                and (state.sector < 6 or state.sector == 255)
                and math.isfinite(state.bus_v) and math.isfinite(state.command_rpm)):
            latest = state
            del buffer[:size]
        else:
            del buffer[:1]


def query(port, buffer, wait_ready=False):
    deadline = time.monotonic() + 3.0
    initial = None
    while time.monotonic() < deadline:
        command(port, "?")
        time.sleep(0.035)
        state = read_status(port, buffer)
        if state is not None:
            if not wait_ready or state.mode != UNAVAILABLE or state.reason:
                return state
            initial = state
    if initial is not None:
        return initial
    raise RuntimeError("No SIX1 response. Check the port and SIX_STEP_JOG firmware.")


def report(state):
    sector = "off" if state.sector == 255 else str(state.sector)
    print(f"mode={MODES[state.mode]} reason={REASONS[state.reason]} sector={sector} "
          f"bridge={'on' if state.flags & BRIDGE_ON else 'off'} bus={state.bus_v:.2f} V "
          f"command_output_rpm={state.command_rpm:.1f} commutations={state.commutations}", flush=True)


def run(port, buffer, initial):
    if initial.mode != READY or initial.reason or initial.flags != (GATE_FRESH | BUS_VALID):
        raise RuntimeError("Start refused. Require a ready, unused run with valid bus and bridge off.")

    started = last_status = time.monotonic()
    complete = False
    try:
        command(port, "SIX")
        while time.monotonic() - started < 8.0:
            command(port, "KEEP")
            command(port, "?")
            time.sleep(0.015)
            state = read_status(port, buffer)
            now = time.monotonic()
            if state is None:
                if now - last_status > 0.35:
                    raise RuntimeError("Lost six-step status feedback.")
                continue
            last_status = now
            if state.mode in (STOPPED, FAULT) or state.reason:
                report(state)
                raise RuntimeError("Firmware stopped the six-step run.")
            if state.mode == COMPLETE:
                report(state)
                if state.flags & BRIDGE_ON or not state.flags & RUN_USED or not state.commutations:
                    raise RuntimeError("Clean six-step run and bridge-off state were not confirmed.")
                complete = True
                return
            if state.mode <= READY and now - started > 1.0:
                raise RuntimeError("Firmware did not accept the six-step request.")
        raise RuntimeError("Timed out waiting for six-step completion.")
    finally:
        if not complete:
            try:
                command(port, "STOP")
            except OSError as error:
                print(f"Could not send STOP: {error}", file=sys.stderr)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    parser.add_argument("--run", action="store_true", help="energize the free motor for a single run")
    args = parser.parse_args()
    port = serial.Serial(port=None, baudrate=2000000, timeout=0, write_timeout=0.05)
    port.port = args.port
    port.rts = False
    port.dtr = False
    with port:
        buffer = bytearray()
        state = query(port, buffer, wait_ready=args.run)
        report(state)
        if args.run:
            run(port, buffer, state)


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, OSError) as error:
        sys.exit(str(error))
    except KeyboardInterrupt:
        sys.exit(130)
