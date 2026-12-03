"""Query CURRENT_SWEEP status, inspect raw ADC data, or run a locked-rotor test."""
import argparse
import csv
import math
import struct
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import NamedTuple

from bench_link import add_link_arguments, open_bench_link
from uart_jog import adc_report, command


class Status(NamedTuple):
    app: int
    fault: int
    sweep: int
    flags: int
    bus_v: float
    progress: float
    detail: int


class Bin(NamedTuple):
    axis: int
    index: int
    samples: int
    hz: float
    gain: float
    phase_deg: float
    cross_gain: float


FORMATS = {b"SWP1": (struct.Struct("<4BffI"), Status),
           b"BIN1": (struct.Struct("<BBHffff"), Bin)}

# AppFault_t with CurrentStatus_t or MotorStatus_t details from firmware.
FAULT_MESSAGES = {
    (3, 4): "Current sense ADC reached a rail. Inspect U/V/W raw counts with --adc.",
    (5, 0): "DC-link measurement was invalid or outside the programmed voltage window.",
    (6, 3): "Measured phase current exceeded the configured trip limit.",
    (6, 14): "Terminal-voltage sample was missing, clipped or outside its timing window.",
}


def read_frames(port, buffer):
    buffer.extend(port.read(port.in_waiting))
    frames = []
    while True:
        starts = [i for tag in FORMATS if (i := buffer.find(tag)) >= 0]
        if not starts:
            del buffer[:-3]
            return frames
        del buffer[:min(starts)]
        layout, frame_type = FORMATS[bytes(buffer[:4])]
        if len(buffer) < 4 + layout.size:
            return frames
        frame = frame_type(*layout.unpack_from(buffer, 4))
        if isinstance(frame, Status):
            valid = (frame.app in (0, 1, 2, 4, 5) and frame.sweep in range(4)
                     and frame.flags < 8 and math.isfinite(frame.bus_v)
                     and math.isfinite(frame.progress) and 0 <= frame.progress <= 1)
        else:
            valid = (frame.axis in (0, 1) and 0 <= frame.index < 8 and frame.samples > 0
                     and all(map(math.isfinite, frame[3:])) and frame.hz > 0
                     and frame.gain >= 0 and frame.cross_gain >= 0)
        if valid:
            frames.append(frame)
            del buffer[:4 + layout.size]
        else:
            del buffer[:1]


def query(port, buffer):
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        command(port, "?")
        time.sleep(0.035)
        states = [f for f in read_frames(port, buffer) if isinstance(f, Status)]
        if states:
            return states[-1]
    raise RuntimeError("No SWP1 status response")


def report(s):
    print(f"app={s.app} fault={s.fault} detail={s.detail} sweep={s.sweep} "
          f"flags={s.flags:#x} bus={s.bus_v:.2f} V progress={s.progress:.0%}", flush=True)


def sweep(port, buffer, initial, start_command="SWP"):
    if (initial.app != 2 or initial.fault or initial.sweep != 0
            or initial.flags != 5 or not 8 <= initial.bus_v <= 28):
        reason = FAULT_MESSAGES.get(
            (initial.fault, initial.detail), "Require IDLE, fresh gate status, calibrated ADC and bridge off.")
        raise RuntimeError(f"Start refused. {reason}")
    started = last_status = time.monotonic()
    last_keep = started
    complete = False
    try:
        command(port, start_command)
        while time.monotonic() - started < 120:
            now = time.monotonic()
            if now - last_keep > 0.100 or now - last_status > 0.35:
                raise RuntimeError("Missed heartbeat or status feedback")
            last_keep = now
            command(port, "KEEP")
            command(port, "?")
            time.sleep(0.015)
            for s in read_frames(port, buffer):
                if not isinstance(s, Status):
                    continue
                last_status = time.monotonic()
                if s.fault or s.sweep == 3 or s.app == 5:
                    report(s)
                    reason = FAULT_MESSAGES.get((s.fault, s.detail), "Check the firmware status above.")
                    raise RuntimeError(f"Firmware aborted the sweep. {reason}")
                if s.sweep == 2 and not (s.flags & 2):
                    report(s)
                    complete = True
                    return
                if s.sweep == 0 and now - started > 1:
                    raise RuntimeError("Firmware did not accept the sweep request")
        raise RuntimeError("Sweep timed out")
    finally:
        if not complete:
            command(port, "STOP")


def results(port, buffer):
    state = query(port, buffer)
    if state.fault or state.sweep != 2 or state.flags & 2:
        report(state)
        raise RuntimeError("Results require a completed sweep with the bridge off")
    bins = {}
    for _ in range(4):
        for slot in range(16):
            if divmod(slot, 8) in bins:
                continue
            command(port, f"B{slot:02d}")
            time.sleep(0.025)
            for f in read_frames(port, buffer):
                if isinstance(f, Bin):
                    bins[f.axis, f.index] = f
        if len(bins) == 16:
            return [bins[key] for key in sorted(bins)]
    raise RuntimeError(f"Received {len(bins)}/16 distinct bins; rerun with --read-bins")


def save(bins, path):
    fields = ("axis", "index", "block_samples", "frequency_hz", "same_axis_gain",
              "phase_deg", "cross_axis_gain")
    with path.open("x", newline="", encoding="utf-8") as out:
        writer = csv.writer(out)
        writer.writerow(fields)
        print("axis  idx  samples      Hz      gain    phase_deg   cross_gain")
        for f in bins:
            axis = "dq"[f.axis]
            writer.writerow((axis, *f[1:]))
            print(f"{axis:>4} {f.index:4} {f.samples:8} {f.hz:7.1f} {f.gain:9.4f} "
                  f"{f.phase_deg:11.2f} {f.cross_gain:12.4f}")
    print(f"CSV: {path.resolve()}")
    for axis, label in enumerate("dq"):
        points = sorted((f.hz, f.gain) for f in bins if f.axis == axis)
        intervals = [(a[0], b[0]) for a, b in zip(points, points[1:])
                     if a[1] >= 2**-0.5 and b[1] < 2**-0.5]
        if len(intervals) == 1 and points[0][1] >= 2**-0.5:
            lo, hi = intervals[0]
            print(f"{label}: -3 dB relative to command lies in {lo:.1f}..{hi:.1f} Hz")
        else:
            print(f"{label}: no unique -3 dB bandwidth interval in these samples")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    add_link_arguments(parser)
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--run", action="store_true", help="request a locked-rotor d/q sweep")
    action.add_argument("--read-bins", action="store_true", help="read the last completed sweep")
    action.add_argument("--adc", action="store_true", help="read raw ADC and calibration snapshots")
    parser.add_argument("--rotor-locked", action="store_true", help="confirm the rotor is mechanically locked")
    parser.add_argument("--csv", type=Path, help="output CSV, must be a new file")
    args = parser.parse_args()
    if args.run and not args.rotor_locked:
        parser.error("--run requires --rotor-locked")
    if args.csv and not (args.run or args.read_bins):
        parser.error("--csv requires --run or --read-bins")
    path = args.csv or Path(datetime.now().strftime("current_sweep_%Y%m%d_%H%M%S_%f.csv"))
    if (args.run or args.read_bins) and (path.exists() or not path.parent.is_dir()):
        parser.error("choose a new CSV file in an existing directory")
    with open_bench_link(args, write_timeout=.05) as link:
        if args.adc:
            adc_report(link, phase_mask=0x06)
            return
        buffer = bytearray()
        state = query(link, buffer)
        report(state)
        if args.run:
            sweep(link, buffer, state)
        if args.run or args.read_bins:
            save(results(link, buffer), path)


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, OSError) as error:
        sys.exit(str(error))
