"""Read or run the M3508 locked-rotor measurement firmware over UART or ST-LINK."""

import argparse
import cmath
import csv
import json
import math
import statistics
import struct
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import NamedTuple

from bench_link import add_link_arguments, open_bench_link
from current_sweep import query, report, sweep
from uart_jog import centered_fault_snapshot, command


class Profile(NamedTuple):
    version: int
    loop_tones: int
    impedance_tones: int
    dc_plateaus: int
    terminal_tau_s: float
    terminal_lsb_v: float
    kp_d: float
    ki_d: float
    kp_q: float
    ki_q: float


class AC(NamedTuple):
    axis: int
    tone_index: int
    half: int
    reserved: int
    half_samples: int
    frequency_hz: float
    current_reference_peak_a: float
    current_real_a: float
    current_imag_a: float
    cross_current_real_a: float
    cross_current_imag_a: float
    pi_voltage_real_v: float
    pi_voltage_imag_v: float
    terminal_voltage_real_v: float
    terminal_voltage_imag_v: float

    @property
    def current(self):
        return complex(self.current_real_a, self.current_imag_a)

    @property
    def cross_current(self):
        return complex(self.cross_current_real_a, self.cross_current_imag_a)

    @property
    def terminal_voltage(self):
        return complex(self.terminal_voltage_real_v, self.terminal_voltage_imag_v)


class DC(NamedTuple):
    plateau_index: int
    reserved: int
    half_samples: int
    current_reference_a: float
    current_first_a: float
    pi_voltage_first_v: float
    terminal_voltage_first_v: float
    current_second_a: float
    pi_voltage_second_v: float
    terminal_voltage_second_v: float


PROFILE_FRAME = struct.Struct("<4B6f")
AC_FRAME = struct.Struct("<4BH10f")
DC_FRAME = struct.Struct("<BBH7f")
STEADY_GAIN = 2**-0.5


def receive_frame(buffer, tag, layout, accept):
    """Remove complete matching frames while retaining an incomplete UART packet."""
    while True:
        start = buffer.find(tag)
        if start < 0:
            del buffer[:max(0, len(buffer) - len(tag) + 1)]
            return None
        del buffer[:start]
        size = len(tag) + layout.size
        if len(buffer) < size:
            return None
        fields = layout.unpack_from(buffer, len(tag))
        if accept(fields):
            del buffer[:size]
            return fields
        # A partial transfer may leave a truncated packet ahead of the next reply.
        del buffer[:1]


def request(port, buffer, name, tag, layout, accept):
    for _ in range(4):
        command(port, name)
        deadline = time.monotonic() + 0.15
        while time.monotonic() < deadline:
            buffer.extend(port.read(port.in_waiting))
            reply = receive_frame(buffer, tag, layout, accept)
            if reply is not None:
                return reply
            time.sleep(0.004)
    raise RuntimeError(f"No valid {tag.decode()} reply to {name}")


def read_profile(port, buffer):
    def valid(fields):
        return (fields[:4] == (1, 12, 3, 3) and math.isfinite(fields[4]) and fields[4] >= 0
                and all(math.isfinite(x) and x > 0 for x in fields[5:]))

    return Profile(*request(port, buffer, "CAP", b"MBH1", PROFILE_FRAME, valid))


def read_results(port, buffer, profile, csv_path=None):
    state = query(port, buffer)
    success = state.sweep == 2 and state.app == 2 and not state.fault
    aborted = state.sweep == 3
    if state.flags & 2 or not (success or aborted):
        report(state)
        raise RuntimeError("Results require a completed or aborted run with the bridge off")

    tone_count = profile.loop_tones + profile.impedance_tones
    total = profile.dc_plateaus + 2*tone_count
    completed = total if success else round(state.progress*total)
    if aborted:
        print(f"Aborted run: {completed}/{total} stages finished before the abort")
        if state.fault and csv_path is not None:
            centered = centered_fault_snapshot(port)
            if centered is not None:
                path = csv_path.with_name(f"{csv_path.stem}_fault.json")
                with path.open("x", encoding="utf-8") as out:
                    json.dump(dict(status=state._asdict(), centered_current_fault=centered), out, indent=2)
                print(f"Centered-current fault record: {path.resolve()}")
    if not completed:
        raise RuntimeError("No completed bench stage is available to export")

    ac_pairs = []
    for stage in range(max(0, completed-profile.dc_plateaus)):
        axis, index = divmod(stage, tone_count)
        pair = []
        for half in range(2):
            def valid_ac(fields):
                return (fields[:5] == (axis, index, half, 0, 2048)
                        and all(map(math.isfinite, fields[5:]))
                        and fields[5] > 0 and 0 < fields[6] < 1.5)

            slot = stage*2 + half
            pair.append(AC(*request(port, buffer, f"M{slot:02d}", b"MBA1", AC_FRAME, valid_ac)))
        if (pair[0].frequency_hz != pair[1].frequency_hz or
                pair[0].current_reference_peak_a != pair[1].current_reference_peak_a):
            raise RuntimeError(f"Mismatched measurement halves for axis {axis}, tone {index}")
        ac_pairs.append(tuple(pair))

    plateaus = []
    for index in range(min(completed, profile.dc_plateaus)):
        def valid_dc(fields):
            return fields[:3] == (index, 0, 3072) and all(map(math.isfinite, fields[3:]))

        plateaus.append(DC(*request(port, buffer, f"R{index:02d}", b"MBD1", DC_FRAME, valid_dc)))
    return ac_pairs, plateaus


def dc_path(path):
    return path.with_name(f"{path.stem}_dc{path.suffix or '.csv'}")


def save(path, profile, pairs, plateaus):
    completed = len(pairs) + len(plateaus)
    total = profile.dc_plateaus + 2*(profile.loop_tones + profile.impedance_tones)
    metadata = ("axis_frame", "completed_stages", "total_stages", *Profile._fields)
    if pairs:
        with path.open("x", newline="", encoding="utf-8") as out:
            writer = csv.writer(out)
            writer.writerow((*AC._fields[:3], *AC._fields[4:], *metadata))
            for pair in pairs:
                for record in pair:
                    writer.writerow(("dq"[record.axis], *record[1:3], *record[4:], "stator", completed, total, *profile))
        print(f"AC phasors: {path.resolve()}")
    if plateaus:
        with dc_path(path).open("x", newline="", encoding="utf-8") as out:
            writer = csv.writer(out)
            writer.writerow((DC._fields[0], *DC._fields[2:], *metadata))
            for record in plateaus:
                writer.writerow((record[0], *record[2:], "stator_d", completed, total, *profile))
        print(f"DC plateau averages: {dc_path(path).resolve()}")


def print_loop(pairs, loop_tones):
    for axis in range(2):
        rows = []
        for first, second in pairs:
            if first.axis != axis or first.tone_index >= loop_tones:
                continue
            transfer = (first.current + second.current) / (2 * first.current_reference_peak_a)
            cross = abs(first.cross_current + second.cross_current) / (2 * first.current_reference_peak_a)
            rows.append((first.frequency_hz, abs(transfer), math.degrees(cmath.phase(transfer)), cross))
        rows.sort()
        name = "dq"[axis]
        if not rows:
            print(f"{name}: no completed closed-loop tones")
            continue
        print(f"Fixed stator {name} axis, closed-loop reference-to-current")
        print("    Hz       gain   phase (deg)   cross gain")
        for frequency, gain, phase, cross in rows:
            print(f"{frequency:7.1f}  {gain:9.4f}    {phase:9.2f}    {cross:9.4f}")
        if len(rows) < loop_tones:
            print(f"{name}: completed {len(rows)}/{loop_tones} loop tones, no cutoff estimate")
            continue
        brackets = [(a[0], b[0]) for a, b in zip(rows, rows[1:]) if a[1] >= STEADY_GAIN > b[1]]
        if rows[0][1] < STEADY_GAIN:
            print(f"{name}: lowest measurement is already below -3 dB relative to command")
        elif len(brackets) == 1:
            low, high = brackets[0]
            print(f"{name}: -3 dB relative to command between {low:.1f} and {high:.1f} Hz")
        else:
            print(f"{name}: no unique -3 dB interval in these points")


def dc_resistance(plateaus, voltage_lsb):
    halves = [[(p.current_first_a, p.terminal_voltage_first_v) for p in plateaus],
              [(p.current_second_a, p.terminal_voltage_second_v) for p in plateaus]]
    estimates = []
    for records in halves:
        # Actual current uniquely identifies a plateau and its voltage ordering.
        if (any(i1 - i0 < 0.05 or v1 <= v0 for (i0, v0), (i1, v1) in zip(records, records[1:]))
                or records[-1][1] - records[0][1] < 4 * voltage_lsb):
            return None
        current_mean = statistics.mean(i for i, _ in records)
        voltage_mean = statistics.mean(v for _, v in records)
        ii = sum((i-current_mean)**2 for i, _ in records)
        iv = sum((i-current_mean)*(v-voltage_mean) for i, v in records)
        estimates.append(iv/ii)
    result = statistics.mean(estimates)
    return result if abs(estimates[0] - estimates[1]) <= 0.25*result else None


def impedance(pair, profile):
    estimates = []
    for block in pair:
        if abs(block.current) < 0.06 or abs(block.terminal_voltage) < 2*profile.terminal_lsb_v:
            return None
        omega = math.tau*block.frequency_hz
        z = (1 + 1j*omega*profile.terminal_tau_s)*block.terminal_voltage/block.current
        l_h = z.imag/omega
        if not math.isfinite(l_h) or not math.isfinite(z.real) or l_h <= 0 or z.real <= 0:
            return None
        estimates.append((z.real, l_h))
    resistance, inductance = map(statistics.mean, zip(*estimates))
    if abs(estimates[0][1] - estimates[1][1]) > 0.25*inductance:
        return None
    return resistance, inductance


def print_identification(pairs, plateaus, profile):
    print("DC plateaus (reference A, measured A, PI V, terminal V per half)")
    for p in plateaus:
        print(f"  {p.current_reference_a:0.3f} A: "
              f"{p.current_first_a:0.3f} A / {p.pi_voltage_first_v:0.4f} V / {p.terminal_voltage_first_v:0.4f} V; "
              f"{p.current_second_a:0.3f} A / {p.pi_voltage_second_v:0.4f} V / {p.terminal_voltage_second_v:0.4f} V")
    if len(plateaus) == profile.dc_plateaus:
        rs = dc_resistance(plateaus, profile.terminal_lsb_v)
        if rs is None:
            print("DC resistance inconclusive: inadequate plateau separation, voltage span or half repeatability")
        else:
            print(f"DC resistance estimate at the measured terminals: {rs:.4f} ohm per phase")
    else:
        print(f"DC resistance unavailable: {len(plateaus)}/{profile.dc_plateaus} plateaus completed")

    for axis in range(2):
        name = "dq"[axis]
        candidates = []
        completed = 0
        for pair in pairs:
            block = pair[0]
            if block.axis != axis or block.tone_index < profile.loop_tones:
                continue
            completed += 1
            estimate = impedance(pair, profile)
            if estimate is None:
                print(f"{name} {block.frequency_hz:.1f} Hz: impedance point rejected")
            else:
                r_ac, l_h = estimate
                print(f"{name} {block.frequency_hz:.1f} Hz: R_ac {r_ac:.4f} ohm, L {1e6*l_h:.1f} uH")
                candidates.append(l_h)
        if completed < profile.impedance_tones:
            print(f"{name}: {completed}/{profile.impedance_tones} impedance tones completed")
        elif len(candidates) < 2 or max(candidates)-min(candidates) > 0.25*statistics.median(candidates):
            print(f"{name}: insufficient repeatable impedance points for an inductance estimate")
        else:
            print(f"{name}: fixed-axis incremental inductance {1e6*statistics.median(candidates):.1f} uH")


def options():
    parser = argparse.ArgumentParser(description=__doc__)
    add_link_arguments(parser)
    actions = parser.add_mutually_exclusive_group()
    actions.add_argument("--run", action="store_true", help="run the complete locked-rotor bench")
    actions.add_argument("--read-bins", action="store_true", help="retrieve the last completed run")
    parser.add_argument("--rotor-locked", action="store_true", help="confirm the rotor is mechanically locked")
    parser.add_argument("--csv", type=Path, help="output CSV in an existing directory")
    args = parser.parse_args()
    if args.run and not args.rotor_locked:
        parser.error("--run requires --rotor-locked")
    if args.csv and not (args.run or args.read_bins):
        parser.error("--csv requires --run or --read-bins")
    if args.run or args.read_bins:
        args.csv = args.csv or Path(datetime.now().strftime("m3508_bench_%Y%m%d_%H%M%S_%f.csv"))
        fault_path = args.csv.with_name(f"{args.csv.stem}_fault.json")
        if args.csv.exists() or dc_path(args.csv).exists() or fault_path.exists() or not args.csv.parent.is_dir():
            parser.error("choose a new CSV filename in an existing directory for an AC/DC pair")
    return args


def main():
    args = options()
    run_error = None
    with open_bench_link(args, write_timeout=.05) as link:
        buffer = bytearray()
        profile = read_profile(link, buffer)
        print(f"M3508 bench v{profile.version}: {profile.loop_tones} loop and "
              f"{profile.impedance_tones} impedance tones per axis, {profile.dc_plateaus} DC plateaus")
        print(f"Configured PI: d Kp={profile.kp_d:.6g} Ki={profile.ki_d:.6g}, "
              f"q Kp={profile.kp_q:.6g} Ki={profile.ki_q:.6g}")
        state = query(link, buffer)
        report(state)
        if args.run:
            try:
                sweep(link, buffer, state)
            except RuntimeError as error:
                if state.sweep != 0:
                    raise
                run_error = error
        if args.run or args.read_bins:
            try:
                pairs, plateaus = read_results(link, buffer, profile, args.csv)
            except (RuntimeError, OSError) as error:
                if run_error is None:
                    raise
                print(f"Unable to export partial results: {error}", file=sys.stderr)
                raise run_error from error
    if args.run or args.read_bins:
        try:
            save(args.csv, profile, pairs, plateaus)
        except OSError as error:
            if run_error is None:
                raise
            print(f"Unable to save partial results: {error}", file=sys.stderr)
            raise run_error from error
        print_loop(pairs, profile.loop_tones)
        print_identification(pairs, plateaus, profile)
    if run_error is not None:
        sys.stdout.flush()
        raise run_error


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, OSError) as error:
        sys.exit(str(error))
