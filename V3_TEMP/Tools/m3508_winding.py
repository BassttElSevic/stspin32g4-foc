"""Acquire or replay the M3508 locked-rotor winding measurement (MWC1)."""
import argparse
import binascii
import json
import math
import struct
import sys
import time
from datetime import datetime
from pathlib import Path
from statistics import mean
from typing import NamedTuple

from bench_link import add_link_arguments, open_bench_link


class Profile(NamedTuple):
    version: int
    dc_points: int
    tones: int
    grids: int
    tau_s: float
    terminal_lsb_v: float
    current_lsb_a: float
    peak_ref_a: float
    phase_limit_a: float
    voltage_limit_v: float

    @property
    def total_stages(self):
        return 3 + self.dc_points + 2 * self.tones


class CommonMode(NamedTuple):
    stage: int
    half: int
    grid: int
    count: int
    duty: float
    bus: float
    u: float
    v: float
    w: float


class DC(NamedTuple):
    stage: int
    half: int
    grid: int
    count: int
    reference: float
    current: float
    voltage: float


class AC(NamedTuple):
    axis: int
    tone: int
    half: int
    grid: int
    count: int
    hz: float
    reference: float
    current: complex
    cross: complex
    voltage: complex
    cross_voltage: complex


LAYOUTS = {
    "CAP": (b"MWC1", struct.Struct("<4B6f")),
    "C": (b"MWK1", struct.Struct("<4BH5f")),
    "R": (b"MWD1", struct.Struct("<4BH3f")),
    "M": (b"MWA1", struct.Struct("<4BH10f")),
    "VMP": (b"MWG1", struct.Struct("<")),
    "V": (b"MWV2", struct.Struct("<4B7HI3HI")),
    "E": (b"MWE1", struct.Struct("<4B7H2I")),
}


def layout(name):
    return LAYOUTS[name if name in ("CAP", "VMP") else name[0]]


def decode(name, packet):
    tag, fmt = layout(name)
    if (len(packet) != 6 + fmt.size or not packet.startswith(tag)
            or binascii.crc_hqx(packet[:-2], 0xffff) != int.from_bytes(packet[-2:], "little")):
        raise ValueError(f"{name}: wrong frame, length or CRC")
    fields = fmt.unpack_from(packet, 4)
    if not all(map(math.isfinite, fields)):
        raise ValueError(f"{name}: non-finite field")
    if name == "VMP":
        return fields
    if name == "E00":
        if fields[0] not in range(6) or fields[3] != 0:
            raise ValueError("Unexpected fault evidence layout")
        return fields
    if name.startswith("V"):
        index, status, reason, reserved, n = fields[:5]
        lo, hi, latest, total = fields[5], fields[6], fields[10], fields[11]
        moving_lo, moving_hi, paired_fixed, moving_total = fields[12:16]
        if (index != int(name[1:]) or status not in (1, 2) or reserved or n > 256
                or status == 1 and (reason or n != 256)
                or n and not (lo <= latest <= hi <= 4095 and lo*n <= total <= hi*n
                              and moving_lo <= moving_hi <= 4095 and lo <= paired_fixed <= hi
                              and moving_lo*n <= moving_total <= moving_hi*n)):
            raise ValueError(f"{name}: invalid bus diagnostic record")
        return fields
    if name == "CAP":
        p = Profile(*fields)
        expected_peak = .90 if p.version in (3, 4, 5) else .30
        expected_layout = (8, 0, 2) if p.version in (4, 5) else (8, 3, 2)
        expected_trip = 6.0 if p.version == 5 else 1.5
        if (p.version not in (1, 2, 3, 4, 5) or p[1:4] != expected_layout or not 0 < p.tau_s < .001
                or not 0 < p.current_lsb_a < .05 or not 0 < p.terminal_lsb_v < .04
                or abs(p.peak_ref_a-expected_peak) >= .005 or p.phase_limit_a != expected_trip or p.voltage_limit_v != 1):
            raise ValueError("Unsupported winding firmware/profile")
        return p
    stage, subset = divmod(int(name[1:]), 4)
    half, grid = divmod(subset, 2)
    if name.startswith("M"):
        if fields[:5] != (*divmod(stage, 3), half, grid, 1024):
            raise ValueError(f"{name}: unexpected axis, tone, half, grid or count")
        return AC(*fields[:7], *(complex(*fields[i:i+2]) for i in range(7, 15, 2)))
    if fields[:5] != (stage, half, grid, 0, 1024):
        raise ValueError(f"{name}: unexpected stage, half, grid or count")
    record = CommonMode if name.startswith("C") else DC
    return record(*fields[:3], *fields[4:])


def read_packet(port, buffer, name, attempts=4):
    from uart_jog import command
    tag, fmt = layout(name)
    length = 6 + fmt.size
    for _ in range(attempts):
        command(port, name)
        until = time.monotonic() + .18
        while time.monotonic() < until:
            buffer.extend(port.read(port.in_waiting))
            start = buffer.find(tag)
            if start < 0:
                del buffer[:-3]
            else:
                del buffer[:start]
                if len(buffer) >= length:
                    packet = bytes(buffer[:length])
                    try:
                        decode(name, packet)
                    except ValueError:
                        del buffer[:1]
                        continue
                    del buffer[:length]
                    return packet
            time.sleep(.003)
    raise RuntimeError(f"No valid {tag.decode()} reply to {name}")


def requests_for(stages):
    for stage in range(stages):
        if stage < 3:
            prefix, local = "C", stage
        elif stage < 11:
            prefix, local = "R", stage - 3
        else:
            prefix, local = "M", stage - 11
        for subset in range(4):
            yield f"{prefix}{4*local+subset:02d}"


def scale_check(rows, lsb):
    """Check the gain on each channel in four subsets, then the ABA return."""
    if len(rows) != 12:
        return ["Three complete common-mode plateaus are required."], []
    groups = {(r.stage, r.half, r.grid): r for r in rows}
    issues, slopes = [], []
    for half in range(2):
        for grid in range(2):
            low, high, repeat = (groups[s, half, grid] for s in range(3))
            batch = (low, high, repeat)
            if (any(not 8 <= r.bus <= 28 for r in batch)
                    or any(abs(r.duty-target) > .001 for r, target in zip(batch, (.46, .54, .46)))):
                issues.append(f"Half {half} grid {grid}: unexpected duty or bus voltage")
                continue
            # Divide each level by its simultaneous bus reading before differencing.
            gains = []
            for phase in "uvw":
                vl, vh, vr = (getattr(r, phase) / r.bus for r in batch)
                step = high.duty - .5*(low.duty + repeat.duty)
                gain = (vh - .5*(vl + vr)) / step
                gains.append(gain)
                if abs(gain - 1) > .08:
                    issues.append(f"{phase.upper()} half {half} grid {grid}: common-mode gain {gain:.3f}")
            # A uniform common-mode offset cancels in winding voltage. Check the
            # differential return error relative to the repeated low level.
            returns = [(getattr(repeat, p)/repeat.bus - getattr(low, p)/low.bus)
                       * mean((low.bus, repeat.bus)) for p in "uvw"]
            if max(returns)-min(returns) > 2*lsb:
                issues.append(f"Half {half} grid {grid}: differential return error "
                              f"{1000*(max(returns)-min(returns)):.1f} mV")
            if max(gains)-min(gains) > .025:
                issues.append(f"Half {half} grid {grid}: terminal gain mismatch "
                              f"{100*(max(gains)-min(gains)):.1f}%")
            slopes.append(gains)
    return issues, slopes


def evaluate(run):
    from winding_fit import analyze, format_result, provisional_resistance
    if run["format"] != "MWC1-crc16-v1":
        raise ValueError("Unsupported measurement file")
    packets = run["packets"]
    profile = decode("CAP", bytes.fromhex(packets["CAP"]))
    count = run["completed_stages"]
    if type(count) is not int or not 0 <= count <= profile.total_stages:
        raise ValueError("Invalid stage count")
    if profile.tones == 0 and any(key.startswith("M") for key in packets):
        raise ValueError("Unexpected AC data in the resistance-only profile")
    rows = {"C": [], "R": [], "M": []}
    packet_issues = []
    for name in requests_for(count):
        try:
            rows[name[0]].append(decode(name, bytes.fromhex(packets[name])))
        except (KeyError, ValueError) as exc:
            if profile.tones:
                raise
            packet_issues.append(f"{name}: missing or invalid record ({exc})")
    issues, gains = scale_check(rows["C"], profile.terminal_lsb_v)
    issues.extend(packet_issues)
    print(f"Completed {count}/{profile.total_stages} stages")
    if gains:
        for i,p in enumerate("UVW"):
            per_channel = [g[i] for g in gains]
            print(f"{p} common-mode gain range {min(per_channel):.4f}..{max(per_channel):.4f}")
    state = run["status"]
    if issues or count != profile.total_stages or state["sweep"] != 2 or state["fault"] or state["flags"] & 2:
        for reason in issues:
            print(reason)
        print("Winding model withheld: incomplete run or terminal-voltage self-check failed.")
        qualified = False
    else:
        result = analyze(rows["R"], rows["M"], profile)
        print(format_result(result, resistance_only=profile.tones == 0))
        if profile.tones:
            required = ("l_alpha_h", "l_beta_h") if profile.version == 3 else ("rs_ohm", "l_alpha_h", "l_beta_h")
            return all(result[k] is not None for k in required)
        qualified = result["rs_ohm"] is not None
    if not qualified and not profile.tones and state["sweep"] in (2, 3) and not state["flags"] & 2:
        estimate = provisional_resistance(rows["R"], profile)
        if estimate is not None:
            center, amplitude, low, high, pairs = estimate
            print(f"Provisional Rs (not qualified): {1000*center:.1f} mohm at +/-{amplitude:.2f} A, "
                  f"four half/grid estimates {1000*low:.1f}..{1000*high:.1f} mohm, "
                  f"{pairs} complete bipolar pair(s)")
    return qualified


def adc_state(port):
    from uart_jog import adc_snapshot, centered_fault_snapshot
    app, fault, detail, off, _, calibrated, target, latest_v, records = adc_snapshot(port)
    result = dict(app=app, fault=fault, detail=detail, bridge_off=off,
                  calibrated=calibrated, target=target, latest_bus_v=latest_v)
    for label, (flags, (seq, vm, u, v, w)) in zip(("initial", "fault_frame", "latest"), records):
        if flags & 0x40:
            result[label] = dict(sequence=seq, flags=flags, vm=vm, u=u, v=v, w=w)
    if fault and "fault_frame" in result:
        print(f"At fault: VM {result['fault_frame']['vm']} counts; "
              f"latest VM {result['latest']['vm']} counts, {latest_v:.3f} V; bridge off={off}")
        if off:
            centered = centered_fault_snapshot(port, result["fault_frame"]["sequence"])
            if centered is not None:
                result["centered_current_fault"] = centered
    return result


def passive_bus_check(port, buffer, state):
    from current_sweep import query
    if state.sweep == 1 or state.flags & 2 or state.app not in (2, 5):
        raise RuntimeError("Bus sampling requires the bridge off")
    read_packet(port, buffer, "VMP", attempts=1)
    time.sleep(1.2)
    rows = []
    for i in range(34):
        name = f"V{i:02d}"
        fields = decode(name, read_packet(port, buffer, name))
        rows.append(dict(zip(("index","status","reason","reserved","count","min_vm","max_vm",
                              "u_at_max","v_at_max","w_at_max","latest_vm","sum_vm",
                              "moving_min_vm","moving_max_vm","fixed_at_moving_max","moving_sum_vm"), fields)))
    last = query(port, buffer)
    if last.flags & 2 or last.sweep == 1:
        raise RuntimeError("Unexpected active bridge in passive voltage diagnostic")
    for label, group in (("fixed before",rows[:1]),("rotating",rows[1:33]),("fixed after",rows[33:])):
        valid = [r for r in group if r["count"]]
        if valid:
            counts = sum(r["count"] for r in valid)
            print(f"{label}: {counts} pairs, protection VM min/mean/max "
                  f"{min(r['min_vm'] for r in valid)}/{sum(r['sum_vm'] for r in valid)/counts:.1f}/"
                  f"{max(r['max_vm'] for r in valid)}, moving witness "
                  f"{min(r['moving_min_vm'] for r in valid)}/{sum(r['moving_sum_vm'] for r in valid)/counts:.1f}/"
                  f"{max(r['moving_max_vm'] for r in valid)} counts")
    if any(r["status"] != 1 for r in rows):
        print(f"Incomplete passive ADC acquisition, first issue {rows[0]['reason']}")
    return dict(format="M3508-passive-VM-v2", started_off=True, rows=rows,
                initial_status=state._asdict(), final_status=last._asdict(), adc=adc_state(port))


def acquire(args):
    from current_sweep import query, report, sweep
    source = {"port": args.port} if args.port else {"port": "ST-LINK", "elf": str(args.stlink.resolve())}
    with open_bench_link(args, write_timeout=.1) as link:
        buffer = bytearray()
        packets = {"CAP": read_packet(link, buffer, "CAP").hex()}
        profile = decode("CAP", bytes.fromhex(packets["CAP"]))
        if (args.run or args.bus_check) and profile.version == 1:
            raise RuntimeError("This action requires winding v2 or later with a fixed bus-protection aperture")
        reference = (f"bipolar DC maximum {profile.peak_ref_a:.2f} A" if profile.tones == 0
                     else f"AC reference {profile.peak_ref_a:.2f} A peak")
        print(f"Winding v{profile.version}, {reference}, "
              f"phase trip {profile.phase_limit_a:.2f} A, voltage limit {profile.voltage_limit_v:.2f} V")
        state = query(link, buffer)
        report(state)
        if state.fault:
            print("SWP1 bus is the last processed value at fault; ADC1 gives a separate live sample.")
        if args.bus_check:
            capture = passive_bus_check(link, buffer, state)
            capture.update(source)
            with args.output.open("x",encoding="utf-8") as f:
                json.dump(capture, f, indent=2)
            print(f"Bridge off. Capture: {args.output.resolve()}")
            return all(r["status"] == 1 for r in capture["rows"])
        if not args.run and not args.read:
            if state.fault:
                adc_state(link)
            return True
        if args.run:
            try:
                sweep(link, buffer, state)
            except RuntimeError as exc:
                if state.sweep != 0:
                    raise
                print(exc, file=sys.stderr)
        state = query(link, buffer)
        if state.flags & 2 or state.sweep not in (2, 3):
            raise RuntimeError("Result retrieval requires a finished/aborted run with bridge off")
        stages = round(state.progress * profile.total_stages)
        if not 0 <= stages <= profile.total_stages or abs(stages/profile.total_stages - state.progress) > .001:
            raise RuntimeError("Unexpected progress in status")
        for name in requests_for(stages):
            packets[name] = read_packet(link, buffer, name).hex()
        saved = dict(format="MWC1-crc16-v1", acquired=datetime.now().astimezone().isoformat(),
                     **source, completed_stages=stages, status=state._asdict(), packets=packets)
        if state.fault:
            saved["adc"] = adc_state(link)
            if profile.version >= 2:
                evidence = read_packet(link, buffer, "E00")
                saved["packets"]["E00"] = evidence.hex()
                saved["fault_evidence"] = dict(zip(("reason","stage","slot","reserved","position",
                                                    "guard_vm","fixed_vm","moving_vm","moving_u",
                                                    "moving_v","moving_w","epoch","tick"),
                                                   decode("E00", evidence)))
                print("Voltage evidence:", saved["fault_evidence"])
    with args.output.open("x", encoding="utf-8") as f:
        json.dump(saved, f, indent=2)
    print(f"Capture: {args.output.resolve()}", flush=True)
    return evaluate(saved)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    add_link_arguments(parser, required=False)
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--run", action="store_true", help="energize the locked, current-limited fixture once")
    action.add_argument("--read", action="store_true", help="save the last run without energizing")
    action.add_argument("--bus-check", action="store_true", help="bridge-off fixed/rotating ADC comparison")
    action.add_argument("--replay", type=Path, help="analyze a saved capture without hardware")
    parser.add_argument("--rotor-locked", action="store_true")
    parser.add_argument("--output", type=Path, help="new JSON file in an existing directory")
    args = parser.parse_args()
    if bool(args.port or args.stlink) == bool(args.replay):
        parser.error("choose a serial port, --stlink ELF, or --replay FILE")
    if args.run and not args.rotor_locked:
        parser.error("--run requires --rotor-locked")
    if args.output and not (args.read or args.run or args.bus_check):
        parser.error("--output needs --read, --run or --bus-check")
    if args.replay:
        with args.replay.open(encoding="utf-8") as f:
            return evaluate(json.load(f))
    if args.run or args.read or args.bus_check:
        args.output = args.output or Path(datetime.now().strftime("m3508_winding_%Y%m%d_%H%M%S_%f.json"))
        if args.output.exists() or not args.output.parent.is_dir():
            parser.error("choose a new file in an existing directory")
    return acquire(args)


if __name__ == "__main__":
    try:
        sys.exit(0 if main() else 2)
    except (OSError, ValueError, RuntimeError, KeyError) as error:
        sys.exit(str(error))
