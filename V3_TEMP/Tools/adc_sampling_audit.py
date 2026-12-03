"""Analyze five-aperture current samples, or export them after a locked-rotor sweep."""

import argparse
import binascii
import json
import math
import statistics
import struct
import sys
from collections import defaultdict
from pathlib import Path
from typing import NamedTuple


FORMAT = "M3508-adc-audit-v1"
CHANNELS = ("early_u", "early_w", "center_v", "center_w", "late_u")
PHASES = (0, 2, 1, 2, 0)
HEADER = struct.Struct("<4s4B4H8I")
CALIBRATION = struct.Struct("<4s8f")
FRAME = struct.Struct("<4sHBBHHII5H3HH")


class Metrics(NamedTuple):
    u_center: float
    residual: float
    du: float
    dw: float

    @property
    def i0(self):
        """Common component of the three aligned estimates, in A."""
        return self.residual / 3


def current_metrics(amps):
    """Signed currents in A in wire order. Positive differences point forward in time."""
    if len(amps) != 5 or not all(math.isfinite(v) for v in amps):
        raise ValueError("Expected five finite aperture currents")
    u1, w1, v2, w2, u3 = amps
    u_center = (u1 + u3) / 2
    residual = math.fsum((u_center, v2, w2))
    return Metrics(u_center, residual, u3 - u1, w2 - w1)


def edge_clearance_us(ccr, *, timer_hz, arr, center_ticks, rank_ticks, crest):
    """Closest *ideal* compare edge of any switching leg to any of the three rank centers."""
    period = 2 * arr
    center = center_ticks + (arr if crest else 0)
    edges = [edge for compare in ccr if 0 < compare < arr for edge in (compare, -compare)]
    if not edges:
        return None
    ranks = (center-rank_ticks, center, center+rank_ticks)
    return min(abs((t-edge+arr) % period - arr) for edge in edges for t in ranks) * 1e6 / timer_hz


def event_report(event, witness=None):
    seq, flags = event["sequence"], event["flags"]
    if type(seq) is not int or not 0 <= seq <= 0xffffffff or not (flags & 0x40):
        raise ValueError("Invalid CUR1 timestamp or missing frame")
    samples = [event["samples"][name] for name in CHANNELS]
    raw = [s["raw"] for s in samples]
    if any(type(v) is not int or not 0 <= v <= 4095 for v in raw):
        raise ValueError("CUR1 raw code outside 12-bit range")
    if witness and (witness["sequence"] != seq or witness["flags"] != flags
                    or [witness[k] for k in ("u", "v", "w")] != [raw[i] for i in (0, 2, 3)]):
        raise ValueError("CUR1 and ADC1 fault witnesses disagree")
    if event["calibrated"] is not True or flags & 0x1e != 0x1e:
        return f"CUR1 fault event #{seq}: raw={raw}; calibration or current aperture invalid"
    zeros = [s["zero"] for s in samples]
    gains = [s["amps_per_count"] for s in samples]
    if (not all(0 < z < 4095 for z in zeros)
            or not all(math.isfinite(v) and v != 0 for v in gains)
            or gains[0] != gains[4] or gains[1] != gains[3]):
        raise ValueError("Invalid CUR1 current calibration")
    amps = [(v-z)*g for v, z, g in zip(raw, zeros, gains)]
    for s, a in zip(samples, amps):
        if "current_a" in s and not math.isclose(s["current_a"], a, abs_tol=1e-6):
            raise ValueError("CUR1 stored amps disagree with raw code and calibration")
    m = current_metrics(amps)
    return (f"CUR1 fault event #{seq} (one selected frame):\n"
            + ", ".join(f"{name}={v:+.4f} A" for name, v in zip(CHANNELS, amps))
            + f"\nThree-phase sum r={m.residual:+.4f} A; zero-sequence projection i0=r/3={m.i0:+.4f} A\n"
              f"Aligned U/V/W=({m.u_center:+.4f}, {amps[2]:+.4f}, {amps[3]:+.4f}) A\n"
              f"U late-early={m.du:+.4f} A, W center-early={m.dw:+.4f} A")


def unpack_wire(packets, key, layout, tag):
    data = bytes.fromhex(packets[key])
    if (len(data) != layout.size+2 or data[:4] != tag
            or binascii.crc_hqx(data[:-2], 0xffff) != int.from_bytes(data[-2:], "little")):
        raise ValueError(f"{key}: incorrect tag, length or CRC")
    return layout.unpack_from(data)[1:]


def window(stage, position):
    half_size = 3072 if stage < 3 else 2048
    if position < 2048:
        return 0
    if position < 2048+half_size:
        return 1
    if position < 2048+2*half_size:
        return 2
    raise ValueError("Position exceeds stage duration")


def summarize(label, observations):
    metrics = [m for _, m in observations]
    if len(metrics) == 1:
        m = metrics[0]
        return (f"{label}: n=1, r={1000*m.residual:+.2f}, i0={1000*m.i0:+.2f}, "
                f"dU={1000*m.du:+.2f}, dW={1000*m.dw:+.2f} mA")
    residuals = [1000*m.residual for m in metrics]
    abs_r = sorted(map(abs, residuals))
    tail = (f"P95|r|={abs_r[math.ceil(.95*len(abs_r))-1]:.2f}" if len(abs_r) >= 20
            else f"max|r|={abs_r[-1]:.2f}")
    return (f"{label}: n={len(metrics)}, stages={len({s for s, _ in observations if s != 255})}, "
            f"median(r)={statistics.median(residuals):+.2f}, median(i0)={statistics.median(residuals)/3:+.2f}, "
            f"median|r|={statistics.median(abs_r):.2f}, "
            f"{tail}, median|dU|={1000*statistics.median(abs(m.du) for m in metrics):.2f}, "
            f"median|dW|={1000*statistics.median(abs(m.dw) for m in metrics):.2f} mA")


def read_header(packets):
    version, slots, stages, capacity, off, drive, rail, reserved, hz, arr, period, control, center, rank, crest, osr = unpack_wire(packets, "AHD", HEADER, b"ADH1")
    if ((version, slots, stages, capacity, reserved) != (1, 12, 33, 32, 0) or off > capacity
            or drive > stages*slots or not 0 < rail < 2048 or not hz or not 1 < arr <= 65535
            or period != 2*arr or control < period or not 0 < rank < period//2
            or not rank <= center < control or crest not in (0, 1) or osr not in (1, 2, 4)):
        raise ValueError("Unsupported or inconsistent ADC audit header")
    return off, drive, rail, hz, arr, control, rank, crest


def finished_off(state):
    if (state["flags"] & 2 or not (state["sweep"] == 2 and state["app"] == 2 and not state["fault"]
                                   or state["sweep"] == 3 and state["app"] in (2, 5))):
        raise ValueError("Results require a completed or aborted sweep with the bridge off")


def audit_report(capture):
    state, packets = capture["status"], capture["packets"]
    finished_off(state)
    off, drive, rail, hz, arr, control, rank, crest = read_header(packets)
    if state["sweep"] == 2 and drive != 33*12:
        raise ValueError("Completed sweep lacks scheduled drive samples")
    progress = state["progress"] * 33
    if not math.isfinite(progress) or not 0 <= progress <= 33 or abs(progress-round(progress)) > .001:
        raise ValueError("Invalid completed-stage count")
    completed = round(progress)
    if (state["sweep"] == 2 and completed != 33
            or not completed*12 <= drive <= min(33, completed+1)*12):
        raise ValueError("Audit row count disagrees with sweep progress")
    calibration = unpack_wire(packets, "AZR", CALIBRATION, b"ADZ1")
    zeros, gains = calibration[:5], calibration[5:]
    if not all(0 < z < 4095 for z in zeros) or not all(math.isfinite(g) and g != 0 for g in gains):
        raise ValueError("Invalid audit calibration")
    expected_keys = {"AHD", "AZR", *(f"A{i:03d}" for i in range(off+drive))}
    if packets.keys() != expected_keys:
        raise ValueError("Audit packet inventory disagrees with header")
    groups = defaultdict(list)
    edge_groups = defaultdict(list)
    off_currents = []
    previous = None
    for i in range(off+drive):
        key = f"A{i:03d}"
        index, stage, slot, pos, vm, seq, tick, *fields = unpack_wire(packets, key, FRAME, b"ADR1")
        raw, ccr, frame_center = fields[:5], fields[5:8], fields[8]
        expected = (255, i) if i < off else divmod(i-off, 12)
        if ((index, stage, slot) != (i, *expected) or vm > 4095 or any(c > arr for c in ccr)
                or not rank <= frame_center < control or any(not rail < v < 4095-rail for v in raw)):
            raise ValueError(f"{key}: unexpected row identity, compare count or current ADC code")
        if previous:
            last_seq, last_tick, last_stage, last_pos = previous
            same_run = (stage == 255) == (last_stage == 255)
            if (same_run and not 0 < (seq-last_seq) % 2**32 < 2**31
                    or same_run and not 0 < (tick-last_tick) % 2**32 < 2**31
                    or (stage == last_stage != 255 and pos <= last_pos)):
                raise ValueError(f"{key}: duplicated or backward sample")
        previous = seq, tick, stage, pos
        amps = [(v-z)*gains[a] for v, z, a in zip(raw, zeros, PHASES)]
        m = current_metrics(amps)
        if stage == 255:
            if pos or any(ccr):
                raise ValueError(f"{key}: invalid bridge-off metadata")
            groups["bridge off"].append((stage, m))
            off_currents.append(amps)
            continue
        part = window(stage, pos)
        if part != slot//4:
            raise ValueError(f"{key}: sample in wrong stage window")
        axis = "DC" if stage < 3 else "AC alpha" if stage < 18 else "AC beta"
        group = f"{axis} / " + ("settling" if part == 0 else "acquisition")
        groups[group].append((stage, m))
        clearance = edge_clearance_us(ccr, timer_hz=hz, arr=arr, center_ticks=frame_center,
                                      rank_ticks=rank, crest=crest)
        if clearance is None:
            edge = "no switching compare"
        elif clearance < 2:
            edge = "[0,2) us"
        elif clearance < 5:
            edge = "[2,5) us"
        elif clearance < 10:
            edge = "[5,10) us"
        else:
            edge = ">=10 us"
        edge_groups[group, edge].append((stage, m))
    outcome = "completed" if state["sweep"] == 2 else "aborted"
    lines = [f"Sweep {outcome}, {completed}/33 stages complete. Scheduled samples: {off} bridge off, "
             f"{drive} driven; rank spacing {1e6*rank/hz:.4f} us.",
             "r=U interpolated+V center+W center; i0=r/3 is the zero-sequence projection. "
             "dU=late-early spans two ranks; dW=center-early spans one. "
             "P95 is descriptive for scheduled samples (n>=20); smaller groups show the maximum."]
    lines.extend(summarize(name, points) for name, points in groups.items())
    if off_currents:
        lines.append("Bridge-off readings after zero calibration, by aperture (mA):")
        for name, values in zip(CHANNELS, zip(*off_currents)):
            middle = statistics.median(values)
            mad = statistics.median(abs(v-middle) for v in values)
            lines.append(f"  {name}: n={len(values)}, median={1000*middle:+.2f}, MAD={1000*mad:.2f}")
    if edge_groups:
        lines.append("Estimated minimum spacing from ADC rank centers to ideal TIM1 compare edges (any leg); "
                     "timer alignment is estimated, physical switch times are unmeasured, "
                     "and duty and current vary with stage.")
        lines.extend(summarize(f"{group} / {edge}", points)
                     for (group, edge), points in sorted(edge_groups.items()))
    if "centered_current_fault" in capture:
        lines.append(event_report(capture["centered_current_fault"]))
    return "\n".join(lines)


def analyze(capture):
    if capture.get("format") == FORMAT:
        return audit_report(capture)
    adc = capture.get("adc", capture)
    if "centered_current_fault" in adc:
        return event_report(adc["centered_current_fault"], adc.get("fault_frame"))
    raise ValueError("Expected an ADC audit export or an existing CUR1 fault record")


def export_capture(elf):
    from current_sweep import query
    from swd_mailbox import open_stlink
    from uart_jog import centered_fault_snapshot

    with open_stlink(elf) as port:
        buffer = bytearray()
        state = query(port, buffer)
        finished_off(state._asdict())

        def read(name):
            port.send_command(name)
            return port.read(port.in_waiting).hex()

        packets = {"AHD": read("AHD"), "AZR": read("AZR")}
        off, drive, *_ = read_header(packets)
        for i in range(off+drive):
            key = f"A{i:03d}"
            packets[key] = read(key)
        if read("AHD") != packets["AHD"] or read("AZR") != packets["AZR"]:
            raise ValueError("Capture changed during export")
        final = query(port, buffer)
        finished_off(final._asdict())
        if (final.sweep, final.fault, final.progress) != (state.sweep, state.fault, state.progress):
            raise ValueError("Sweep changed during export")
        capture = dict(format=FORMAT, elf=str(elf.resolve()), status=state._asdict(), packets=packets)
        if state.fault:
            fault = centered_fault_snapshot(port)
            if fault is not None:
                capture["centered_current_fault"] = fault
        return capture


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--replay", type=Path, help="analyze a saved audit or centered-current fault")
    source.add_argument("--stlink", type=Path, metavar="ELF", help="export an existing sweep from the bridge-off board")
    parser.add_argument("--output", type=Path, help="new raw JSON file when exporting")
    args = parser.parse_args()
    if bool(args.stlink) != bool(args.output):
        parser.error("--output is required with --stlink and only applies to export")
    if args.output and (args.output.exists() or not args.output.parent.is_dir()):
        parser.error("choose a new file in an existing directory")
    if args.replay:
        with args.replay.open(encoding="utf-8") as f:
            capture = json.load(f)
    else:
        capture = export_capture(args.stlink)
    report = analyze(capture)
    if args.output:
        with args.output.open("x", encoding="utf-8") as f:
            json.dump(capture, f, indent=2)
    print(report)


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, ValueError, KeyError, TypeError) as exc:
        sys.exit(str(exc))
