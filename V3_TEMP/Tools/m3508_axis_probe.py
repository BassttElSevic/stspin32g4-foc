"""Acquire or replay the AXC1 free-shaft, initially stationary M3508 saliency probe."""

import argparse
import binascii
import json
import math
import struct
import sys
from datetime import datetime
from pathlib import Path
from statistics import median
from typing import NamedTuple

import axis_probe_diagnostics as diagnostics
from winding_fit import InvalidMeasurement, require, solve_terminal_impedance


CAP = struct.Struct("<4s4B4H6f")
POINT = struct.Struct("<4s4BH8f")
AXES = (0, 1, 1, 0, 0, 1, 1, 0)
FORMAT = "M3508-AXC1-crc16-v1"


class Profile(NamedTuple):
    hz: float
    drive_v: float
    trip_a: float
    tau_s: float
    terminal_lsb_v: float
    current_lsb_a: float
    cycles_per_half: int = 35


class Point(NamedTuple):
    current: tuple
    voltage: tuple


def decode(name, packet):
    layout = CAP if name == "CAP" else POINT
    if (len(packet) != layout.size + 2 or
            int.from_bytes(packet[-2:], "little") != binascii.crc_hqx(packet[:-2], 0xffff)):
        raise ValueError(f"{name}: bad packet length or CRC")
    tag, *fields = layout.unpack_from(packet)
    if not all(map(math.isfinite, fields)):
        raise ValueError(f"{name}: non-finite field")
    if name == "CAP":
        cycles = fields[6]
        if (tag != b"AXC1" or tuple(fields[:6]) != (1, 8, 2, 2, 512, 2048)
                or cycles not in (21, 35, 55) or fields[7] != 128):
            raise ValueError("Firmware is not the supported eight-stage AXC1 profile")
        p = Profile(*fields[8:], cycles)
        control_hz = p.hz*fields[4]/cycles
        if not (14_600 <= control_hz <= 15_400
                and any(math.isclose(p.drive_v, v, abs_tol=1e-6) for v in (.12, .18))
                and p.trip_a == 1.5 and 40e-6 <= p.tau_s <= 45e-6
                and .0085 <= p.terminal_lsb_v <= .0092 and .0051 <= p.current_lsb_a <= .0056):
            raise ValueError("Unexpected AXC1 timing, excitation, protection or R010 ADC scale")
        return p
    stage, axis, half, grid, count, *data = fields
    if (tag != b"AXP1" or stage >= len(AXES) or axis != AXES[stage] or half > 1 or grid > 1
            or name != f"M{stage*4+half*2+grid:02d}" or count != 256):
        raise ValueError(f"{name}: wrong probe point identity, direction or count")
    ia, ib, va, vb = (complex(*data[i:i+2]) for i in range(0, 8, 2))
    return Point((ia, ib), (va, vb))


def point_matrix(a, b, p):
    currents = (a.current[0], b.current[0], a.current[1], b.current[1])
    voltages = (a.voltage[0], b.voltage[0], a.voltage[1], b.voltage[1])
    require(max(map(abs, currents)) < p.trip_a,
            "measured fundamental exceeds the current trip setting")
    require(max(map(abs, voltages)) <= 3*p.drive_v,
            "measured fundamental inconsistent with the low-voltage probe")
    z, code_z, condition, volts = solve_terminal_impedance(currents, voltages, p.hz, p)
    omega = math.tau*p.hz
    la, lb = z[0].imag/omega, z[3].imag/omega
    coupling = (z[1].imag+z[2].imag)/(2*omega)
    # If every complex entry has a one-code error scale, each 2x2
    # perturbation has spectral norm <= 2 codes. Propagate BOTH I and V
    # through V I^-1. No 1/sqrt(N) claim for coherent ADC/PWM errors.
    filter_gain = abs(1+1j*omega*p.tau_s)
    s_min = p.terminal_lsb_v*filter_gain/code_z
    di = 2*p.current_lsb_a
    z_norm_bound = math.sqrt(sum(abs(v)**2 for v in z))
    err_z = (2*p.terminal_lsb_v*filter_gain+z_norm_bound*di)/(s_min-di)
    reciprocity = abs(z[1]-z[2])
    require(reciprocity <= 2*err_z, "off-diagonal mismatch exceeds the ADC resolution scale")
    # Traceless tensor coordinates encode twice the principal-line angle.
    return dict(shape=complex(la-lb, 2*coupling), midpoint=(la+lb)/2,
                code_l=err_z/omega, reciprocity_l=reciprocity/(2*omega),
                condition=condition, driven_v=volts, z=z, s_min=s_min)


def central_tensor(fits):
    shapes = [r["shape"] for r in fits]
    return (complex(median(v.real for v in shapes), median(v.imag for v in shapes)),
            median(r["midpoint"] for r in fits))


def fitted_line(shape, midpoint):
    # Float32 wire rounding can give an exactly isotropic synthetic matrix a
    # tiny nonzero gap. An eigenline at this scale is numerically undefined.
    if abs(shape) <= 1e-6*abs(midpoint):
        return None
    return (90+.5*math.degrees(math.atan2(shape.imag, shape.real))) % 180


def maximum_line_difference(pairs):
    distances = [abs((a-b+90) % 180-90) for a, b in pairs if a is not None and b is not None]
    return max(distances, default=None)


def all_pairs(values):
    return ((a, b) for i, a in enumerate(values) for b in values[i+1:])


def infer(profile, points):
    """Sixteen same-position estimates: 4 alpha/beta pairs x 2 halves x 2 ADC grids."""
    fits, pairs, issues = [], [], []
    grid_diffs, half_diffs = [], []
    for pair in range(4):
        a, b = sorted((2*pair, 2*pair+1), key=AXES.__getitem__)
        subset, lines = [], [None]*4
        for k in range(4):
            if max(4*a+k, 4*b+k) >= len(points):
                continue
            try:
                fit = point_matrix(points[4*a+k], points[4*b+k], profile)
            except InvalidMeasurement as exc:
                issues.append(f"pair {pair+1}, half {k//2}, grid {k%2}: {exc}")
            else:
                subset.append(fit)
                lines[k] = fitted_line(fit["shape"], fit["midpoint"])
        fits.extend(subset)
        grid_diff = maximum_line_difference([(lines[0], lines[1]), (lines[2], lines[3])])
        half_diff = maximum_line_difference([(lines[0], lines[2]), (lines[1], lines[3])])
        if grid_diff is not None:
            grid_diffs.append(grid_diff)
        if half_diff is not None:
            half_diffs.append(half_diff)
        summary = dict(pair=pair+1, drive_order="AB" if a<b else "BA", estimates=len(subset),
                       fitted_line_deg=None, low_h=None, high_h=None,
                       max_half_disagreement_deg=half_diff, max_grid_disagreement_deg=grid_diff)
        if subset:
            shape, mid = central_tensor(subset)
            summary.update(fitted_line_deg=fitted_line(shape, mid),
                           low_h=mid-abs(shape)/2, high_h=mid+abs(shape)/2)
        pairs.append(summary)
    data = dict(resolved=False, angle_deg=None, fitted_line_deg=None, angle_scale_deg=None,
                reasons=issues, hz=profile.hz, cycles_per_half=profile.cycles_per_half,
                drive_v=profile.drive_v, estimates=len(fits), pairs=pairs,
                max_cross_pair_disagreement_deg=maximum_line_difference(
                    all_pairs([p["fitted_line_deg"] for p in pairs])),
                max_grid_disagreement_deg=max(grid_diffs, default=None),
                max_half_disagreement_deg=max(half_diffs, default=None))
    if len(fits) != 16:
        issues.append(f"only {len(fits)}/16 usable impedance matrices")
        return data

    center, midpoint = central_tensor(fits)
    gap = abs(center)
    spread = max(abs(r["shape"]-center) for r in fits)
    center_spread = max(abs(r["midpoint"]-midpoint) for r in fits)
    code_l = max(r["code_l"] for r in fits)
    reciprocity = max(r["reciprocity_l"] for r in fits)
    # Twice the operator error bounds error in the two-coordinate shape.
    # Geometric angle on this doubled-angle plane is halved for a stator line.
    resolution = 2*(code_l+reciprocity)
    radius = resolution+spread
    if center_spread > max(code_l, .2*midpoint):
        issues.append("mean inductance changes between pairs, halves or aperture grids")
    if midpoint-gap/2 <= code_l:
        issues.append("smaller inductance is below the ADC resolution scale")
    if gap <= radius:
        issues.append("inductance contrast is unresolved against ADC and repeat/grid spread")
    elif radius/gap > math.sin(math.radians(40)):
        issues.append("line-angle sensitivity exceeds 20 electrical degrees")
    if spread > .35*gap:
        issues.append("saliency magnitude or line changes between repeats, halves or grids")
    if spread <= .35*gap:
        data["fitted_line_deg"] = fitted_line(center, midpoint)
    data.update(resolved=not issues, low_h=midpoint-gap/2, high_h=midpoint+gap/2, contrast_h=gap,
                shape_spread_h=spread, shape_code_scale_h=2*code_l,
                shape_reciprocity_h=2*reciprocity,
                worst_condition=max(r["condition"] for r in fits),
                min_driven_terminal_v=min(r["driven_v"] for r in fits))
    if not issues:
        data["angle_deg"] = data["fitted_line_deg"]
        data["angle_scale_deg"] = .5*math.degrees(math.asin(radius/gap))
    return data


def completed_stages(s):
    if (s["app"] not in (2, 5) or s["sweep"] not in (2, 3)
            or s["flags"] not in (0, 1, 4, 5) or not 0 <= s["progress"] <= 1):
        raise ValueError("results require a terminal probe state with the bridge off")
    stages = round(8*s["progress"])
    if (abs(s["progress"]-stages/8) > .0001 or
            s["sweep"] == 2 and (stages != 8 or s["fault"] or s["app"] != 2 or s["flags"] != 5)):
        raise ValueError("inconsistent probe completion status")
    return stages


def analyze(run):
    if run.get("format") != FORMAT:
        raise ValueError("replay requires a dedicated AXC1 probe capture")
    packets = run["packets"]
    p = decode("CAP", bytes.fromhex(packets["CAP"]))
    stages = completed_stages(run["status"])
    names = [f"M{i:02d}" for i in range(4*stages)]
    if set(packets) != {"CAP", *names}:
        raise ValueError("missing or unexpected raw probe packets")
    points = [decode(name, bytes.fromhex(packets[name])) for name in names]
    report = infer(p, points)
    if "aperture_packets" in run:
        report["apertures"], paired = diagnostics.reconstruct(run["aperture_packets"], points, AXES, p.hz)
        # Keep the firmware's centered-current fit at the top level for direct
        # comparison. Both fits use the same measured terminal voltage.
        differential = report["simultaneous_current_fit"] = infer(p, paired)
        if run["status"]["sweep"] != 2 or run.get("sweep_error"):
            differential.update(resolved=False, angle_deg=None, angle_scale_deg=None)
            differential["reasons"].insert(0, run.get("sweep_error") or f"aborted after {stages}/8 stages")
    if "placement_packet" in run:
        report["placement"] = diagnostics.placement(bytes.fromhex(run["placement_packet"]))
    if "encoder_packets" in run:
        report["encoder"] = {when: diagnostics.encoder(bytes.fromhex(raw))
                             for when, raw in run["encoder_packets"].items()}
    if "coast_packets" in run:
        report["coast"] = diagnostics.coast_record(run["coast_packets"])
    if "requested_sector" in run and run["status"]["sweep"] == 2:
        place = report.get("placement", {})
        if (not place.get("completed") or place.get("command_sector") != run["requested_sector"] or
                place.get("mode") != run.get("placement_mode", "fixed")):
            raise ValueError("completed placement capture lacks matching board metadata")
    if run["status"]["sweep"] != 2 or run.get("sweep_error"):
        report.update(resolved=False, angle_deg=None, angle_scale_deg=None)
        report["reasons"].insert(0, run.get("sweep_error") or f"aborted after {stages}/8 stages")
    return report


def wire_packet(link, name):
    if link.in_waiting:
        raise RuntimeError("unexpected pending data in ST-LINK mailbox")
    link.send_command(name)
    return link.read(link.in_waiting)


def read_packet(link, name):
    data = wire_packet(link, name)
    decode(name, data)
    return data.hex()


def acquire(args):
    from current_sweep import query, report, sweep
    from m3508_winding import adc_state, read_packet as read_winding_packet
    from swd_mailbox import open_stlink
    with open_stlink(args.stlink) as link:
        packets = {"CAP": read_packet(link, "CAP")}
        buffer = bytearray()
        initial = query(link, buffer)
        report(initial)
        if not (args.run or args.read):
            return None
        saved = dict(format=FORMAT, acquired=datetime.now().astimezone().isoformat(),
                     stlink_elf=str(args.stlink.resolve()), initial_status=initial._asdict(),
                     packets=packets)
        approach = getattr(args, "approach_sector", None)
        sector = getattr(args, "place_sector", None) if approach is None else approach
        start_command = "SWP"
        if sector is not None:
            if not args.run or sector not in range(12):
                raise ValueError("placement requires a single run and a sector from 0 to 11")
            saved["requested_sector"] = sector
            saved["placement_mode"] = "fixed" if approach is None else "approach"
            start_command = f"{'P' if approach is None else 'T'}{sector:02d}"
        with args.output.open("x", encoding="utf-8") as out:
            try:
                if args.run:
                    if initial.sweep != 0:
                        raise RuntimeError("--run needs a fresh AXC1 image in IDLE")
                    if initial.flags == 5 and initial.app == 2 and not initial.fault:
                        enc = wire_packet(link, "ENC")
                        if enc:
                            saved["encoder_packets"] = {"before": enc.hex()}
                            diagnostics.encoder(enc)
                    try:
                        sweep(link, buffer, initial, start_command)
                    except RuntimeError as exc:
                        saved["sweep_error"] = str(exc)
                status = query(link, buffer)._asdict()
                saved["status"] = status
                stages = completed_stages(status)
                enc = wire_packet(link, "ENC")
                if enc:
                    saved.setdefault("encoder_packets", {})["after"] = enc.hex()
                    diagnostics.encoder(enc)
                for i in range(4*stages):
                    name = f"M{i:02d}"
                    packets[name] = read_packet(link, name)
                placement = wire_packet(link, "PRM")
                if placement:
                    saved["placement_packet"] = placement.hex()
                    diagnostics.placement(placement)
                    header = wire_packet(link, "Q00")
                    if header:
                        coast = saved["coast_packets"] = {"Q00": header.hex()}
                        pages, _, _ = diagnostics.coast_header(header)
                        for page in range(1, pages+1):
                            name = f"Q{page:02d}"
                            coast[name] = wire_packet(link, name).hex()
                        diagnostics.coast_record(coast)
                scale = wire_packet(link, "C32")
                if scale:
                    aperture = saved["aperture_packets"] = {"C32": scale.hex()}
                    diagnostics.calibration(scale)
                    for i in range(4*stages):
                        for prefix in "RC":
                            name = f"{prefix}{i:02d}"
                            data = wire_packet(link, name)
                            aperture[name] = data.hex()
                            diagnostics.channel(data, i, AXES, prefix == "R")
                if status["fault"]:
                    saved["fault_voltage_packet_hex"] = read_winding_packet(link, buffer, "E00").hex()
                    saved["adc"] = adc_state(link)
            except (OSError, ValueError, RuntimeError) as exc:
                saved["acquisition_error"] = str(exc)
                print(f"Saving available evidence to {args.output.resolve()}", file=sys.stderr)
                raise
            finally:
                json.dump(saved, out, indent=2, allow_nan=False)
        print(f"Saved {args.output.resolve()}")
    return analyze(saved)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--stlink", type=Path, metavar="ELF", help="status only by default")
    source.add_argument("--replay", type=Path, metavar="JSON")
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--run", action="store_true", help="energize once with the AXC1 profile")
    action.add_argument("--read", action="store_true", help="export the last result with bridge off")
    parser.add_argument("--at-rest", action="store_true", help="confirm initially stationary rotor")
    pose = parser.add_mutually_exclusive_group()
    pose.add_argument("--place-sector", type=int, choices=range(12),
                      help="apply a stationary current field before probing a free rotor, at 30 degrees per sector")
    pose.add_argument("--approach-sector", type=int, choices=range(12),
                      help="move the current field slowly by 90 electrical degrees into the selected sector before probing")
    parser.add_argument("--calibration", type=Path,
                        help="apply a previously fitted stator-bias model to the capture")
    parser.add_argument("--output", type=Path, help="new raw packet capture")
    args = parser.parse_args(argv)
    if bool(args.at_rest) != bool(args.run):
        parser.error("--run and --at-rest must be given together")
    if (args.place_sector is not None or args.approach_sector is not None) and not args.run:
        parser.error("sector placement requires --run")
    model = None
    if args.calibration:
        if not (args.run or args.read or args.replay):
            parser.error("--calibration requires a capture or replay")
        model = json.loads(args.calibration.read_text(encoding="utf-8"))
    if args.run or args.read:
        if not args.stlink or not args.output or args.output.exists() or not args.output.parent.is_dir():
            parser.error("--run/--read requires --stlink ELF and --output NEW.json in an existing directory")
    elif args.output:
        parser.error("--output requires --run or --read")
    if args.replay:
        with args.replay.open(encoding="utf-8") as f:
            result = analyze(json.load(f))
    else:
        result = acquire(args)
    if result is not None:
        if model is not None:
            from axis_bias_calibration import apply_calibration
            path = args.replay or args.output
            result["calibrated"] = apply_calibration(model, json.loads(path.read_text(encoding="utf-8")))
        print(json.dumps(result, indent=2, allow_nan=False))
        if model is not None:
            return result["calibrated"]["relative_angle_deg"] is not None
        if result["resolved"]:
            print("Smaller-inductance stator line from +alpha toward +beta, modulo 180 electrical degrees. "
                  "Angle scale uses nominal analog gains/RC, ADC resolution and observed repeat spread. "
                  "Magnet polarity and rotor motion are unobserved.")
        return result["resolved"]
    return True


if __name__ == "__main__":
    try:
        sys.exit(0 if main() else 2)
    except (OSError, ValueError, RuntimeError, KeyError) as error:
        sys.exit(str(error))
