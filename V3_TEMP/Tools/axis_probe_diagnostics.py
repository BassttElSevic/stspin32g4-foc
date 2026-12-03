"""Decode the optional, post-shutdown AXC1 ADC aperture and placement records."""
import binascii
import cmath
import math
import struct
from statistics import median


def unpack(packet, layout, magic):
    if (len(packet) != struct.calcsize(layout)+2 or packet[:4] != magic or
            int.from_bytes(packet[-2:], "little") != binascii.crc_hqx(packet[:-2], 0xffff)):
        raise ValueError(f"bad {magic!r} diagnostic packet or CRC")
    fields = struct.unpack_from(layout, packet)[1:]
    if not all(map(math.isfinite, fields)):
        raise ValueError("non-finite diagnostic data")
    return fields


def encoder(packet):
    if (len(packet) != 32 or packet[:4] != b"ENC1" or
            int.from_bytes(packet[-2:], "little") != binascii.crc_hqx(packet[:-2], 0xffff)):
        raise ValueError("invalid encoder packet or CRC")
    version, valid, good, attempts, count, cpr = struct.unpack_from("<4BHH", packet, 4)
    if (version != 1 or valid not in (0, 1) or attempts != 3 or good > attempts or cpr != 16384 or
            bool(valid) != (good == attempts) or (count >= cpr if valid else count != 65535)):
        raise ValueError("inconsistent encoder status")
    rows = []
    for raw, hal, flags in struct.iter_unpack("<4sBB", packet[12:-2]):
        if flags & ~7:
            raise ValueError("unexpected encoder flags")
        rows.append(dict(raw_spi=raw.hex(), transport=hal, checks=flags))
    if good != sum(row["checks"] == 7 and row["transport"] == 0 for row in rows):
        raise ValueError("encoder success count disagrees with SPI transactions")
    return dict(valid=bool(valid), count=count if valid else None, counts_per_turn=cpr, transfers=rows)


def placement(packet):
    version, sector, state, mode, count, deg, amps, limit, ia, ib, va, vb, peak = unpack(
        packet, "<4s4BI8f", b"APL1")
    targets = (.6,) if mode == 0 else (.45, .7)
    if (version != 1 or sector >= 12 or state not in (1, 2) or mode not in (0, 1) or
            deg != 30*sector or not any(math.isclose(amps, a, abs_tol=1e-6) for a in targets) or limit != 1 or
            (state == 2 and not count) or peak < 0):
        raise ValueError("invalid placement metadata")
    return dict(command_sector=sector, mode=("fixed", "approach")[mode],
                commanded_field_electrical_deg=deg, completed=state == 2,
                target_a=amps, voltage_limit_v=limit, plateau_samples=count,
                mean_current_ab_a=[ia, ib], mean_command_voltage_ab_v=[va, vb], peak_phase_a=peak)


def calibration(packet):
    version, currents, voltages, reserved, clock, ticks, *values = unpack(
        packet, "<4s4B2I8f", b"AXD1")
    if ((version, currents, voltages, reserved) != (1, 5, 3, 0) or not 0 < ticks < clock or
            not all(0 < z < 4095 for z in values[:5]) or
            not all(.0051 <= abs(g) <= .0056 for g in values[5:])):
        raise ValueError("invalid aperture timing, offset or gain")
    return ticks/clock, values[:5], values[5:]


def channel(packet, index, axes, current):
    fmt, magic = ("<4s4BH12f", b"AXI1") if current else ("<4s4BH6f", b"AXV1")
    stage, axis, half, grid, count, *values = unpack(packet, fmt, magic)
    if (stage, axis, half, grid, count) != (index//4, axes[index//4], index//2%2, index%2, 256):
        raise ValueError("diagnostic aperture index mismatch")
    return [complex(*values[k:k+2]) for k in range(0, len(values), 2)]


def clarke(u, v, w):
    return (2*u-v-w)/3, (v-w)/math.sqrt(3)


def calibrated_currents(raw, zeros, gains):
    """Lock-in phasors in amperes, at the five physical apertures."""
    phases = (0, 2, 1, 2, 0)
    return tuple(gains[phase]*(raw[j]+(2048-zeros[j])*raw[5])
                 for j, phase in enumerate(phases))


def simultaneous_current(u1, w1, v2, w2, early_to_center):
    """Subtract within each simultaneous pair, then align both to the center rank."""
    uw = (u1-w1)*early_to_center
    vw = v2-w2
    return (2*uw-vw)/3, vw/math.sqrt(3)


def reconstruct(packets, points, axes, hz):
    """Return the original aperture diagnostics and a second set of AXC1 points."""
    count = len(points)
    expected = {"C32", *(f"{k}{i:02d}" for i in range(count) for k in "RC")}
    if set(packets) != expected:
        raise ValueError("missing or extra aperture diagnostic packets")
    dt, zeros, gains = calibration(bytes.fromhex(packets["C32"]))
    early = cmath.exp(1j*math.tau*hz*dt)
    kcl, kcl_aligned, w_mismatch, i_diff, v_diff = [], [], [], [], []
    paired_points, alpha_change, kcl_uw = [], [], []
    for i, point in enumerate(points):
        raw = channel(bytes.fromhex(packets[f"R{i:02d}"]), i, axes, True)
        voltages = channel(bytes.fromhex(packets[f"C{i:02d}"]), i, axes, False)
        u1, w1, v2, w2, u3 = calibrated_currents(raw, zeros, gains)
        amps = simultaneous_current(u1, w1, v2, w2, early)
        paired_points.append(point._replace(current=amps))
        alpha_change.append(abs(amps[0]-point.current[0]))
        # Infer only U from the early U-W and measured central W. The sum
        # with the measured central V,W retains an observable KCL residual.
        kcl_uw.append(abs((u1-w1)*early+v2+2*w2))
        u = (u1+u3)/2
        i_diff.extend(abs(a-b) for a, b in zip(clarke(u, v2, w2), point.current))
        v_diff.extend(abs(a-b) for a, b in zip(clarke(*voltages), point.voltage))
        kcl.append(abs(u+v2+w2))
        kcl_aligned.append(abs((u1*early+u3/early)/2+v2+w2))
        w_mismatch.append(abs(w1*early-w2))
    summary = dict(rank_spacing_s=dt, windows=count,
                max_current_replay_error_a=max(i_diff, default=None),
                max_voltage_replay_error_v=max(v_diff, default=None),
                median_fundamental_kcl_a=median(kcl) if count else None,
                median_rank_aligned_kcl_a=median(kcl_aligned) if count else None,
                median_early_uw_center_vw_kcl_a=median(kcl_uw) if count else None,
                median_simultaneous_alpha_change_a=median(alpha_change) if count else None,
                median_early_center_w_difference_a=median(w_mismatch) if count else None)
    return summary, paired_points


def summarize(packets, points, axes, hz):
    return reconstruct(packets, points, axes, hz)[0]


def coast_header(packet):
    version, per_packet, bins, pages, bin_us, span_ms, total, clock, scale, lag_us = unpack(
        packet, "<4s4B2H2I2f", b"QCH1")
    if ((version, per_packet, bins, pages, bin_us, span_ms) != (1, 3, 200, 67, 2000, 400)
            or not clock or not .0085 <= scale <= .0092 or not 0 < lag_us < 10):
        raise ValueError("unexpected coast ADC profile")
    return pages, total, scale


def coast_record(packets):
    pages, total, scale = coast_header(bytes.fromhex(packets["Q00"]))
    if set(packets) != {f"Q{k:02d}" for k in range(pages+1)}:
        raise ValueError("missing or extra coast ADC packets")
    bins = []
    for page in range(1, pages+1):
        first = 3*(page-1)
        length = min(3, 200-first)
        packet = bytes.fromhex(packets[f"Q{page:02d}"])
        values = unpack(packet, "<4s4B"+"BB8H"*length, b"QCB1")
        if tuple(values[:4]) != (1, page, first, length):
            raise ValueError("coast bin identity mismatch")
        for j in range(length):
            n, flags, u, v, w, ulo, vlo, wlo, start, stop = values[4+j*10:14+j*10]
            if flags >= 64 or (n and not 0 <= start <= stop <= 2000):
                raise ValueError("invalid coast bin timing or flags")
            bins.append((n, flags, (u/16, v/16, w/16)))
    if sum(n for n, _, _ in bins) != total:
        raise ValueError("coast frame count mismatch")
    clean = [(idx, codes) for idx, (n, flags, codes) in enumerate(bins) if n and flags == 0]
    late = [codes for idx, codes in clean if idx >= 165]
    baseline = tuple(map(median, zip(*late))) if len(late) >= 10 else None
    amplitude = []
    if baseline:
        for idx, codes in clean:
            a, b = clarke(*[(c-z)*scale for c, z in zip(codes, baseline)])
            amplitude.append((idx, math.hypot(a, b)))
    early = [v for i, v in amplitude if 3 <= i < 150]
    tail = [v for i, v in amplitude if i >= 165]
    # Discard the bridge-off transition and require two independent unclipped
    # line voltages. Report signal level; a static rotor angle is not observed.
    threshold = max(3*scale, 6*median(tail)) if tail else None
    return dict(frames=total, populated_bins=sum(n>0 for n, _, _ in bins),
                unclipped_bins=len(clean), unclipped_baseline_bins=len(late),
                rail_bins_uvw=[sum(bool(n and flags & ((1 << i) | (8 << i)))
                                   for n, flags, _ in bins) for i in range(3)],
                max_early_above_baseline_v=max(early, default=None), signal_threshold_v=threshold,
                early_bins_above_threshold=sum(v>threshold for v in early) if threshold is not None else None)
