"""Locked-rotor two-axis impedance fit using measured motor-terminal voltage."""

import cmath
import math
import statistics


DC_REFERENCES = (0.16, -0.16, -0.32, 0.32, 0.32, -0.32, -0.16, 0.16)
REVERSALS = ((0, 1), (3, 2), (4, 5), (7, 6))
GROUPS = tuple((half, grid) for half in range(2) for grid in range(2))
AXIS_NAMES = ("alpha", "beta")


class InvalidMeasurement(ValueError):
    pass


def require(condition, message):
    if not condition:
        raise InvalidMeasurement(message)


def index_records(records, key, parameters):
    result = {}
    for record in records:
        identity = key(record)
        require(identity not in result, f"duplicate record {identity}")
        require(record.half in (0, 1) and record.grid in (0, 1), f"invalid half/grid {identity}")
        require(record.count == 1024, f"expected 1,024 samples per half/grid at {identity}")
        require(all(cmath.isfinite(value) for value in parameters(record)), f"nonfinite data {identity}")
        result[identity] = record
    return result


def line(points):
    mean_i = statistics.mean(p[0] for p in points)
    mean_v = statistics.mean(p[1] for p in points)
    variance = sum((i - mean_i)**2 for i, v in points)
    require(variance > 0, "DC current has no measured range")
    slope = sum((i - mean_i)*(v - mean_v) for i, v in points) / variance
    return slope, mean_v - slope*mean_i


def fit_dc(records, profile):
    indexed = index_records(records, lambda p: (p.stage, p.half, p.grid),
                            lambda p: (p.reference, p.current, p.voltage))
    expected = {(stage, h, g) for stage in range(len(DC_REFERENCES)) for h, g in GROUPS}
    require(indexed.keys() == expected, f"DC requires 32 distinct plateau/half/grid records, got {len(indexed)}")
    require(len({r.count for r in indexed.values()}) == 1, "DC grid/half sample counts differ")
    grid_fits, pair_fits, reverse_residuals = [], [], []
    spans = []
    for half, grid in GROUPS:
        points = []
        for stage, target in enumerate(DC_REFERENCES):
            r = indexed[stage, half, grid]
            require(abs(r.reference - target) < 0.001, f"unexpected DC reference at stage {stage}")
            require(abs(r.current-target) <= max(4*profile.current_lsb_a, 0.15*abs(target)),
                    f"stage {stage} measured {r.current:.3f} A at a {target:+.2f} A reference")
            points.append((r.current, r.voltage))
        span = max(i for i, v in points) - min(i for i, v in points)
        spans.append(span)
        slope, offset = line(points)
        require(slope*span >= 6*profile.terminal_lsb_v,
                f"DC fitted voltage span {1000*slope*span:.1f} mV below six terminal ADC codes")
        grid_fits.append(slope)
        for pos, neg in REVERSALS:
            di = points[pos][0] - points[neg][0]
            dv = points[pos][1] - points[neg][1]
            require(dv >= 2*profile.terminal_lsb_v,
                    f"DC reversal stages {pos}/{neg} give only {1000*dv:.1f} mV")
            pair_fits.append(dv/di)
        # The second half of the sequence repeats both amplitudes in reverse
        # order. Predict it using only the first four plateaus (and vice versa).
        for training, held_out in ((points[:4], points[4:]), (points[4:], points[:4])):
            r_train, v0_train = line(training)
            reverse_residuals.extend(abs(v - (v0_train + r_train*i)) for i, v in held_out)
        # A separate constant offset per carrier grid is allowed. A slope
        # difference or curvature within one grid is observable.
        residual = max(abs(v-(offset+slope*i)) for i,v in points)
        require(residual <= max(profile.terminal_lsb_v, 0.12*slope*span),
                f"nonlinear DC voltage/current relation, peak residual {1000*residual:.1f} mV")
    # Equal representation of the four acquisition groups; each fit kept
    # its own intercept, so a carrier-grid DC offset cannot tilt the result.
    rs = statistics.mean(grid_fits)
    grid_spread = max(abs(value-rs) for value in grid_fits)
    pair_spread = max(abs(value-rs) for value in pair_fits)
    require(grid_spread <= 0.15*rs, "DC half/grid slopes differ from the fit by more than 15%")
    require(pair_spread <= 0.25*rs, "bipolar slopes differ across amplitudes or repeats by more than 25%")
    prediction = max(reverse_residuals)
    require(prediction <= max(profile.terminal_lsb_v, 0.12*rs*min(spans)),
            f"held-out DC reversal misses by {1000*prediction:.1f} mV")
    # Descriptive envelope, not a confidence interval. Two raw ADC codes
    # conservatively allow for differencing and axis reconstruction.
    code_scale = 2*(profile.terminal_lsb_v + rs*profile.current_lsb_a)/min(spans)
    return rs, max(pair_spread, grid_spread, code_scale), (
        f"DC {rs:.4f} ohm, reversed-pair range {min(pair_fits):.4f}..{max(pair_fits):.4f} ohm, "
        f"held-out peak voltage error {1000*prediction:.1f} mV")


def axis_index(axis):
    if axis in (0, "alpha", "d"):
        return 0
    if axis in (1, "beta", "q"):
        return 1
    raise InvalidMeasurement(f"unknown excitation axis {axis!r}")


def impedance_matrix(alpha, beta, profile):
    f = alpha.hz
    require(f > 0 and math.isclose(f, beta.hz, rel_tol=1e-5), "paired excitations have mismatched frequencies")
    require(all(math.isclose(r.reference, profile.peak_ref_a, abs_tol=0.001) for r in (alpha, beta)),
            f"AC excitation amplitude disagrees with the profile ({profile.peak_ref_a:.3f} A peak)")
    # Columns correspond to independent excitations, rows to measured axes.
    a, b = alpha.current, beta.cross
    c, d = alpha.cross, beta.current
    det = a*d-b*c
    norm2 = abs(a)**2+abs(b)**2+abs(c)**2+abs(d)**2
    require(abs(det) > 0 and norm2 > 0, "singular excitation-current matrix")
    s_max = math.sqrt(0.5*(norm2 + math.sqrt(max(0, norm2**2 - 4*abs(det)**2))))
    s_min = abs(det)/s_max
    condition = s_max/s_min
    require(condition <= 4 and s_min >= max(0.06, 10*profile.current_lsb_a),
            f"ill-conditioned or weak current excitation, condition {condition:.2f}, "
            f"smallest singular value {s_min:.3f} A")
    correction = 1 + 1j*math.tau*f*profile.tau_s
    uv = (alpha.voltage, beta.cross_voltage, alpha.cross_voltage, beta.voltage)
    terminal_min = min(abs(alpha.voltage), abs(beta.voltage))
    require(terminal_min >= 2*profile.terminal_lsb_v,
            f"measured driven-axis voltage {1000*terminal_min:.1f} mV below two terminal ADC codes")
    u, v, w, x = (sample*correction for sample in uv)
    z = ((u*d-v*c)/det, (v*a-u*b)/det, (w*d-x*c)/det, (x*a-w*b)/det)
    scale = max(abs(z[0]), abs(z[3]))
    require(abs(z[1]-z[2]) <= 0.25*scale,
            f"nonreciprocal off-diagonal impedance, mismatch {abs(z[1]-z[2]):.3f} ohm")
    # Positive real part for passive electrical power, using the Hermitian
    # part of Z; positive definite symmetric incremental inductance at rest.
    loss_coupling = abs(0.5*(z[1]+z[2].conjugate()))
    inductive_coupling = 0.5*(z[1].imag+z[2].imag)
    require(z[0].real > 0 and z[3].real > 0 and z[0].real*z[3].real > loss_coupling**2,
            "impedance matrix has a nonpositive dissipative mode")
    require(z[0].imag > 0 and z[3].imag > 0 and z[0].imag*z[3].imag > inductive_coupling**2,
            "incremental inductance matrix has a nonpositive mode")
    code_z = profile.terminal_lsb_v*abs(correction)/s_min
    return z, code_z, condition, terminal_min


def fit_tone(indexed, tone, profile, rs):
    records = [indexed[axis, tone, h, g] for axis in range(2) for h,g in GROUPS]
    f = records[0].hz
    require(all(math.isclose(r.hz, f, rel_tol=1e-5) for r in records), "grid/half frequency mismatch")
    require(len({r.count for r in records}) == 1, "AC grid/half sample counts differ")
    angular = math.tau*f
    channels = [[], []]
    real_parts = [[], []]
    code_scales, conditions, voltages = [], [], []
    for h, g in GROUPS:
        z, code_z, condition, volts = impedance_matrix(indexed[0,tone,h,g], indexed[1,tone,h,g], profile)
        for axis, diagonal in enumerate((z[0], z[3])):
            channels[axis].append(diagonal.imag/angular)
            real_parts[axis].append(diagonal.real)
        code_scales.append(code_z)
        conditions.append(condition)
        voltages.append(volts)
    estimates = []
    for axis in range(2):
        points = channels[axis]
        center = statistics.median(points)
        spread = max(abs(v-center) for v in points)
        require(spread <= 0.25*center, f"{AXIS_NAMES[axis]} inductance disagrees across halves/grids")
        r_center = statistics.median(real_parts[axis])
        require(max(abs(v-r_center) for v in real_parts[axis]) <= 0.30*r_center,
                f"{AXIS_NAMES[axis]} AC resistance disagrees across halves/grids")
        if rs is not None:
            require(abs(r_center-rs) <= 0.35*rs,
                    f"{AXIS_NAMES[axis]} AC loss {r_center:.3f} ohm disagrees with DC {rs:.3f} ohm")
        # Require a resolved quadrature component, not merely a large
        # resistive voltage phasor with an indeterminate phase angle.
        code_l = max(code_scales)/angular
        require(center >= 1.5*code_l,
                f"{AXIS_NAMES[axis]} quadrature signal below 1.5 equivalent terminal ADC codes")
        estimates.append((center, max(code_l, spread)))
    return f, estimates, (f"{f:.1f} Hz: L alpha/beta {1e6*estimates[0][0]:.1f}/"
                           f"{1e6*estimates[1][0]:.1f} uH, max current-matrix condition "
                           f"{max(conditions):.2f}, minimum driven terminal voltage {1000*min(voltages):.1f} mV")


def analyze(dc, ac, profile):
    """Return nominal-gain estimates, empirical/resolution scales and rejection reasons."""
    result = {f"{name}{suffix}": None for name, suffix in (
        ("rs", "_ohm"), ("rs_spread", "_ohm"), ("l_alpha", "_h"), ("l_beta", "_h"),
        ("l_alpha_spread", "_h"), ("l_beta_spread", "_h"))}
    notes = result["diagnostics"] = []
    if not (all(map(math.isfinite, (profile.tau_s, profile.terminal_lsb_v, profile.current_lsb_a))) and
            profile.tau_s >= 0 and profile.terminal_lsb_v > 0 and profile.current_lsb_a > 0):
        notes.append("Invalid voltage RC constant or terminal/current ADC scale")
        return result
    try:
        rs, envelope, detail = fit_dc(dc, profile)
        result.update(rs_ohm=rs, rs_spread_ohm=envelope)
        notes.append(detail)
    except InvalidMeasurement as error:
        notes.append(f"DC rejected: {error}")
    try:
        indexed = index_records(ac, lambda r: (axis_index(r.axis), r.tone, r.half, r.grid),
                                lambda r: (r.hz, r.reference, r.current, r.cross, r.voltage, r.cross_voltage))
        require(all(key[1] in (0, 1, 2) for key in indexed), "unexpected AC tone index")
    except InvalidMeasurement as error:
        notes.append(f"AC rejected: {error}")
        return result
    fits = []
    for tone in range(3):
        targets = [(axis,tone,h,g) for axis in range(2) for h,g in GROUPS]
        try:
            require(all(key in indexed for key in targets), "missing axis, half or grid")
            frequency, estimates, detail = fit_tone(indexed, tone, profile, result["rs_ohm"])
            fits.append((frequency, estimates))
            notes.append(detail)
        except InvalidMeasurement as error:
            notes.append(f"Tone {tone} rejected: {error}")
    if len(fits) < 2:
        notes.append("Inductance unavailable: fewer than two qualified frequencies")
        return result
    if max(f for f, _ in fits)/min(f for f, _ in fits) < 1.5:
        notes.append("Inductance unavailable: qualified frequencies span less than a factor of 1.5")
        return result
    for axis, name in enumerate(AXIS_NAMES):
        points = [values[axis][0] for _, values in fits]
        center = statistics.median(points)
        spread = max(abs(p-center) for p in points)
        if max(points)-min(points) > 0.25*center:
            notes.append(f"{name} inductance rejected: more than 25% range across qualified frequencies")
            continue
        # Low frequency gives less quadrature voltage. Use the best-resolved
        # measurement as the scale anchor, include its distance to our median,
        # and retain the spread of all accepted frequencies.
        envelope = max(spread, min(abs(v[axis][0]-center) + v[axis][1] for _,v in fits))
        if envelope > 0.30*center:
            notes.append(f"{name} inductance rejected: resolution/repeatability scale exceeds 30%")
            continue
        result[f"l_{name}_h"] = center
        result[f"l_{name}_spread_h"] = envelope
    return result


def format_result(result):
    lines = list(result["diagnostics"])
    for key, spread, title, factor, unit in (
            ("rs_ohm", "rs_spread_ohm", "Rs", 1000, "mohm"),
            ("l_alpha_h", "l_alpha_spread_h", "L_alpha", 1e6, "uH"),
            ("l_beta_h", "l_beta_spread_h", "L_beta", 1e6, "uH")):
        value = result[key]
        if value is None:
            lines.append(f"{title}: no qualified estimate")
        else:
            lines.append(f"{title}: {factor*value:.1f} {unit}, repeatability/resolution scale "
                         f"{factor*result[spread]:.1f} {unit}")
    lines.append("Values use nominal R010/PGA and voltage-divider gains. The spread excludes gain calibration, "
                 "filter tolerance, cable drop and rotor-angle uncertainty. L axes are fixed to the stator.")
    return "\n".join(lines)
