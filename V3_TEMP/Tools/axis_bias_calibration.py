"""Offline calibration of a fixed stator tensor from known M3508 AXC1 poses."""

import argparse
import cmath
import hashlib
import json
import math
from pathlib import Path
from statistics import median

import m3508_axis_probe as probe
from winding_fit import InvalidMeasurement


MODEL_FORMAT = "AXC1-fixed-stator-tensor-v1"
SHAFT_RATIO = {"electrical": 1, "rotor": 7, "output": 7*3591/187}
CURRENT_METHODS = ("centered", "simultaneous")


def wrap(deg):
    return (deg+90) % 180-90


def read_capture(run, *, current_method="centered"):
    """Keep the 4 x 2 x 2 axes/halves/grids; no labels are read here."""
    if (run.get("format") != probe.FORMAT or probe.completed_stages(run["status"]) != 8
            or run["status"]["sweep"] != 2 or run.get("sweep_error")):
        raise ValueError("requires a completed, bridge-off AXC1 capture")
    names = ["CAP", *(f"M{i:02d}" for i in range(32))]
    if set(run["packets"]) != set(names):
        raise ValueError("missing or extra AXC1 packets")
    raw = [bytes.fromhex(run["packets"][key]) for key in names]
    profile, *points = [probe.decode(key, data) for key, data in zip(names, raw)]
    if current_method not in CURRENT_METHODS:
        raise ValueError(f"unsupported current reconstruction {current_method!r}")
    if current_method == "simultaneous":
        if "aperture_packets" not in run:
            raise ValueError("simultaneous current reconstruction requires original AXC1 R/C aperture packets")
        aperture = run["aperture_packets"]
        _, points = probe.diagnostics.reconstruct(aperture, points, probe.AXES, profile.hz)
        # Legacy centered hashes cover CAP and M00..M31. A simultaneous
        # reconstruction also depends on the aperture data and its calibration.
        raw.extend(bytes.fromhex(aperture[name]) for name in sorted(aperture))
    rows, rejected = [], []
    for pair in range(4):
        a, b = sorted((pair*2, pair*2+1), key=probe.AXES.__getitem__)
        for k in range(4):
            try:
                row = probe.point_matrix(points[4*a+k], points[4*b+k], profile)
            except InvalidMeasurement as error:
                rejected.append(dict(pair=pair+1, half=k//2, grid=k%2, reason=str(error)))
            else:
                rows.append(dict(pair=pair+1, half=k//2, grid=k%2, shape=row["shape"],
                                 scale=2*(row["code_l"]+row["reciprocity_l"])))
    pairs = {}
    for pair in range(1, 5):
        subset = [r["shape"] for r in rows if r["pair"] == pair]
        if subset:
            pairs[pair] = complex(median(z.real for z in subset), median(z.imag for z in subset))
    center = sum(pairs.values())/len(pairs) if pairs else 0j
    return dict(profile=raw[0].hex(), digest=hashlib.sha256(b"".join(raw)).hexdigest(),
                rows=rows, rejected=rejected, center=center, pairs=pairs,
                spread=max((abs(r["shape"]-center) for r in rows), default=0),
                code=max((r["scale"] for r in rows), default=0))


def vector(z):
    return [z.real, z.imag]


def angle_of(z):
    return math.degrees(cmath.phase(z))


def engineering_scale(radius, magnitude):
    if magnitude <= radius:
        return None
    return .5*math.degrees(math.asin(radius/magnitude))


def training_coverage(captures):
    for c in captures:
        for pair in range(1,5):
            rows = [r for r in c["rows"] if r["pair"] == pair]
            if len({r["half"] for r in rows}) < 2 or len({r["grid"] for r in rows}) < 2:
                raise ValueError("training requires both halves and both aperture grids in every AB/BA pair")


def fit_calibration(training, angle_tolerance_deg=None, *, current_method="centered"):
    """Fit S = B + R exp(j2(theta-theta0)); supplied angles are electrical.

    Optional tolerance bounds each supplied *relative* angle from the first
    training pose, in electrical degrees. None records unknown label accuracy.
    """
    if len(training) < 2:
        raise ValueError("at least two different known poses are required")
    if angle_tolerance_deg is not None and not (0 <= angle_tolerance_deg <= 90):
        raise ValueError("relative electrical angle tolerance must be between 0 and 90 degrees")
    captures = [read_capture(run, current_method=current_method) for run, _ in training]
    angles = [float(theta) for _, theta in training]
    if not all(map(math.isfinite, angles)):
        raise ValueError("nonfinite training angle")
    if len({c["digest"] for c in captures}) != len(captures):
        raise ValueError("duplicate raw capture in training poses")
    if any(c["profile"] != captures[0]["profile"] for c in captures):
        raise ValueError("calibration requires identical AXC1 profiles")
    training_coverage(captures)
    angles = [wrap(theta-angles[0]) for theta in angles]
    x = [cmath.exp(2j*math.radians(theta)) for theta in angles]
    n = len(x)
    xmean = sum(x)/n
    design = sum(abs(v-xmean)**2 for v in x)
    if design/n <= 1e-8:
        raise ValueError("training poses are indistinguishable modulo 180 electrical degrees")
    rw = [(v-xmean).conjugate()/design for v in x]
    bw = [1/n-xmean*w for w in rw]
    shapes = [c["center"] for c in captures]
    rotor = sum(w*s for w, s in zip(rw, shapes))
    bias = sum(w*s for w, s in zip(bw, shapes))
    residual = max(abs(s-bias-rotor*v) for s, v in zip(shapes, x))
    # Input disks include worst observed window disagreement plus the
    # one-code/I,V+reciprocity scale. They are sensitivity scales, not a CI.
    radius = [c["code"]+c["spread"]+residual for c in captures]
    rb = sum(abs(w)*d for w, d in zip(rw, radius))
    bb = sum(abs(w)*d for w, d in zip(bw, radius))
    # The coordinates are relative to the first pose. Rotating an e^(j2θ)
    # input by at most e electrical degrees moves it by 2 sin(e) in this plane.
    # Include that input error in both regression coefficients. For unknown
    # tolerance or an unbounded design, leave total sensitivity unqualified.
    total_b = total_r = None
    if angle_tolerance_deg is not None:
        dx = [0.]+[2*math.sin(math.radians(angle_tolerance_deg))]*(n-1)
        rotor_fraction = sum(abs(w)*e for w,e in zip(rw, dx))
        if rotor_fraction < 1:
            upper_rotor = (abs(rotor)+rb)/(1-rotor_fraction)
            total_r = rb+upper_rotor*rotor_fraction
            total_b = bb+upper_rotor*sum(abs(w)*e for w,e in zip(bw, dx))
    return dict(format=MODEL_FORMAT, method="known_relative_angles", current_method=current_method,
                profile_cap_hex=captures[0]["profile"],
                fixed_shape_h=vector(bias), reference_rotor_shape_h=vector(rotor),
                fixed_traceless_tensor_h=[[bias.real/2, bias.imag/2],
                                          [bias.imag/2, -bias.real/2]],
                training_relative_electrical_deg=angles,
                training_sha256=[c["digest"] for c in captures],
                training_valid_windows=[len(c["rows"]) for c in captures],
                training_raw_line_deg=[probe.fitted_line(c["center"], 1e-5) for c in captures],
                training_pose_count=n, independent_validation_pose_count=0,
                fit_residual_shape_h=residual, design_variance=design/n,
                relative_reference_tolerance_deg=angle_tolerance_deg,
                fixed_adc_repeat_scale_h=bb, reference_adc_repeat_scale_h=rb,
                fixed_total_scale_h=total_b, reference_total_scale_h=total_r)


def circle_solve(columns, rhs):
    """Least squares with a two-column real design, on normalized coordinates."""
    xx = sum(c.real**2 for c in columns)
    yy = sum(c.imag**2 for c in columns)
    xy = sum(c.real*c.imag for c in columns)
    det = xx*yy-xy**2
    hi = (xx+yy+math.hypot(xx-yy, 2*xy))/2
    if hi <= 0 or det <= (hi/8)**2:
        raise ValueError("circle-center geometry is collinear or poorly conditioned")
    weights = [complex(yy*c.real-xy*c.imag, xx*c.imag-xy*c.real)/det for c in columns]
    return sum(w*y for w,y in zip(weights, rhs)), weights, hi/math.sqrt(det)


def circle_geometry(shapes):
    n = len(shapes)
    origin = sum(shapes)/n
    size = max(abs(s-origin) for s in shapes)
    if size <= 1e-14:
        raise ValueError("circle calibration has no resolvable pose displacement")
    ys = [(s-origin)/size for s in shapes]
    # Intercept accounts for the unknown radius. Start with an algebraic
    # fit then minimize actual radial residuals with a centered Jacobian.
    q = [abs(y)**2 for y in ys]
    mean_q = sum(q)/n
    center = circle_solve(ys, [(v-mean_q)/2 for v in q])[0]
    for _ in range(24):
        lengths = [abs(y-center) for y in ys]
        if min(lengths) < 1e-8:
            raise ValueError("circle center coincides with a training pose")
        radius = sum(lengths)/n
        normals = [(y-center)/d for y,d in zip(ys,lengths)]
        mean_normal = sum(normals)/n
        residuals = [d-radius for d in lengths]
        step, weights, cond = circle_solve([u-mean_normal for u in normals], residuals)
        if abs(step) <= 1e-10:
            break
        # Backtrack for noisy arcs. Radius is optimized again at each step.
        cost = sum(e*e for e in residuals)
        for _ in range(12):
            trial = [abs(y-(center+step)) for y in ys]
            m = sum(trial)/n
            if sum((d-m)**2 for d in trial) < cost:
                break
            step *= .5
        else:
            if abs(step) < 1e-8:
                break
            raise ValueError("circle fit did not converge")
        center += step
    else:
        raise ValueError("circle fit did not converge")
    phases = sorted(angle_of(u) % 360 for u in normals)
    gap = max(b-a for a,b in zip(phases, phases[1:]+[phases[0]+360]))
    if gap > 240+1e-6:
        raise ValueError("training positions cover less than 120 degrees of the doubled-angle circle")
    residual = max(map(abs, residuals))/radius
    if residual > .35:
        raise ValueError("training poses disagree with a constant rotor contrast circle")
    return dict(b=origin+size*center, r=size*radius, residual=size*max(map(abs,residuals)),
                weights=weights, condition=cond, largest_gap=gap)


def fit_circle_calibration(runs, *, current_method="centered"):
    """Fit a stator-fixed center using unlabeled poses. First capture sets zero."""
    if len(runs) < 3:
        raise ValueError("circle mode needs at least three independent, well-separated poses")
    cs = [read_capture(run, current_method=current_method) for run in runs]
    if len({c["digest"] for c in cs}) != len(cs):
        raise ValueError("duplicate capture in circle calibration")
    if len({c["profile"] for c in cs}) != 1:
        raise ValueError("circle captures must use the same AXC1 profile")
    training_coverage(cs)
    geom = circle_geometry([c["center"] for c in cs])
    b = geom["b"]
    rotor0 = cs[0]["center"]-b
    # Separate fits for each AB/BA pair show whether the same circle remains
    # identifiable. If a pair has inadequate coverage the training set fails.
    pair_centers = [circle_geometry([c["pairs"][i] for c in cs])["b"] for i in range(1,5)]
    pair_spread = max(abs(v-b) for v in pair_centers)
    source_scale = [c["code"]+c["spread"]+geom["residual"] for c in cs]
    bias_scale = pair_spread+sum(abs(w)*s for w,s in zip(geom["weights"], source_scale))
    ref_scale = bias_scale+source_scale[0]
    return dict(format=MODEL_FORMAT, method="unlabeled_circle", current_method=current_method,
                profile_cap_hex=cs[0]["profile"],
                fixed_shape_h=vector(b), reference_rotor_shape_h=vector(rotor0),
                fixed_traceless_tensor_h=[[b.real/2,b.imag/2],[b.imag/2,-b.real/2]],
                training_relative_electrical_deg=[], training_sha256=[c["digest"] for c in cs],
                training_valid_windows=[len(c["rows"]) for c in cs],
                training_raw_line_deg=[probe.fitted_line(c["center"],1e-5) for c in cs],
                training_pose_count=len(cs), independent_validation_pose_count=0,
                circle_radius_h=geom["r"], circle_condition=geom["condition"],
                largest_doubled_angle_gap_deg=geom["largest_gap"],
                fit_residual_shape_h=geom["residual"], pair_center_spread_h=pair_spread,
                fixed_adc_repeat_scale_h=bias_scale, reference_adc_repeat_scale_h=ref_scale,
                fixed_total_scale_h=bias_scale, reference_total_scale_h=ref_scale)


def apply_calibration(model, run):
    """Infer an unknown *relative* axis line. No known/test angle argument."""
    if model.get("format") != MODEL_FORMAT:
        raise ValueError("unsupported stator calibration")
    current_method = model.get("current_method", "centered")
    c = read_capture(run, current_method=current_method)
    if c["profile"] != model["profile_cap_hex"]:
        raise ValueError("capture and calibration used different AXC1 profiles")
    b, r = complex(*model["fixed_shape_h"]), complex(*model["reference_rotor_shape_h"])
    if not all(map(math.isfinite, (b.real,b.imag,r.real,r.imag))):
        raise ValueError("nonfinite calibration coefficients")
    rotor = c["center"]-b
    def relative(s):
        if abs(s-b) <= 1e-14 or abs(r) <= 1e-14:
            return None
        deg = (.5*angle_of((s-b)/r)) % 180
        return 0.0 if deg == 180 else deg

    windows = [dict(pair=row["pair"], half=row["half"], grid=row["grid"],
                    relative_deg=relative(row["shape"])) for row in c["rows"]]
    angles = {(w["pair"], w["half"], w["grid"]):w["relative_deg"] for w in windows}
    pairs = [relative(c["pairs"][i]) if i in c["pairs"] else None for i in range(1,5)]
    def axis_spread(grid):
        if grid:
            keys = [((i,k,0),(i,k,1)) for i in range(1,5) for k in range(2)]
        else:
            keys = [((i,0,k),(i,1,k)) for i in range(1,5) for k in range(2)]
        return probe.maximum_line_difference((angles.get(a), angles.get(b)) for a,b in keys)

    observed = c["code"]+c["spread"]+model["fit_residual_shape_h"]
    def angle_scale(bias_scale, ref_scale):
        if bias_scale is None or ref_scale is None:
            return None
        a = engineering_scale(observed+bias_scale, abs(rotor))
        z = engineering_scale(ref_scale, abs(r))
        return min(90., a+z) if a is not None and z is not None else None

    scale = angle_scale(model["fixed_total_scale_h"], model["reference_total_scale_h"])
    candidate = relative(c["center"]) if c["pairs"] else None
    return dict(current_method=current_method, capture_sha256=c["digest"],
                relative_candidate_deg=candidate,
                relative_angle_deg=candidate if scale is not None and scale < 90 and len(windows)==16 else None,
                raw_line_deg=probe.fitted_line(c["center"], 1e-5),
                corrected_stator_line_deg=probe.fitted_line(rotor, 1e-5) if c["pairs"] else None,
                raw_pair_lines_deg=[probe.fitted_line(c["pairs"][i], 1e-5) if i in c["pairs"] else None
                                    for i in range(1,5)],
                pair_relative_deg=pairs, windows=windows, rejected_windows=c["rejected"],
                max_pair_disagreement_deg=probe.maximum_line_difference(probe.all_pairs(pairs)),
                max_grid_disagreement_deg=axis_spread(True), max_half_disagreement_deg=axis_spread(False),
                adc_repeat_angle_scale_deg=angle_scale(model["fixed_adc_repeat_scale_h"],
                                                       model["reference_adc_repeat_scale_h"]),
                total_angle_scale_deg=scale, sensing_shape_scale_h=c["code"],
                observed_window_spread_h=c["spread"], corrected_contrast_h=abs(rotor),
                reference_contrast_h=abs(r), on_training_capture=c["digest"] in model["training_sha256"])


def validate_holdout(model, run, reference_electrical_deg):
    """Score a frozen model at a novel, independently measured relative pose."""
    result = apply_calibration(model, run)
    if not math.isfinite(reference_electrical_deg):
        raise ValueError("nonfinite held-out relative angle")
    if result["on_training_capture"]:
        raise ValueError("validation requires an acquisition outside the training set")
    training_positions = model["training_relative_electrical_deg"]
    tolerance = max(1e-5, model.get("relative_reference_tolerance_deg") or 0.)
    repeated = any(abs(wrap(reference_electrical_deg-t)) <= tolerance for t in training_positions)
    if model["method"] == "unlabeled_circle":
        repeated = abs(wrap(reference_electrical_deg)) < 1e-5
    candidate = result["relative_candidate_deg"]
    return dict(kind="repeatability_only" if repeated else "held_out_capture",
                training_pose_novelty_known=bool(training_positions), prediction=result,
                reference_deg=reference_electrical_deg % 180,
                candidate_error_deg=wrap(candidate-reference_electrical_deg) if candidate is not None else None)


def validate_pair(model, a, b, reference_delta_e_deg, first_reference_e_deg=None):
    """Blindly predict delta on two withheld captures, then compare with their reference."""
    if (not math.isfinite(reference_delta_e_deg) or
            first_reference_e_deg is not None and not math.isfinite(first_reference_e_deg)):
        raise ValueError("requires finite reference angles")
    first, second = apply_calibration(model,a), apply_calibration(model,b)
    if first["capture_sha256"] == second["capture_sha256"]:
        raise ValueError("requires two distinct capture packets")
    if first["on_training_capture"] or second["on_training_capture"]:
        raise ValueError("both captures in a validation pair must be outside training")
    def difference(x,y):
        return wrap(y-x) if x is not None and y is not None else None
    delta = difference(first["relative_candidate_deg"], second["relative_candidate_deg"])
    # Reference phase cancels in a delta. Keep a conservative common center
    # scale for each end, without asserting independent standard errors.
    scales = [engineering_scale(p["sensing_shape_scale_h"]+p["observed_window_spread_h"]+
                                model["fit_residual_shape_h"]+model["fixed_total_scale_h"],
                                p["corrected_contrast_h"]) for p in (first,second)
              if model["fixed_total_scale_h"] is not None]
    scale = min(90.,sum(scales)) if len(scales)==2 and None not in scales else None
    # Two fresh packets alone cannot prove their physical positions were
    # absent during training. If labeled training used these very positions,
    # a refit at those positions tests repeatability, not angular prediction.
    positions = model["training_relative_electrical_deg"]
    overlap = "unknown"
    kind = "held_out_pair" if model["method"] == "unlabeled_circle" else "held_out_captures_only"
    if positions and first_reference_e_deg is not None:
        tol = max(1e-5, model.get("relative_reference_tolerance_deg") or 0.)
        hits = [any(abs(wrap(angle-p)) <= tol for p in positions)
                for angle in (first_reference_e_deg, first_reference_e_deg+reference_delta_e_deg)]
        overlap = ("both" if all(hits) else "one" if any(hits) else "neither")
        kind = "repeatability_only" if all(hits) else "held_out_pair"
    if abs(wrap(reference_delta_e_deg))<1e-5:
        kind = "repeatability_only"
    return dict(kind=kind, captures_held_out=True, training_position_overlap=overlap,
                reference_delta_deg=wrap(reference_delta_e_deg), relative_candidate_delta_deg=delta,
                candidate_error_deg=wrap(delta-reference_delta_e_deg) if delta is not None else None,
                raw_delta_deg=difference(first["raw_line_deg"], second["raw_line_deg"]),
                pair_delta_deg=[difference(x,y) for x,y in zip(first["pair_relative_deg"], second["pair_relative_deg"])],
                delta_angle_scale_deg=scale, first=first, second=second)


def load(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    actions = cli.add_subparsers(dest="action", required=True)
    fit = actions.add_parser("fit", help="write a new calibration JSON from labeled training poses")
    fit.add_argument("--pose", nargs=2, metavar=("CAPTURE","ANGLE"), action="append", required=True)
    fit.add_argument("--output", type=Path, required=True)
    fit.add_argument("--angle-tolerance", type=float, help="relative angle tolerance in the selected shaft frame")
    circle = actions.add_parser("circle", help="fit a center from well-separated positions without angle labels")
    circle.add_argument("captures", type=Path, nargs="+")
    circle.add_argument("--output", type=Path, required=True)
    for p in (fit, circle):
        p.add_argument("--current-method", choices=CURRENT_METHODS, default="centered")
    infer = actions.add_parser("infer", help="infer angle without a position label")
    check = actions.add_parser("validate", help="score a new held-out relative position")
    compare = actions.add_parser("compare", help="score a measured delta on two withheld captures")
    compare.add_argument("model", type=Path)
    compare.add_argument("first", type=Path)
    compare.add_argument("second", type=Path)
    compare.add_argument("relative_angle", type=float)
    compare.add_argument("--first-angle", type=float, help="independent first pose relative to calibration zero")
    for p in (infer, check):
        p.add_argument("model", type=Path)
        p.add_argument("capture", type=Path)
    check.add_argument("relative_angle", type=float, help="independent reference relative to the first fit pose")
    for p in (fit, check, compare):
        p.add_argument("--shaft", choices=SHAFT_RATIO, default="electrical")
        p.add_argument("--direction", type=int, choices=(-1,1), default=1,
                       help="sign taking positive reference movement into stator electrical coordinates")
    args = cli.parse_args()
    if args.action == "fit":
        gain = SHAFT_RATIO[args.shaft]*args.direction
        result = fit_calibration([(load(path), float(angle)*gain) for path, angle in args.pose],
                                 None if args.angle_tolerance is None else args.angle_tolerance*abs(gain),
                                 current_method=args.current_method)
    elif args.action == "circle":
        result = fit_circle_calibration([load(p) for p in args.captures], current_method=args.current_method)
    elif args.action == "infer":
        result = apply_calibration(load(args.model), load(args.capture))
    elif args.action == "compare":
        result = validate_pair(load(args.model), load(args.first), load(args.second),
                               args.relative_angle*args.direction*SHAFT_RATIO[args.shaft],
                               None if args.first_angle is None else args.first_angle*args.direction*SHAFT_RATIO[args.shaft])
    else:
        result = validate_holdout(load(args.model), load(args.capture),
                                  args.relative_angle*args.direction*SHAFT_RATIO[args.shaft])
    if args.action in ("fit","circle"):
        with args.output.open("x", encoding="utf-8") as out:
            json.dump(result, out, indent=2, allow_nan=False)
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    try:
        main()
    except (OSError, KeyError, TypeError, ValueError) as error:
        raise SystemExit(str(error))
