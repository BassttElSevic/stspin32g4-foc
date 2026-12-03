"""Replay a stator-fixed tensor plus a rotating tensor through real AXC1 packets."""
import cmath
import json
import math
import unittest

import axis_bias_calibration as cal
from test_m3508_axis_probe import DRIVES, F, ILSB, capture, packet
from test_axis_differential import parts, phase_currents


BIAS = complex(12e-6, -8e-6)
ROTOR = -25e-6*cmath.exp(2j*math.radians(31))


def sample(relative_angle, amplitude_factor=1, *, cycles=35):
    # Convert sum of physical symmetric tensors to the fixture's low/high
    # eigenvalues and principal axis, independently of the calibration code.
    shape = BIAS+ROTOR*cmath.exp(2j*math.radians(relative_angle))
    orientation = 90+.5*math.degrees(cmath.phase(shape))
    lmin = 48e-6-abs(shape)/2
    lmax = 48e-6+abs(shape)/2
    return capture(angles=(orientation,)*4, inductances=(lmin,lmax),
                   weak=amplitude_factor, cycles=cycles, drive_v=.18)


def with_apertures(angle, early_w_offset=0.):
    run = sample(angle)
    clock,ticks = 170000000,259
    e = cmath.exp(1j*math.tau*F*ticks/clock)
    ap = run["aperture_packets"] = {
        "C32":packet("<4s4B2I8f",b"AXD1",1,5,3,0,clock,ticks,*([2048]*5),*([ILSB]*3))}
    for i in range(32):
        key = f"M{i:02d}"
        point = cal.probe.decode(key,bytes.fromhex(run["packets"][key]))
        header = (i//4,DRIVES[i//4],i//2%2,i%2,256)
        u,v,w = phase_currents(*point.current)
        # Only the new method uses W at the early aperture.
        u1 = u/e
        w1 = w/e+(early_w_offset if i==0 else 0.)
        ranks = [(s/ILSB) for s in (u1,w1,v,w,2*u-u1,0j)]
        ap[f"R{i:02d}"] = packet("<4s4BH12f",b"AXI1",*header,*parts(ranks))
        ap[f"C{i:02d}"] = packet("<4s4BH6f",b"AXV1",*header,*parts(phase_currents(*point.voltage)))
    return run


class TensorCalibrationTest(unittest.TestCase):
    def test_simultaneous_models_require_raw_apertures_and_freeze_method(self):
        training = [with_apertures(a) for a in (0,60,120)]
        for model in (cal.fit_circle_calibration(training,current_method="simultaneous"),
                      cal.fit_calibration(list(zip(training,(0,60,120))),current_method="simultaneous")):
            self.assertEqual(model["current_method"],"simultaneous")
            fresh = with_apertures(41)
            fit = cal.apply_calibration(model,fresh)
            self.assertEqual(fit["current_method"],"simultaneous")
            self.assertAlmostEqual(fit["relative_candidate_deg"],41,places=4)
            self.assertEqual(fit["capture_sha256"],cal.read_capture(fresh,current_method="simultaneous")["digest"])
            with self.assertRaisesRegex(ValueError, "requires original"):
                cal.apply_calibration(model,sample(41))
            with self.assertRaisesRegex(ValueError, "requires original"):
                cal.validate_pair(model, fresh, sample(81),40)
        mixed = [training[0],sample(60),training[2]]
        with self.assertRaisesRegex(ValueError, "requires original"):
            cal.fit_circle_calibration(mixed,current_method="simultaneous")
        with self.assertRaisesRegex(ValueError, "requires original"):
            cal.fit_calibration(list(zip(mixed,(0,60,120))),current_method="simultaneous")

    def test_old_model_default_and_method_specific_capture_identity(self):
        training = [with_apertures(a) for a in (0,60,120)]
        model = cal.fit_circle_calibration(training)
        self.assertEqual(model.pop("current_method"),"centered")
        a,b = with_apertures(26),with_apertures(26,.012)
        self.assertEqual(a["packets"],b["packets"])
        self.assertNotEqual(a["aperture_packets"]["R00"],b["aperture_packets"]["R00"])
        self.assertEqual(cal.apply_calibration(model,a),cal.apply_calibration(model,b))
        self.assertEqual(cal.apply_calibration(model,a),cal.apply_calibration(model,sample(26)))
        with self.assertRaisesRegex(ValueError, "distinct"):
            cal.validate_pair(model,a,b,0)
        new = cal.fit_circle_calibration(training,current_method="simultaneous")
        aa,bb = (cal.read_capture(r,current_method="simultaneous") for r in (a,b))
        self.assertNotEqual(aa["digest"],bb["digest"])
        self.assertNotEqual(aa["rows"][0]["shape"],bb["rows"][0]["shape"])
        self.assertEqual(cal.validate_pair(new,a,b,0)["kind"], "repeatability_only")
        with self.assertRaisesRegex(ValueError, "unsupported current"):
            cal.apply_calibration(dict(new,current_method="unknown"),a)

    def test_label_free_circle_and_blind_held_out_delta(self):
        training = [sample(a) for a in (0,42,87,132)]
        model = json.loads(json.dumps(cal.fit_circle_calibration(training), allow_nan=False))
        self.assertAlmostEqual(abs(complex(*model["fixed_shape_h"])-BIAS), 0, places=10)
        self.assertEqual(model["training_relative_electrical_deg"], [])
        test_a, test_b = sample(154), sample(15)
        independent = cal.validate_pair(model, test_a, test_b, 41)
        self.assertEqual(independent["kind"], "held_out_pair")
        self.assertLess(abs(independent["candidate_error_deg"]), 1e-4)
        self.assertGreater(abs(independent["raw_delta_deg"]-41), 2)
        for delta in independent["pair_delta_deg"]:
            self.assertAlmostEqual(delta, 41, places=4)
        false_label = cal.validate_pair(model, test_a, test_b, -12)
        self.assertEqual(false_label["relative_candidate_delta_deg"], independent["relative_candidate_delta_deg"])
        self.assertEqual(false_label["first"], independent["first"])
        self.assertAlmostEqual(false_label["candidate_error_deg"], 53, places=4)
        with self.assertRaisesRegex(ValueError, "outside training"):
            cal.validate_pair(model, training[0], test_a, 154)
        with self.assertRaisesRegex(ValueError, "distinct"):
            cal.validate_pair(model, test_a, test_a, 0)

    def test_three_blind_positions_and_bad_geometry(self):
        m = cal.fit_circle_calibration([sample(a) for a in (0,60,120)])
        pos = cal.apply_calibration(m, sample(42))
        self.assertAlmostEqual(pos["relative_candidate_deg"], 42, places=4)
        self.assertEqual(len(pos["windows"]), 16)
        self.assertLess(pos["max_grid_disagreement_deg"], 1e-4)
        self.assertLess(pos["max_half_disagreement_deg"], 1e-4)
        self.assertIsNone(pos["total_angle_scale_deg"])
        self.assertIsNone(pos["relative_angle_deg"])
        for angles in ((0,2,5), (0,90), (0,0,90,90)):
            with self.subTest(angles=angles), self.assertRaises(ValueError):
                cal.fit_circle_calibration([sample(a) for a in angles])

    def test_known_two_point_calibration_is_training_only(self):
        training = [sample(0), sample(90)]
        m = cal.fit_calibration(list(zip(training,(10,100))))
        self.assertEqual(m["independent_validation_pose_count"], 0)
        for run in training:
            with self.assertRaisesRegex(ValueError, "outside the training set"):
                cal.validate_holdout(m,run,0)
        trained = cal.apply_calibration(m,training[1])
        self.assertTrue(trained["on_training_capture"])
        self.assertIsNone(trained["total_angle_scale_deg"])
        unseen = sample(35)
        pred = cal.validate_holdout(m,unseen,35)
        self.assertAlmostEqual(pred["prediction"]["relative_candidate_deg"],35,places=4)
        self.assertEqual(pred["kind"],"held_out_capture")
        repeated = cal.validate_holdout(m, sample(90,.99),90)
        self.assertEqual(repeated["kind"],"repeatability_only")
        pair = cal.validate_pair(m, sample(0,.99), sample(90,.99), 90, first_reference_e_deg=0)
        self.assertEqual(pair["kind"],"repeatability_only")
        self.assertEqual(pair["training_position_overlap"],"both")

    def test_missing_one_window_is_tracked_without_dropping_a_pose(self):
        good = [sample(a) for a in (5,65,125)]
        # Retain the wire identity and CRC but use a very weak physically
        # consistent excitation in just one grid of one acquisition.
        weak = sample(5, .002)
        for key in ("M00","M04"):
            good[0]["packets"][key] = weak["packets"][key]
        model = cal.fit_circle_calibration(good)
        self.assertEqual(model["training_valid_windows"],[15,16,16])
        result = cal.apply_calibration(model,good[0])
        self.assertEqual(len(result["rejected_windows"]),1)
        self.assertEqual(len(result["windows"]),15)

    def test_reject_wrong_profile_and_equivalent_labels(self):
        m = cal.fit_calibration([(sample(0),0),(sample(49),49)], .1)
        with self.assertRaisesRegex(ValueError, "different AXC1 profiles"):
            cal.apply_calibration(m,sample(8,cycles=21))
        with self.assertRaisesRegex(ValueError, "indistinguishable"):
            cal.fit_calibration([(sample(0),0),(sample(49),180)], 1)
        with self.assertRaisesRegex(ValueError, "duplicate"):
            cal.fit_calibration([(sample(0),0),(sample(0),90)])


if __name__ == "__main__":
    unittest.main()
