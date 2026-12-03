"""Observability of the two-ADC centered current sequence, independent of a motor model."""
import binascii
import unittest

import adc_sampling_audit as audit


class FiveSampleTests(unittest.TestCase):
    def test_balanced_linear_ramps_have_zero_residual_even_with_large_slew(self):
        # U = 0.6, V = -0.2 and W = -0.4 A at the middle aperture.
        frame = (0.1, -0.1, -0.2, -0.4, 1.1)
        m = audit.current_metrics(frame)
        self.assertAlmostEqual(m.residual, 0)
        self.assertAlmostEqual(m.du, 1)
        self.assertAlmostEqual(m.dw, -0.3)
        self.assertAlmostEqual(m.u_center, 0.6)

    def test_rotating_phases_leaves_sum_and_zero_sequence_unchanged(self):
        # The middle measurements include a total bias of +0.12 A.
        phases = [(0.68, 0.19), (-0.19, -0.42), (-0.37, 0.23)]
        for rotation in range(3):
            (u, su), (v, _), (w, sw) = phases[rotation:] + phases[:rotation]
            m = audit.current_metrics((u-su, w-sw, v, w, u+su))
            self.assertAlmostEqual(m.residual, 0.12)
            self.assertAlmostEqual(m.i0, 0.04)
            for measured, other1, other2 in ((u, v, w), (v, w, u), (w, u, v)):
                self.assertAlmostEqual(measured - (-other1-other2), m.residual)

    def test_balanced_common_scale_is_unobservable(self):
        m = audit.current_metrics((1.2, -0.8, -0.4, -0.8, 1.2))
        self.assertAlmostEqual(m.residual, 0)

    def test_residual_is_not_the_clarke_feedback_error(self):
        def alpha(u, v, w):
            return (2*u-v-w)/3

        # A +0.1 A bias on all phases gives a residual, while Clarke cancels it.
        common = audit.current_metrics((0.7, -0.3, -0.1, -0.3, 0.7))
        self.assertAlmostEqual(common.residual, 0.3)
        self.assertAlmostEqual(alpha(0.7, -0.1, -0.3), alpha(0.6, -0.2, -0.4))
        # Equal and opposite U/V biases evade the residual and change the feedback.
        opposite = audit.current_metrics((0.7, -0.4, -0.3, -0.4, 0.7))
        self.assertAlmostEqual(opposite.residual, 0)
        self.assertAlmostEqual(alpha(0.7, -0.3, -0.4) - alpha(0.6, -0.2, -0.4), 0.1)

    def test_early_w_can_change_without_affecting_the_feedback(self):
        m = audit.current_metrics((0.6, 2, -0.2, -0.4, 0.6))
        self.assertAlmostEqual(m.dw, -2.4)
        self.assertAlmostEqual(m.residual, 0)

    def test_real_curvature_and_an_aperture_error_can_give_identical_readings(self):
        # Healthy U(t)=0.2+0.4*t*t at t=-1,0,1, with balanced V/W at t=0.
        # The same observations result from U=0.6 and a +0.4 A error in middle V.
        m = audit.current_metrics((0.6, -0.3, 0.1, -0.3, 0.6))
        self.assertAlmostEqual(m.residual, 0.4)

    def test_fault_frame_uses_independent_zeros_for_the_five_apertures(self):
        gains = -0.005372405517846346
        raw = (2317, 2053, 1957, 1970, 2203)
        zeros = (2036.9873046875, 2040.0439453125, 2033.560546875,
                 2039.5087890625, 2036.8525390625)
        m = audit.current_metrics(tuple((count - zero)*gains for count, zero in zip(raw, zeros)))
        self.assertAlmostEqual(m.residual, -0.4137329, places=6)
        self.assertAlmostEqual(m.du, 0.6117302, places=6)
        self.assertAlmostEqual(m.dw, 0.4430346, places=6)
        self.assertAlmostEqual(m.i0, -0.1379110, places=6)


class CaptureTests(unittest.TestCase):
    @staticmethod
    def partial_capture():
        def packet(layout, *values):
            body = layout.pack(*values)
            return (body + binascii.crc_hqx(body, 0xffff).to_bytes(2, "little")).hex()

        packets = {
            "AHD": packet(audit.HEADER, b"ADH1", 1, 12, 33, 32, 1, 1, 16, 0,
                          1000000, 100, 200, 400, 80, 5, 0, 2),
            "AZR": packet(audit.CALIBRATION, b"ADZ1", *([2048]*5), *([0.001]*3)),
            "A000": packet(audit.FRAME, b"ADR1", 0, 255, 0, 0, 2400, 100, 5000,
                           2049, 2048, 2047, 2048, 2049, 0, 0, 0, 80),
            "A001": packet(audit.FRAME, b"ADR1", 1, 0, 0, 25, 2400, 200, 45000,
                           2058, 2058, 2028, 2058, 2058, 80, 100, 0, 80),
        }
        return dict(format=audit.FORMAT, status=dict(sweep=3, app=5, flags=4, fault=1, progress=0),
                    packets=packets)

    def test_aborted_sweep_keeps_baseline_separate_from_driven_frames(self):
        report = audit.analyze(self.partial_capture())
        self.assertIn("1 bridge off, 1 driven", report)
        self.assertIn("early_u: n=1, median=+1.00", report)
        self.assertIn("DC / settling / [0,2) us: n=1", report)

    def test_inconsistent_and_damaged_transfers_are_rejected(self):
        for failure in ("crc", "missing", "running", "incomplete", "progress"):
            with self.subTest(failure=failure):
                capture = self.partial_capture()
                if failure == "crc":
                    frame = bytearray.fromhex(capture["packets"]["A001"])
                    frame[20] ^= 1
                    capture["packets"]["A001"] = frame.hex()
                elif failure == "missing":
                    del capture["packets"]["A001"]
                elif failure == "running":
                    capture["status"]["flags"] |= 2
                elif failure == "incomplete":
                    capture["status"].update(sweep=2, app=2, fault=0, progress=1)
                else:
                    capture["status"]["progress"] = 1/33
                with self.assertRaises(ValueError):
                    audit.analyze(capture)

    def test_compare_geometry_wrap_and_non_switching_legs(self):
        def spacing(ccr, center, crest=False):
            return audit.edge_clearance_us(ccr, timer_hz=1000000, arr=100,
                                           center_ticks=center, rank_ticks=5, crest=crest)

        self.assertEqual(spacing((0, 100, 20), 185), 0)
        self.assertEqual(spacing((20, 0, 100), 89, True), 4)
        self.assertEqual(spacing((20, 0, 100), 289, True), 4)
        self.assertIsNone(spacing((0, 100, 0), 85))


if __name__ == '__main__':
    unittest.main()
