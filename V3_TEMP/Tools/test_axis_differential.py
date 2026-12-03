"""Simultaneous U-W / V-W cancellation and end-to-end AXC1 replay."""
import cmath
import math
import unittest

import m3508_axis_probe as probe
from test_m3508_axis_probe import DRIVES, F, capture, packet


def phase_currents(a, b):
    return a, (-a+math.sqrt(3)*b)/2, (-a-math.sqrt(3)*b)/2


def parts(zs):
    return [v for z in zs for v in (z.real, z.imag)]


def contaminated_capture():
    run = capture()
    tick_hz, ticks = 170000000, 259
    e = cmath.exp(1j*math.tau*F*ticks/tick_hz)
    gains = (-.00532, -.00540, -.00535)
    zeros = (2018.25,2031.5,2050.25,2040.0,2010.5)
    aperture = run["aperture_packets"] = {
        "C32": packet("<4s4B2I8f", b"AXD1", 1, 5, 3, 0, tick_hz, ticks, *zeros, *gains)}
    for i in range(32):
        key = f"M{i:02d}"
        old = probe.decode(key,bytes.fromhex(run["packets"][key]))
        header = (i//4, DRIVES[i//4], i//2%2, i%2, 256)
        u, v, w = phase_currents(*old.current)
        # Different noise at each rank, common to the two channels sharing it.
        early = .025*cmath.exp(1j*(.7*i+1))
        center = .020*cmath.exp(1j*(1.2*i+2))
        late = .018*cmath.exp(-1j*(.8*i+.4))
        measured = (u/e+early, w/e+early, v+center, w+center, u*e+late)
        f1 = .003+.002j
        raw = [s/gains[phase]-(2048-z)*f1 for s,z,phase in zip(measured,zeros,(0,2,1,2,0))]
        aperture[f"R{i:02d}"] = packet("<4s4BH12f",b"AXI1",*header,*parts(raw+[f1]))
        aperture[f"C{i:02d}"] = packet("<4s4BH6f",b"AXV1",*header,*parts(phase_currents(*old.voltage)))
        # Firmware centered-current result, independently derived from ranks.
        u1,w1,v2,w2,u3 = measured
        fw = ((u1+u3-v2-w2)/3, (v2-w2)/math.sqrt(3))
        run["packets"][key] = packet("<4s4BH8f",b"AXP1",*header,*parts((*fw,*old.voltage)))
    return run


class DifferentialCurrentTest(unittest.TestCase):
    def test_phasor_pair_rank_alignment_and_common_mode_cancellation(self):
        e = cmath.exp(.21j)
        a,b = .31-.04j, -.12+.08j
        u,v,w = phase_currents(a,b)
        before, now = .43+.32j, -.06+.41j
        amps = probe.diagnostics.simultaneous_current(u/e+before,w/e+before,v+now,w+now,e)
        self.assertAlmostEqual(abs(amps[0]-a),0)
        self.assertAlmostEqual(abs(amps[1]-b),0)

    def test_real_decoder_keeps_old_fit_and_recovers_injected_line(self):
        run = contaminated_capture()
        result = probe.analyze(run)
        differential = result["simultaneous_current_fit"]
        self.assertAlmostEqual(differential["fitted_line_deg"],24,places=4)
        self.assertLess(differential["max_grid_disagreement_deg"],1e-4)
        self.assertGreater(result["max_grid_disagreement_deg"],1.)
        self.assertEqual(differential["estimates"],16)
        self.assertGreater(result["apertures"]["median_simultaneous_alpha_change_a"],.001)
        self.assertGreater(result["apertures"]["median_early_uw_center_vw_kcl_a"],.01)
        self.assertLess(result["apertures"]["max_current_replay_error_a"],1e-6)
        run.pop("aperture_packets")
        old = probe.analyze(run)
        self.assertNotIn("simultaneous_current_fit",old)
        self.assertEqual(old,{k:v for k,v in result.items() if k not in ("apertures","simultaneous_current_fit")})

    def test_error_and_partial_acquisitions_remain_unqualified(self):
        run = contaminated_capture()
        run["sweep_error"] = "lost final status"
        alt = probe.analyze(run)["simultaneous_current_fit"]
        self.assertIsNone(alt["angle_deg"])
        self.assertIn("lost final status",alt["reasons"])
        run["status"].update(sweep=3,progress=.25)
        del run["sweep_error"]
        for i in range(8,32):
            del run["packets"][f"M{i:02d}"]
            for prefix in "RC":
                del run["aperture_packets"][f"{prefix}{i:02d}"]
        alt = probe.analyze(run)["simultaneous_current_fit"]
        self.assertEqual(alt["estimates"],4)
        self.assertIsNone(alt["angle_deg"])
        self.assertIn("aborted after 2/8 stages",alt["reasons"])


if __name__ == "__main__":
    unittest.main()
