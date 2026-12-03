"""Independent two-axis motor/ADC phasor fixtures for the AXC1 wire protocol."""

import binascii
import cmath
import contextlib
import io
import json
import math
import struct
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import m3508_axis_probe as probe
from current_sweep import Status


F, TAU = 1026.6, 42.727e-6
VLSB, ILSB = .00886447, .00537199
DRIVES = (0, 1, 1, 0, 0, 1, 1, 0)


def packet(fmt, *values):
    raw = struct.pack(fmt, *values)
    return (raw+struct.pack("<H", binascii.crc_hqx(raw, 0xffff))).hex()


def capture(angles=(24,)*4, inductances=(25e-6, 95e-6), weak=1., mutual_skew=0,
            weak_grid=False, cycles=35, drive_v=.12):
    frequency = F*cycles/35
    p = {"CAP": packet("<4s4B4H6f", b"AXC1", 1, 8, 2, 2, 512, 2048, cycles, 128,
                       frequency, drive_v, 1.5, TAU, VLSB, ILSB)}
    w = math.tau*frequency
    for stage, axis in enumerate(DRIVES):
        small, large = inductances
        cs, sn = math.cos(math.radians(angles[stage//2])), math.sin(math.radians(angles[stage//2]))
        aa = .08+1j*w*(small*cs*cs+large*sn*sn)
        bb = .08+1j*w*(small*sn*sn+large*cs*cs)
        ab = 1j*w*(small-large)*cs*sn
        ba = ab + 1j*w*mutual_skew
        det = aa*bb-ab*ba
        for half in range(2):
            for grid in range(2):
                # Phases need not match across the independent axis probes.
                amp = drive_v*weak*cmath.exp(1j*(stage*.19+half*.07))
                if weak_grid and grid:
                    amp *= .01
                va, vb = (amp, .01*amp) if axis == 0 else (.02*amp, amp)
                ia, ib = (bb*va-ab*vb)/det, (aa*vb-ba*va)/det
                filter_factor = 1+1j*w*TAU
                signals = (ia, ib, va/filter_factor, vb/filter_factor)
                fields = [x for s in signals for x in (s.real, s.imag)]
                i = stage*4+half*2+grid
                p[f"M{i:02d}"] = packet("<4s4BH8f", b"AXP1", stage, axis, half, grid, 256, *fields)
    return dict(format=probe.FORMAT, packets=p, status=dict(app=2, fault=0, flags=5, sweep=2, progress=1))


class AxisProbeTest(unittest.TestCase):
    def test_coast_clipped_capture_does_not_supply_a_motion_signal(self):
        coast = {"Q00": packet("<4s4B2H2I2f", b"QCH1", 1, 3, 200, 67, 2000, 400,
                               6000, 170000000, VLSB, 1.5)}
        for i in range(1, 68):
            start = (i-1)*3
            n = min(3, 200-start)
            fields = [30, 7, 0, 0, 0, 0, 0, 0, 5, 1960]*n
            coast[f"Q{i:02d}"] = packet("<4s4B"+"BB8H"*n, b"QCB1", 1, i, start, n, *fields)
        result = probe.diagnostics.coast_record(coast)
        self.assertEqual(result["unclipped_bins"], 0)
        self.assertEqual(result["rail_bins_uvw"], [200, 200, 200])
        self.assertIsNone(result["max_early_above_baseline_v"])
        coast["Q01"] = coast["Q02"]
        with self.assertRaises(ValueError):
            probe.diagnostics.coast_record(coast)

    def test_encoder_rejects_a_constant_bus_as_angle_zero(self):
        raw = b"ENC1"+struct.pack("<4BHH", 1, 0, 0, 3, 65535, 16384)+(b"\0"*4+b"\0\x06")*3
        frame = raw+struct.pack("<H", binascii.crc_hqx(raw, 0xffff))
        record = probe.diagnostics.encoder(frame)
        self.assertFalse(record["valid"])
        self.assertIsNone(record["count"])

    def test_aperture_replay_and_placement_identity(self):
        run = capture()
        aperture = run["aperture_packets"] = {
            "C32": packet("<4s4B2I8f", b"AXD1", 1, 5, 3, 0, 170000000, 259,
                          2048, 2048, 2048, 2048, 2048, ILSB, ILSB, ILSB)}
        run["requested_sector"] = 3
        run["placement_packet"] = packet("<4s4BI8f", b"APL1", 1, 3, 2, 0, 6000,
                                         90, .60, 1, 0, .60, 0, .3, .8)
        def abc(a, b):
            return a, (-a+math.sqrt(3)*b)/2, (-a-math.sqrt(3)*b)/2
        def fields(values):
            return [x for z in values for x in (z.real, z.imag)]
        for i in range(32):
            name = f"M{i:02d}"
            p = probe.decode(name, bytes.fromhex(run["packets"][name]))
            u, v, w = (x/ILSB for x in abc(*p.current))
            header = (i//4, DRIVES[i//4], i//2%2, i%2, 256)
            aperture[f"R{i:02d}"] = packet("<4s4BH12f", b"AXI1", *header, *fields([u,w,v,w,u,0j]))
            aperture[f"C{i:02d}"] = packet("<4s4BH6f", b"AXV1", *header, *fields(abc(*p.voltage)))
        result = probe.analyze(run)
        self.assertEqual(result["placement"]["command_sector"], 3)
        self.assertLess(result["apertures"]["max_current_replay_error_a"], 1e-6)
        self.assertLess(result["apertures"]["max_voltage_replay_error_v"], 1e-6)
        run["requested_sector"] = 4
        with self.assertRaises(ValueError):
            probe.analyze(run)
        run["requested_sector"] = 3
        aperture["R00"] = aperture["R01"]
        with self.assertRaises(ValueError):
            probe.analyze(run)

    def test_all_six_profiles_replay_measured_frequency(self):
        for cycles in (21, 35, 55):
            for volts in (.12, .18):
                with self.subTest(cycles=cycles, volts=volts):
                    result = probe.analyze(capture(cycles=cycles, drive_v=volts))
                    self.assertEqual(result["cycles_per_half"], cycles)
                    self.assertAlmostEqual(result["drive_v"], volts)
                    self.assertAlmostEqual(result["hz"], F*cycles/35, places=3)
                    self.assertAlmostEqual(result["fitted_line_deg"], 24, places=4)
                    self.assertAlmostEqual(result["low_h"]*1e6, 25, places=3)
                    self.assertAlmostEqual(result["high_h"]*1e6, 95, places=3)

    def test_reject_mislabeled_frequency_and_unsupported_axes_profile(self):
        for cycles, hz, volts in ((21, F, .12), (55, F, .18), (35, .85*F, .12),
                                  (33, F*33/35, .18), (21, F*21/35, .15)):
            with self.subTest(cycles=cycles, hz=hz, volts=volts), self.assertRaises(ValueError):
                raw = packet("<4s4B4H6f", b"AXC1", 1, 8, 2, 2, 512, 2048, cycles, 128,
                             hz, volts, 1.5, TAU, VLSB, ILSB)
                probe.decode("CAP", bytes.fromhex(raw))

    def test_resolved_rotated(self):
        for angle in (24, 155, 88, 0):
            result = probe.analyze(capture(angles=(angle,)*4))
            self.assertTrue(result["resolved"], result)
            error = (result["angle_deg"]-angle+90) % 180-90
            self.assertAlmostEqual(error, 0, places=4)
            self.assertAlmostEqual(result["low_h"]*1e6, 25, places=3)
            self.assertAlmostEqual(result["high_h"]*1e6, 95, places=3)

    def test_isotropic_and_below_resolution(self):
        for h in (49e-6, 50e-6):
            result = probe.analyze(capture(inductances=(h, 50e-6)))
            self.assertFalse(result["resolved"])
            self.assertIsNone(result["angle_deg"])
            if h == 50e-6:
                self.assertIsNone(result["fitted_line_deg"])
                self.assertTrue(all(p["fitted_line_deg"] is None for p in result["pairs"]))
            else:
                self.assertAlmostEqual(result["fitted_line_deg"], 24, places=3)
                for p in result["pairs"]:
                    self.assertAlmostEqual(p["fitted_line_deg"], 24, places=3)
                    self.assertAlmostEqual(p["low_h"]*1e6, 49, places=3)

    def test_pair_angle_disagreement_wraps_at_180(self):
        result = probe.analyze(capture(angles=(179, 1, 179, 1)))
        self.assertAlmostEqual(result["max_cross_pair_disagreement_deg"], 2, places=4)
        self.assertLess(result["max_half_disagreement_deg"], 1e-4)
        self.assertLess(result["max_grid_disagreement_deg"], 1e-4)
        self.assertEqual([p["drive_order"] for p in result["pairs"]], ["AB", "BA", "AB", "BA"])

    def test_repeat_change_and_weak_grid(self):
        for run in (capture(angles=(24, 24, -30, -30)), capture(weak_grid=True),
                    capture(mutual_skew=90e-6), capture(weak=.02)):
            result = probe.analyze(run)
            self.assertFalse(result["resolved"])
            self.assertIsNone(result["angle_deg"])

    def test_incomplete_aborted(self):
        run = capture()
        run["status"].update(progress=.25, sweep=3, app=5, fault=6)
        for i in range(8, 32):
            del run["packets"][f"M{i:02d}"]
        result = probe.analyze(run)
        self.assertFalse(result["resolved"])
        self.assertIn("2/8", result["reasons"][0])
        self.assertEqual([p["estimates"] for p in result["pairs"]], [4, 0, 0, 0])

    def test_corruption_missing_wrong_identity_or_active(self):
        for mutation in ("crc", "missing", "identity", "active", "status", "caps"):
            with self.subTest(mutation=mutation):
                run = capture()
                p = run["packets"]
                if mutation == "crc":
                    p["CAP"] = p["CAP"][:-2] + f"{int(p['CAP'][-2:],16)^1:02x}"
                elif mutation == "missing":
                    del p["M04"]
                elif mutation == "identity":
                    p["M07"] = p["M06"]
                elif mutation == "active":
                    run["status"]["flags"] = 7
                elif mutation == "status":
                    run["status"]["fault"] = 1
                else:
                    p["CAP"] = packet("<4s4B4H6f", b"AXC1", 1, 8, 2, 2, 512, 2048, 35, 128,
                                      F, 1.2, 1.5, TAU, VLSB, ILSB)
                with self.assertRaises(ValueError):
                    probe.analyze(run)

    def test_no_implicit_run(self):
        with patch.object(probe, "acquire", return_value=None) as acquire:
            self.assertTrue(probe.main(["--stlink", "probe.elf"]))
            self.assertFalse(acquire.call_args.args[0].run)
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                probe.main(["--stlink", "probe.elf", "--run", "--output", "test_probe.json"])
            self.assertEqual(acquire.call_count, 1)

    def test_live_path_checks_cap_before_sweep_and_stores_raw_packets(self):
        run = capture()

        class Link:
            def __init__(self):
                self.reply = b""

            def send_command(self, name):
                self.reply = bytes.fromhex(run["packets"].get(name, ""))

            @property
            def in_waiting(self):
                return len(self.reply)

            def read(self, size):
                result, self.reply = self.reply[:size], self.reply[size:]
                return result

        idle = Status(2, 0, 0, 5, 20, 0, 0)
        done = idle._replace(sweep=2, progress=1)
        with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
            dest = Path(tmp)/"axis.json"
            argv = ["--stlink", "axis.elf", "--run", "--at-rest", "--output", str(dest)]
            with (patch("swd_mailbox.open_stlink", return_value=contextlib.nullcontext(Link())),
                  patch("current_sweep.query", side_effect=[idle, done]), patch("current_sweep.sweep") as sweep):
                self.assertTrue(probe.main(argv))
                sweep.assert_called_once()
                self.assertEqual(json.loads(dest.read_text())["packets"], run["packets"])
            run["packets"]["CAP"] = packet("<4s4B4H6f", b"MWC1", 1, 8, 2, 2, 512, 2048, 35, 128,
                                           F, .12, 1.5, TAU, VLSB, ILSB)
            argv[-1] = str(Path(tmp)/"other.json")
            with (patch("swd_mailbox.open_stlink", return_value=contextlib.nullcontext(Link())),
                  patch("current_sweep.sweep") as sweep, self.assertRaises(ValueError)):
                probe.main(argv)
            sweep.assert_not_called()
            self.assertFalse(Path(argv[-1]).exists())


if __name__ == "__main__":
    unittest.main()
