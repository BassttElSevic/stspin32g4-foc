"""Replay quantized synthetic winding measurements through the binary protocol and fitter."""
import contextlib
import copy
import io
import json
import math
import re
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import m3508_winding as host
from winding_fit import analyze


FS = 15_017.67
HALF = 2048
SQRT3 = math.sqrt(3)
TAU = 42.727e-6
V_LSB, I_LSB = 0.00886447, 0.00537199
RESISTANCE = 0.194
LAA, LAB, LBB = 97e-6, 14e-6, 105e-6
REFERENCES = (0.16, -0.16, -0.32, 0.32, 0.32, -0.32, -0.16, 0.16)
GAINS = (1.001, 0.999, 1.0005)
OFFSETS = (0.003, -0.004, 0.010)


def packet(tag, fmt, fields):
    """Firmware layout and bit-by-bit CRC, independent of the host decoder."""
    data = tag + struct.pack("<" + fmt, *fields)
    crc = 0xffff
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ (0x1021 if crc & 0x8000 else 0)) & 0xffff
    return (data + struct.pack("<H", crc)).hex()


def read_adc(volts, phase):
    value = volts*GAINS[phase] + OFFSETS[phase]
    return round(value/V_LSB)*V_LSB


def clarke(uvw):
    u, v, w = uvw
    return (2*u-v-w)/3, (v-w)/SQRT3


def terminals(alpha, beta, common):
    uvw = (alpha, (-alpha+SQRT3*beta)/2, (-alpha-SQRT3*beta)/2)
    return [read_adc(common+component, phase) for phase, component in enumerate(uvw)]


def shunts(alpha, beta):
    # This aperture senses U and W with independent R010 ADCs. Reconstruct V.
    u = round(alpha/I_LSB)*I_LSB
    w = round((-alpha-SQRT3*beta)/(2*I_LSB))*I_LSB
    return clarke((u, -u-w, w))


def carrier(slot):
    angle = math.tau*slot/32
    return 1.2*math.cos(angle) + 0.15*math.sin(3*angle)


def common_mode_packets():
    packets = {}
    for stage, duty in enumerate((.46, .54, .46)):
        for half in range(2):
            bus = 23.8 + .03*stage + .04*half
            for grid in range(2):
                slots = range(grid, 32, 2)
                volts = [sum(read_adc(bus*duty + carrier(s), p) for s in slots)/len(slots)
                         for p in range(3)]
                idx = 4*stage+2*half+grid
                packets[f"C{idx:02}"] = packet(b"MWK1", "4BH5f",
                        (stage, half, grid, 0, HALF//2, duty, bus, *volts))
    return packets


def make_run(version=1):
    reference_peak = .90 if version == 3 else .30
    cycles_per_tone = (41, 71, 137) if version == 3 else (21, 41, 71)
    packets = common_mode_packets()
    packets["CAP"] = packet(b"MWC1", "4B6f",
                            (version, 8, 3, 2, TAU, V_LSB, I_LSB, reference_peak, 1.5, 1))
    for stage, ref in enumerate(REFERENCES):
        for half in range(2):
            for grid in range(2):
                slots = range(grid, 32, 2)
                volts = [clarke(terminals(ref*RESISTANCE, 0, 12+.01*half+carrier(s)))[0]
                         for s in slots]
                idx = 4*stage+2*half+grid
                packets[f"R{idx:02}"] = packet(b"MWD1", "4BH3f",
                        (stage, half, grid, 0, HALF//2, ref, shunts(ref, 0)[0], sum(volts)/len(volts)))
    for axis in range(2):
        for tone, cycles in enumerate(cycles_per_tone):
            freq = FS*cycles/HALF
            jw = 1j*math.tau*freq
            i1, i2 = ((.21-.03j, .035+.015j), (.034-.021j, .20-.04j))[axis]
            i1, i2 = i1*(reference_peak/.30), i2*(reference_peak/.30)
            u = ((RESISTANCE+jw*LAA)*i1 + jw*LAB*i2)/(1+jw*TAU)
            v = (jw*LAB*i1 + (RESISTANCE+jw*LBB)*i2)/(1+jw*TAU)
            for half in range(2):
                sums = [[0j]*4 for _ in range(2)]
                for n in range(HALF):
                    slot = (n + 7*tone + axis) % 32
                    angle = math.tau*n*cycles/HALF
                    ph = complex(math.cos(angle), math.sin(angle))
                    currents = shunts((i1*ph).real, (i2*ph).real)
                    measured = terminals((u*ph).real, (v*ph).real, 12+.01*half+carrier(slot))
                    samples = (*currents, *clarke(measured))
                    for channel, sample in enumerate(samples):
                        sums[slot%2][channel] += sample*ph.conjugate()
                for grid, components in enumerate(sums):
                    order = (axis, 1-axis, 2+axis, 3-axis)
                    fields = []
                    for k in order:
                        phasor = components[k] * 4/HALF
                        fields.extend((phasor.real, phasor.imag))
                    index = 4*(3*axis+tone)+2*half+grid
                    packets[f"M{index:02}"] = packet(b"MWA1", "4BH10f",
                            (axis, tone, half, grid, HALF//2, freq, reference_peak, *fields))
    return {"format": "MWC1-crc16-v1", "completed_stages": 17, "packets": packets,
            "status": {"app": 2, "fault": 0, "sweep": 2, "flags": 5,
                       "bus_v": 24.0, "progress": 1.0, "detail": 0}}


def revise(run, name, fmt, change):
    raw = bytes.fromhex(run["packets"][name])
    values = list(struct.unpack("<"+fmt, raw[4:-2]))
    change(values)
    run["packets"][name] = packet(raw[:4], fmt, values)


def set_field(index, value):
    def replace(fields):
        fields[index] = value
    return replace


def fit(run):
    packets = run["packets"]
    decoded = {name: host.decode(name, bytes.fromhex(data)) for name,data in packets.items()}
    return analyze([v for k,v in decoded.items() if k.startswith("R")],
                   [v for k,v in decoded.items() if k.startswith("M")], decoded["CAP"])


def replay(run):
    stream = io.StringIO()
    with contextlib.redirect_stdout(stream):
        status = host.evaluate(json.loads(json.dumps(run)))
    return status, stream.getvalue()


def export_simulated(run):
    from current_sweep import Status
    requested = []

    def reply(link, buffer, name):
        requested.append(name)
        return bytes.fromhex(run["packets"][name])

    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory)/"export.json"
        args = SimpleNamespace(port="simulated", run=False, read=True, output=path, bus_check=False)
        with (patch.object(host, "open_bench_link", return_value=contextlib.nullcontext(None)),
              patch.object(host, "read_packet", side_effect=reply),
              patch("current_sweep.query", return_value=Status(**run["status"])),
              contextlib.redirect_stdout(io.StringIO())):
            accepted = host.acquire(args)
        saved = json.loads(path.read_text(encoding="utf-8"))
    return accepted, saved, requested


def make_resistance_run(resistance=.062):
    # Model a locked motor on a 20 V bus. Quantize three phase voltages
    # before Clarke reconstruction. Each record averages 1,024 bounded,
    # deterministic PWM/noise samples with the same grid as the firmware.
    refs = (.45, -.45, -.90, .90, .90, -.90, -.45, .45)
    packets = common_mode_packets()
    packets["CAP"] = packet(b"MWC1", "4B6f", (4, 8, 0, 2, TAU, V_LSB, I_LSB, .90, 1.5, 1))
    for stage, ref in enumerate(refs):
        current = .965*ref + .002*math.cos(stage)
        for half in range(2):
            for grid in range(2):
                offset = .014 + .004*grid - .002*half
                voltage = resistance*current + offset + .0011*(stage + half/2)
                measured = 0.0
                for n in range(HALF//2):
                    slot = 2*(n % 16) + grid
                    common = 10.0 + carrier(slot) + .004*math.sin(n*.73)
                    measured += clarke(terminals(voltage, 0, common))[0]
                sensed = clarke([round(i / I_LSB)*I_LSB for i in (current, -current/2, -current/2)])[0]
                idx = 4*stage + 2*half + grid
                packets[f"R{idx:02}"] = packet(b"MWD1", "4BH3f",
                        (stage, half, grid, 0, HALF//2, ref, sensed, measured/(HALF//2)))
    return {"format": "MWC1-crc16-v1", "completed_stages": 11, "packets": packets,
            "status": {"app": 2, "fault": 0, "sweep": 2, "flags": 5,
                       "bus_v": 20.0, "progress": 1.0, "detail": 0}}


class ResistanceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.reference = make_resistance_run()

    def test_dc_only_replay_measured_current_with_offsets_drift_and_quantization(self):
        run = self.reference
        self.assertEqual(len(run["packets"]), 1+12+32)
        valid, summary = replay(run)
        self.assertTrue(valid, summary)
        result = fit(run)
        self.assertAlmostEqual(result["rs_ohm"], .062, delta=.0015)
        self.assertGreater(result["rs_spread_ohm"], 0)
        self.assertGreaterEqual(result["rs_spread_ohm"], abs(result["rs_ohm"]-.062))

    def test_cli_replay_needs_only_resistance_packets(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"dc-only.json"
            path.write_text(json.dumps(self.reference), encoding="utf-8")
            result = subprocess.run([sys.executable, "-B", host.__file__, "--replay", str(path)],
                                    capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
            self.assertIn("Rs", result.stdout)

    def test_finished_firmware_export_reads_eleven_stages(self):
        capture = self.reference
        accepted, saved, requested = export_simulated(capture)
        self.assertTrue(accepted)
        self.assertEqual(saved["completed_stages"], 11)
        self.assertEqual(saved["packets"], capture["packets"])
        self.assertEqual(len(requested), len(capture["packets"]))

    def test_quantization_floor_withholds_weak_result(self):
        # Roughly 76 mV across the high-current reversal: enough to cross
        # six voltage codes, but too small for this profile's precision gate.
        run = make_resistance_run(.044)
        self.assertFalse(replay(run)[0])
        self.assertIsNone(fit(run)["rs_ohm"])

    def test_invalid_polarity_asymmetry_and_unsettled_plateau(self):
        def distort(fields, case):
            stage, half, grid = fields[:3]
            if case == "polarity" and fields[5] < 0:
                fields[6] = abs(fields[6])
            if case == "asymmetry" and fields[5] < 0:
                fields[7] += .05*fields[6]
            if case == "settling" and stage == 4 and half == 0:
                fields[7] += .040
        for case in ("polarity", "asymmetry", "settling"):
            run = copy.deepcopy(self.reference)
            for n in range(32):
                revise(run, f"R{n:02}", "4BH3f", lambda fields: distort(fields, case))
            with self.subTest(case=case):
                self.assertFalse(replay(run)[0])
                self.assertIsNone(fit(run)["rs_ohm"])

    def test_old_current_sequence_or_fault_does_not_qualify(self):
        run = copy.deepcopy(self.reference)
        for n in range(32):
            revise(run, f"R{n:02}", "4BH3f", set_field(5, REFERENCES[n//4]))
        self.assertFalse(replay(run)[0])
        for status in ({"fault": 1}, {"flags": 7}, {"sweep": 3}):
            run = copy.deepcopy(self.reference)
            run["status"].update(status)
            with self.subTest(status=status):
                self.assertFalse(replay(run)[0])

    def test_phase_limits_are_bound_to_profile_version(self):
        for version, threshold in ((4, 1.5), (5, 6.)):
            with self.subTest(version=version):
                blob = packet(b"MWC1", "4B6f", (version, 8, 0, 2, TAU, V_LSB, I_LSB, .90, threshold, 1.))
                profile = host.decode("CAP", bytes.fromhex(blob))
                self.assertEqual(profile.phase_limit_a, threshold)
        for version, threshold in ((4, 6.), (5, 1.5), (5, 0.)):
            blob = packet(b"MWC1", "4B6f", (version, 8, 0, 2, TAU, V_LSB, I_LSB, .90, threshold, 1.))
            with self.subTest(version=version, threshold=threshold), self.assertRaises(ValueError):
                host.decode("CAP", bytes.fromhex(blob))

    def test_v5_runs_the_same_resistance_fit_with_the_board_current_trip(self):
        run = copy.deepcopy(self.reference)
        run["packets"]["CAP"] = packet(b"MWC1", "4B6f", (5, 8, 0, 2, TAU, V_LSB, I_LSB, .90, 6., 1.))
        accepted, saved, requested = export_simulated(run)
        self.assertTrue(accepted)
        self.assertEqual(len(requested), 45)
        self.assertEqual(saved["packets"], run["packets"])
        self.assertTrue(replay(saved)[0])
        self.assertAlmostEqual(fit(saved)["rs_ohm"], .062, delta=.0015)

    def test_aborted_v5_run_needs_a_complete_bipolar_pair_for_a_provisional_value(self):
        for completed in (4, 5):
            run = copy.deepcopy(self.reference)
            revise(run, "CAP", "4B6f", set_field(0, 5))
            revise(run, "CAP", "4B6f", set_field(8, 6.))
            run["completed_stages"] = completed
            run["status"].update(app=5, fault=6, detail=3, sweep=3, progress=completed/11)
            for n in range(4*(completed-3), 32):
                del run["packets"][f"R{n:02}"]
            with self.subTest(completed=completed):
                accepted, summary = replay(run)
                self.assertFalse(accepted)
                self.assertIn(f"{completed}/11", summary)
                self.assertNotRegex(summary, r"(?m)^Rs:\s*[\d.]+")
                if completed == 5:
                    match = re.search(r"Provisional Rs \(not qualified\): ([\d.]+) mohm", summary)
                    self.assertIsNotNone(match, summary)
                    self.assertAlmostEqual(float(match.group(1)), 62., delta=2.)
                else:
                    self.assertNotIn("Provisional Rs", summary)


class WindingTests(unittest.TestCase):
    def test_two_bus_readings_and_fault_packet(self):
        capture = (1, 1, 0, 0, 256, 1801, 1883, 33, 51, 76, 1842, 1840*256,
                   1777, 2368, 1859, 1860*256)
        encoded = bytes.fromhex(packet(b"MWV2", "4B7HI3HI", capture))
        self.assertEqual(host.decode("V01", encoded), capture)
        invalid = (*capture[:14], 2000, capture[15])
        with self.assertRaises(ValueError):
            host.decode("V01", bytes.fromhex(packet(b"MWV2", "4B7HI3HI", invalid)))
        # A moving-point excursion can be kept alongside an in-range protection sample.
        event = (4, 0, 12, 0, 435, 1859, 1859, 2368, 2340, 2321, 2328, 99, 30000)
        self.assertEqual(host.decode("E00", bytes.fromhex(packet(b"MWE1", "4B7H2I", event))), event)

    @classmethod
    def setUpClass(cls):
        cls.reference = make_run()

    def setUp(self):
        self.run_data = copy.deepcopy(self.reference)

    def test_coupled_motor_with_adc_quantization_and_carrier(self):
        self.assertEqual(len(self.reference["packets"]), 69)
        valid, summary = replay(self.reference)
        self.assertTrue(valid, summary)
        result = fit(self.reference)
        for key, truth in (("rs_ohm", RESISTANCE), ("l_alpha_h", LAA), ("l_beta_h", LBB)):
            self.assertAlmostEqual(result[key], truth, delta=.02*truth)
        self.assertGreater(result["rs_spread_ohm"], 0)

    def test_crc_and_slot_identity(self):
        data = bytearray.fromhex(self.run_data["packets"]["M08"])
        data[13] ^= 0x08
        self.run_data["packets"]["M08"] = data.hex()
        with self.assertRaisesRegex(ValueError, "CRC"):
            replay(self.run_data)
        self.run_data["packets"]["M08"] = self.reference["packets"]["M09"]
        with self.assertRaisesRegex(ValueError, "axis|grid"):
            replay(self.run_data)

    def test_profile_version_matches_amplitude_before_acquisition(self):
        for version, false_peak in ((1, .90), (2, .90), (3, .30), (4, .90)):
            data = packet(b"MWC1", "4B6f", (version, 8, 3, 2, TAU, V_LSB, I_LSB, false_peak, 1.5, 1))
            with self.subTest(version=version), self.assertRaisesRegex(ValueError, "Unsupported"):
                host.decode("CAP", bytes.fromhex(data))

    def test_v3_inductance_only_and_record_consistency(self):
        run = make_run(3)
        for n in range(32):
            revise(run, f"R{n:02}", "4BH3f", set_field(-1, 0.0))
        valid, summary = replay(run)
        self.assertTrue(valid, summary)
        self.assertIn("Rs: no qualified estimate", summary)
        result = fit(run)
        for key, truth in (("l_alpha_h", LAA), ("l_beta_h", LBB)):
            self.assertAlmostEqual(result[key], truth, delta=.02*truth)
        # Corrupt one alpha half/grid and one beta half/grid at two distinct
        # tones. Each bad tone must be excluded even with a valid packet CRC.
        for name in ("M02", "M19"):
            revise(run, name, "4BH10f", set_field(6, .30))
        valid, summary = replay(run)
        self.assertFalse(valid)
        self.assertEqual(summary.count("amplitude disagrees with the profile"), 2)
        self.assertIn("L_beta: no qualified estimate", summary)

    def test_v2_still_requires_dc_and_ac(self):
        revise(self.run_data, "CAP", "4B6f", set_field(0, 2))
        self.assertTrue(replay(self.run_data)[0])
        for n in range(32):
            revise(self.run_data, f"R{n:02}", "4BH3f", set_field(-1, 0.0))
        valid, summary = replay(self.run_data)
        self.assertFalse(valid)
        self.assertIn("Rs: no qualified estimate", summary)

    def test_weak_terminal_voltage_does_not_discard_dc(self):
        def attenuate(r):
            for i in range(11, 15):
                r[i] *= .08
        for name in self.reference["packets"]:
            if name.startswith("M"):
                revise(self.run_data, name, "4BH10f", attenuate)
        self.assertFalse(replay(self.run_data)[0])
        result = fit(self.run_data)
        self.assertIsNotNone(result["rs_ohm"])
        self.assertIsNone(result["l_alpha_h"])
        self.assertIsNone(result["l_beta_h"])
        self.assertTrue(any("two terminal ADC codes" in s for s in result["diagnostics"]))

    def test_reversed_dc_drift_does_not_discard_ac(self):
        def drift(r):
            if r[0] >= 4:
                r[-1] += .045
        for n in range(32):
            revise(self.run_data, f"R{n:02}", "4BH3f", drift)
        self.assertFalse(replay(self.run_data)[0])
        result = fit(self.run_data)
        self.assertIsNone(result["rs_ohm"])
        self.assertIsNotNone(result["l_alpha_h"])
        self.assertIsNotNone(result["l_beta_h"])

    def test_odd_grid_response_bias(self):
        def bias(r):
            for k in range(11, 15):
                r[k] *= 2.0
        for idx in range(1, 24, 2):
            revise(self.run_data, f"M{idx:02}", "4BH10f", bias)
        result = fit(self.run_data)
        self.assertFalse(replay(self.run_data)[0])
        self.assertIsNone(result["l_beta_h"])
        self.assertTrue(any("halves/grids" in s for s in result["diagnostics"]))

    def test_parallel_current_excitations(self):
        for idx in range(12):
            raw = bytes.fromhex(self.reference["packets"][f"M{idx:02}"])
            alpha = struct.unpack("<4BH10f", raw[4:-2])
            def parallel(r):
                # Beta injection reproduces the same current vector, with
                # primary/cross order reversed by the wire protocol.
                r[7:11] = (*alpha[9:11], *alpha[7:9])
            revise(self.run_data, f"M{12+idx:02}", "4BH10f", parallel)
        self.assertFalse(replay(self.run_data)[0])
        self.assertTrue(any("singular" in s for s in fit(self.run_data)["diagnostics"]))

    def test_nonreciprocal_transfer(self):
        def nonreciprocal(r):
            # Add a one-way 0.35-ohm transfer from alpha current to beta
            # voltage. Scalar V_axis/I_axis alone would miss this wiring error.
            i_pos, v_pos = (7, 13) if r[0] == 0 else (9, 11)
            delta = .35*complex(*r[i_pos:i_pos+2]) / (1+1j*math.tau*r[5]*TAU)
            r[v_pos] += delta.real
            r[v_pos+1] += delta.imag
        for idx in range(24):
            revise(self.run_data, f"M{idx:02}", "4BH10f", nonreciprocal)
        self.assertFalse(replay(self.run_data)[0])
        self.assertTrue(any("nonreciprocal" in s for s in fit(self.run_data)["diagnostics"]))

    def test_frequency_dependent_inductance(self):
        def extra_inductance(r):
            for i, v in ((7,11), (9,13)):
                jw = 1j*math.tau*r[5]
                delta = jw*90e-6*complex(*r[i:i+2])/(1+jw*TAU)
                r[v] += delta.real
                r[v+1] += delta.imag
        for idx in (*range(8,12), *range(20,24)):
            revise(self.run_data, f"M{idx:02}", "4BH10f", extra_inductance)
        self.assertFalse(replay(self.run_data)[0])
        self.assertTrue(any("across qualified frequencies" in s for s in fit(self.run_data)["diagnostics"]))

    def test_misscaled_divider_blocks_even_a_consistent_fit(self):
        def corrupt_u_gain(r):
            r[7] *= .7
        for idx in range(12):
            revise(self.run_data, f"C{idx:02}", "4BH5f", corrupt_u_gain)
        valid, detail = replay(self.run_data)
        self.assertFalse(valid)
        self.assertIn("common-mode gain", detail)
        self.assertNotIn("L_alpha:", detail)

    def test_aborted_run_and_live_bridge_never_qualify(self):
        self.run_data["completed_stages"] = 11
        self.run_data["status"].update(sweep=3, progress=11/17)
        self.assertFalse(replay(self.run_data)[0])
        self.run_data = copy.deepcopy(self.reference)
        self.run_data["status"]["flags"] |= 2
        self.assertFalse(replay(self.run_data)[0])


if __name__ == "__main__":
    unittest.main()
