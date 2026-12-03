"""Deterministic offline check: python Tools/test_identify_motor.py PATH_TO_IDENTIFY_MOTOR"""
import cmath
import csv
import math
import subprocess
import sys
import tempfile
from pathlib import Path


def main(executable):
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "measurement.csv"

        def run(mode, header, rows, *options, reject=False):
            with path.open("w", encoding="utf-8-sig", newline="") as file:
                out = csv.writer(file)
                out.writerow(header.split(","))
                out.writerows(rows)
            call = subprocess.run([executable, mode, path, *map(str, options)],
                                  capture_output=True, text=True)
            if reject:
                assert call.returncode, "invalid measurement accepted"
                return
            assert call.returncode == 0, call.stderr
            return dict(line.split("=") for line in call.stdout.splitlines())

        rs = 0.194
        dc = [(i, 0.015 + rs*i, i, 0.015 + rs*i) for i in (0.1, 0.45, 0.9)]
        hdr = "i_first_a,v_first_v,i_second_a,v_second_v"
        value = run("rs", hdr, dc, 0.05, 0.001)
        assert math.isclose(float(value["Rs_phase_ohm"]), rs, rel_tol=1e-5)
        run("rs", hdr, dc[::-1], 0.05, 0.001, reject=True)

        f, fs, tau = 500.0, 20_000.0, 80e-6
        w = math.tau*f
        for mode, inductance in (("ld", 97e-6), ("lq", 125e-6)):
            current = 0.25 * cmath.exp(0.73j)
            voltage = (rs + 1j*w*inductance) * current / (1 + 1j*w*tau)
            rows = []
            for k in range(400):
                t = k / fs
                ph = cmath.exp(1j*w*t)
                rows.append((t, 0.31 + (current*ph).real, 0.05 + (voltage*ph).real))
            hdr = "time_s,current_a,voltage_v"
            value = run(mode, hdr, rows, f, tau, 0.001)
            assert math.isclose(float(value["L"+mode[1]+"_H"]), inductance, rel_tol=1e-5)
            assert math.isclose(float(value["R_ac_effective_ohm"]), rs, rel_tol=1e-5)
            run(mode, hdr, rows[1:-1], f, tau, 0.001, reject=True)
            distorted = [(t, i, v + 0.1*math.sin(3*w*t)) for t, i, v in rows]
            run(mode, hdr, distorted, f, tau, 0.001, reject=True)

        flux = 0.0027
        coast = []
        for k in range(5000):
            t = k / 10000
            speed = math.tau*(42 - 30*t)
            theta = math.tau*(42*t - 15*t*t) + 0.4
            coast.append((t, math.sqrt(3)*flux*speed*math.sin(theta)))
        value = run("flux", "time_s,line_emf_v", coast, 0.20)
        assert math.isclose(float(value["phase_peak_flux_Wb"]), flux, rel_tol=1e-3)
        assert int(value["accepted_half_waves"]) >= 20
        run("flux", "time_s,line_emf_v", coast[:30], 0.20, reject=True)
    print("Rs, distinct Ld/Lq, voltage RC correction and coast-down flux passed; invalid records rejected.")


if __name__ == "__main__":
    main(Path(sys.argv[1]).resolve())
