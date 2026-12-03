"""Read UART_JOG status or query the bridge-off COMMISSION_ADC build with --adc."""
import argparse
import math
import struct
import time


def command(port, name):
    if hasattr(port, "send_command"):
        port.send_command(name)
        return
    # RX is polled by the foreground task. Leave room between command bytes.
    for byte in ("!" + name + "\n").encode("ascii"):
        port.write(bytes([byte]))
        time.sleep(0.004)


def read_status(port, buffer):
    buffer.extend(port.read(port.in_waiting))
    frames = []
    while True:
        start = buffer.find(b"JOG1")
        if start < 0:
            del buffer[:-3]
            break
        del buffer[:start]
        if len(buffer) < 20:
            break
        state, fault, phase, flags, volts, speed, detail = struct.unpack_from("<4BffI", buffer, 4)
        del buffer[:20]
        if state in (0, 1, 2, 4, 5) and flags < 16:
            frames.append((state, fault, phase, flags, volts, speed, detail))
    return frames


def query(port, buffer, timeout=3):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        command(port, "?")
        time.sleep(0.04)
        frames = read_status(port, buffer)
        if frames:
            return frames[-1]
    raise RuntimeError("No JOG1 status response")


def report(frame):
    state, fault, phase, flags, volts, speed, detail = frame
    print(f"state={state} fault={fault} detail={detail} phase={phase} "
          f"flags={flags:#x} bus={volts:.2f} V estimate={speed * 60 / math.tau:.1f} rpm",
          flush=True)


def run(port, spin):
    buffer = bytearray()
    frame = query(port, buffer)
    report(frame)
    if not spin:
        return
    end = time.monotonic() + 2
    while frame[0] in (0, 1) and time.monotonic() < end:
        frame = query(port, buffer)
    state, fault, _, flags, volts, _, _ = frame
    if state != 2 or fault or flags & 11 or not 8 <= volts <= 28:
        report(frame)
        raise RuntimeError("Board not ready for one-shot jog")

    samples = []
    try:
        command(port, "JOG")
        end = time.monotonic() + 1.4
        while time.monotonic() < end:
            command(port, "KEEP")
            command(port, "?")
            time.sleep(0.025)
            frames = read_status(port, buffer)
            samples.extend(frames)
            if any(f[1] or (f[3] & 1 and not f[3] & 2) for f in frames):
                break
    finally:
        command(port, "STOP")
    time.sleep(0.05)
    final = query(port, buffer)
    report(final)
    tracking = [abs(f[5]) * 60 / math.tau for f in samples
                if f[0] == 4 and f[3] & 0x0e == 0x0e and math.isfinite(f[5])]
    print(f"Active samples: {sum(f[0] == 4 for f in samples)}, "
          f"observer-valid samples: {len(tracking)}, "
          f"peak tracked rpm: {max(tracking, default=0):.1f}")
    if final[0] != 2 or final[1] or final[3] & 11 != 1:
        raise RuntimeError("Clean completion not confirmed")


def adc_snapshot(port):
    """Read one commissioning snapshot, retrying only the read-only ADC query."""
    buffer = bytearray()
    end = time.monotonic() + 3
    while time.monotonic() < end:
        command(port, "ADC")
        time.sleep(0.04)
        buffer.extend(port.read(port.in_waiting))
        start = buffer.find(b"ADC1")
        if start < 0:
            del buffer[:-3]
            continue
        del buffer[:start]
        if len(buffer) >= 64:
            state, fault, first, failed, last, off, margin, detail, count, target, volts = (
                struct.unpack_from("<6BHIIIf", buffer, 4))
            if state not in (0, 1, 2, 4, 5) or off not in (0, 1):
                raise RuntimeError("Invalid commissioning status")
            samples = [struct.unpack_from("<I4H", buffer, pos) for pos in (28, 40, 52)]
            return state, fault, detail, bool(off), margin, count, target, volts, (
                (first, samples[0]), (failed, samples[1]), (last, samples[2]))
    raise RuntimeError("No ADC1 reply. Use COMMISSION_ADC or CURRENT_SWEEP firmware.")


def centered_fault_snapshot(port, expected_sequence=None):
    """Read the optional CUR1 record after a sweep fault, including five separate ADC apertures."""
    layout = struct.Struct("<4sIBB5H5f3f")
    buffer = bytearray()
    invalid = False
    for _ in range(2):
        command(port, "CUR")
        deadline = time.monotonic() + .08
        while time.monotonic() < deadline:
            buffer.extend(port.read(port.in_waiting))
            start = buffer.find(b"CUR1")
            if start >= 0 and len(buffer)-start >= layout.size:
                _, seq, flags, calibrated, *data = layout.unpack_from(buffer, start)
                if (expected_sequence is not None and seq != expected_sequence
                        or not flags & 0x40 or calibrated not in (0, 1)
                        or not all(map(math.isfinite, data[5:]))):
                    invalid = True
                    del buffer[:start+1]
                    continue
                samples = {}
                usable = calibrated and flags & 0x1e == 0x1e
                for i, (name, phase) in enumerate(zip(
                        ("early_u", "early_w", "center_v", "center_w", "late_u"), (0, 2, 1, 2, 0))):
                    raw, zero, gain = data[i], data[5+i], data[10+phase]
                    amps = (raw-zero)*gain if usable else None
                    samples[name] = dict(raw=raw, zero=zero, amps_per_count=gain, current_a=amps)
                print(f"CUR1 fault frame {seq}: " + ", ".join(
                    f"{name}={s['raw']} counts" + (f" ({s['current_a']:+.4f} A)" if s['current_a'] is not None else "")
                    for name, s in samples.items()))
                return dict(sequence=seq, flags=flags, calibrated=bool(calibrated), samples=samples)
            time.sleep(.002)
    if invalid:
        print("CUR1 rejected: no valid centered-current record matched the fault frame.")
    return None  # Older firmware has no CUR command.


def adc_report(port, phase_mask=0x0e):
    initial = adc_snapshot(port)
    time.sleep(0.12)
    state, fault, detail, off, margin, count, target, volts, samples = adc_snapshot(port)
    print(f"state={state} fault={fault} detail={detail} bridge_off={off} "
          f"accepted_calibration_samples={count}/{target}")
    for label, (flags, values) in zip(("first_calibration", "fault_aperture", "latest"), samples):
        if not flags & 0x40:
            print(f"{label}: no sample captured")
            continue
        seq, *counts = values
        channels = " ".join(f"{name}={value if flags & (1 << i) else '-'}"
                            for i, (name, value) in enumerate(zip(("VM", "U", "V", "W"), counts)))
        print(f"{label}: seq={seq} {channels} "
              f"rank_mask={flags & 0x0f:#x} window_valid={bool(flags & 0x10)} "
              f"bus_valid={bool(flags & 0x20)}")
    flags, (seq, *_) = samples[-1]
    old_flags, old_values = initial[-1][-1]
    delta = (seq - old_values[0]) & 0xffffffff
    fresh = bool(flags & old_flags & 0x40) and delta != 0
    print(f"latest_bus={volts:.3f} V; 12-bit rail flags at <= {margin} or >= {4095-margin}; "
          f"sampling_advanced={fresh} (delta={delta})")
    if not off:
        raise RuntimeError("Commissioning firmware did not confirm the bridge is off")
    if fault and samples[1][0] & 0x40:
        centered_fault_snapshot(port, samples[1][1][0])
    required = phase_mask | 0x11
    if not fresh or flags & required != required:
        raise RuntimeError("No fresh, complete current aperture confirmed")


def pads_report(port):
    buffer = bytearray()
    end = time.monotonic() + 3
    while time.monotonic() < end:
        command(port, "PAD")
        time.sleep(0.04)
        buffer.extend(port.read(port.in_waiting))
        start = buffer.find(b"PAD1")
        if start < 0:
            del buffer[:-3]
            continue
        del buffer[:start]
        if len(buffer) < 13:
            continue
        valid, *counts = struct.unpack_from("<B4H", buffer, 4)
        del buffer[:13]
        if valid == 1:
            for name, value in zip(("PA1/+", "PA3/-", "OPAMP1/IN13", "OPAMP1/PA2"), counts):
                print(f"{name}: {value} counts, {3.3*value/4095:.3f} V nominal")
            return
    raise RuntimeError("No valid W input/output snapshot from COMMISSION_ADC firmware")


if __name__ == "__main__":
    import serial

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--spin", action="store_true")
    mode.add_argument("--adc", action="store_true", help="read bridge-off raw ADC snapshots")
    mode.add_argument("--pads", action="store_true", help="read the boot-time bridge-off W signal path")
    args = parser.parse_args()
    link = serial.Serial(port=None, baudrate=2000000, timeout=0, write_timeout=0.2)
    link.port = args.port
    link.rts = False
    link.dtr = False
    with link:
        if args.adc:
            adc_report(link)
        elif args.pads:
            pads_report(link)
        else:
            run(link, args.spin)
