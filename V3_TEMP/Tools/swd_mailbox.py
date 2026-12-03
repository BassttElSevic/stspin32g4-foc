"""ST-LINK hot-plug transport for the SWD1 sweep command mailbox (Windows)."""

import ctypes as ct
import os
import struct
import time
from pathlib import Path


FLASH = 0x08000000
FLASH_END = FLASH + 128 * 1024
SRAM = 0x20000000
SRAM_END = SRAM + 32 * 1024
MAILBOX_BYTES = 88
MAGIC = b"SWD1"
DEFAULT_BIN = Path(r"C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin")


def elf_image(path):
    """Locate flash load images and the SRAM mailbox in the *same* ARM ELF."""
    data = Path(path).read_bytes()
    header = struct.unpack_from("<16sHHIIIIIHHHHHH", data)
    if (header[0][:7] != b"\x7fELF\x01\x01\x01" or header[1:3] != (2, 40)
            or header[9] != 32 or header[11] != 40):
        raise ValueError("Expected a little-endian ARM ELF32 executable")
    segments = []
    for i in range(header[10]):
        kind, offset, _, address, size, _, _, _ = struct.unpack_from("<8I", data, header[5]+32*i)
        if kind == 1 and size:
            if not FLASH <= address < address+size <= FLASH_END or offset+size > len(data):
                raise ValueError("Expected all initialized ELF segments inside the G431CB flash")
            segments.append((address, data[offset:offset+size]))
    if not segments or min(a for a, _ in segments) != FLASH:
        raise ValueError("ELF lacks a flash vector table")
    sections = [struct.unpack_from("<10I", data, header[6]+40*i) for i in range(header[12])]
    matches = []
    for section in sections:
        if section[1] != 2 or section[9] != 16:
            continue
        strings = sections[section[6]]
        names = data[strings[4]:strings[4]+strings[5]]
        for offset in range(section[4], section[4]+section[5], 16):
            name, address, size, info, _, index = struct.unpack_from("<IIIBBH", data, offset)
            if names.startswith(b"g_sweep_swd_mailbox\0", name) and info & 15 == 1 and index:
                if size != MAILBOX_BYTES or address % 4 or not SRAM <= address <= SRAM_END-size:
                    raise ValueError("ELF mailbox size, address or alignment is incompatible")
                matches.append(address)
    if len(matches) != 1:
        raise ValueError("Expected one g_sweep_swd_mailbox symbol. Select an ELF built for SWD sweep control.")
    return segments, matches[0]


class Frequencies(ct.Structure):
    _fields_ = [("jtag", ct.c_uint32*12), ("jtag_count", ct.c_uint32),
                ("swd", ct.c_uint32*12), ("swd_count", ct.c_uint32)]


class DebugParameters(ct.Structure):
    # Layout of debugConnectParameters in the installed CubeProgrammer_API.h.
    _fields_ = [
        ("port", ct.c_int), ("index", ct.c_int), ("serial", ct.c_char*33),
        ("firmware", ct.c_char*20), ("voltage", ct.c_char*5),
        ("ap_count", ct.c_int), ("ap", ct.c_int), ("mode", ct.c_int),
        ("reset_mode", ct.c_int), ("old", ct.c_int), ("supported", Frequencies),
        ("frequency", ct.c_int), ("bridge", ct.c_int), ("shared", ct.c_int),
        ("board", ct.c_char*100), ("debug_sleep", ct.c_int), ("speed", ct.c_int),
    ]


class DisplayCallbacks(ct.Structure):
    _fields_ = [("progress", ct.CFUNCTYPE(None)),
                ("message", ct.CFUNCTYPE(None, ct.c_int, ct.c_wchar_p)),
                ("bar", ct.CFUNCTYPE(None, ct.c_int, ct.c_int))]


class CubeLink:
    def __init__(self, cube_bin):
        if os.name != "nt" or ct.sizeof(ct.c_void_p) != 8:
            raise RuntimeError("ST-LINK transport requires a 64-bit Windows Python")
        directory = Path(cube_bin or DEFAULT_BIN).resolve(strict=True)
        self.dll_dir = os.add_dll_directory(str(directory))
        try:
            self.dll = ct.CDLL(str(directory / "CubeProgrammer_API.dll"))
            u32, ptr = ct.c_uint32, ct.c_void_p
            signatures = {
                "getStLinkList": (ct.c_int, [ct.POINTER(ct.POINTER(DebugParameters)), ct.c_int]),
                "connectStLink": (ct.c_int, [DebugParameters]),
                "readMemory": (ct.c_int, [u32, ct.POINTER(ptr), u32]),
                "writeMemory": (ct.c_int, [u32, ptr, u32]),
                "freeLibraryMemory": (None, [ptr]),
                "setVerbosityLevel": (None, [ct.c_int]),
                "setDisplayCallbacks": (None, [DisplayCallbacks]),
                "setLoadersPath": (None, [ct.c_char_p]),
                "disconnect": (None, []), "deleteInterfaceList": (None, []),
            }
            for name, (result, arguments) in signatures.items():
                fn = getattr(self.dll, name)
                fn.restype, fn.argtypes = result, arguments
            self.callbacks = DisplayCallbacks(*(kind(lambda *args: None) for _, kind in DisplayCallbacks._fields_))
            self.dll.setDisplayCallbacks(self.callbacks)
            self.dll.setVerbosityLevel(0)
            self.dll.setLoadersPath(os.fsencode(directory.as_posix() + "/"))
        except BaseException:
            self.dll_dir.close()
            raise
        self.connected = False
        self.listed = False

    def connect(self, serial_number):
        probes = ct.POINTER(DebugParameters)()
        self.listed = True
        count = self.dll.getStLinkList(ct.byref(probes), 0)
        if count <= 0 or not probes:
            raise RuntimeError(f"No available ST-LINK (CubeProgrammer enumeration returned {count})")
        requested = serial_number.upper() if serial_number else None
        candidates = [p for p in probes[:count] if requested is None or
                      p.serial.decode("ascii", "replace").upper() == requested]
        if len(candidates) != 1:
            raise RuntimeError(f"Expected one ST-LINK matching the selector, found {len(candidates)}")
        params = DebugParameters.from_buffer_copy(candidates[0])
        params.port, params.mode, params.shared = 1, 1, 0  # SWD, HOTPLUG_MODE, exclusive
        status = self.dll.connectStLink(params)
        if status:
            raise OSError(f"ST-LINK SWD HotPlug failed ({status})")
        self.connected = True

    def read(self, address, size):
        p = ct.c_void_p()
        result = self.dll.readMemory(address, ct.byref(p), size)
        try:
            if result or not p:
                raise OSError(f"ST-LINK read at 0x{address:08X} failed ({result})")
            return ct.string_at(p, size)
        finally:
            if p:
                self.dll.freeLibraryMemory(p)

    def write(self, address, data):
        if not SRAM <= address < address+len(data) <= SRAM_END:
            raise ValueError("ST-LINK sweep writes must lie within SRAM")
        result = self.dll.writeMemory(address, ct.c_char_p(data), len(data))
        if result:
            raise OSError(f"ST-LINK SRAM write at 0x{address:08X} failed ({result})")

    def close(self):
        if self.connected:
            self.dll.disconnect()
            self.connected = False
        if self.listed:
            self.dll.deleteInterfaceList()
            self.listed = False
        self.dll_dir.close()


class Mailbox:
    def __init__(self, link, segments, address):
        self.link = link
        self.address = address
        self.pending_line = bytearray()
        self.received = bytearray()
        # No SRAM writes before complete comparison, including initial RAM data in flash.
        for base, data in segments:
            for offset in range(0, len(data), 8192):
                expected = data[offset:offset+8192]
                if link.read(base+offset, len(expected)) != expected:
                    raise RuntimeError(f"Target flash differs from ELF at block 0x{base+offset:08X}")
        header = link.read(address, 12)
        magic, request, ack = struct.unpack("<4sII", header)
        if magic != MAGIC or request != ack:
            raise RuntimeError("Mailbox not initialized, or an earlier command is still pending")
        self.sequence = ack

    def send_command(self, name):
        command = name.encode("ascii")
        if (not 0 < len(command) < 8 or any(c < 33 or c > 126 for c in command)
                or command.startswith(b"!")):
            raise ValueError("Invalid sweep command")
        # Publish the sequence last. A failed or timed-out command is never replayed.
        magic, request, ack = struct.unpack("<4sII", self.link.read(self.address, 12))
        if magic != MAGIC or request != ack or ack != self.sequence:
            raise RuntimeError("Mailbox sequence changed or a previous command is pending")
        sequence = (ack + 1) & 0xffffffff or 1
        self.link.write(self.address+12, command.ljust(8, b"\0"))
        self.link.write(self.address+4, struct.pack("<I", sequence))
        self.sequence = sequence
        deadline = time.monotonic() + 0.15
        while time.monotonic() < deadline:
            data = self.link.read(self.address, MAILBOX_BYTES)
            magic, request, ack = struct.unpack_from("<4sII", data)
            if magic != MAGIC or request != sequence:
                raise RuntimeError("Mailbox changed during command delivery")
            if ack == sequence:
                size, = struct.unpack_from("<I", data, 20)
                if size > MAILBOX_BYTES-24:
                    raise RuntimeError("Invalid response size in SWD1 mailbox")
                self.received.extend(data[24:24+size])
                return
            time.sleep(.001)
        raise TimeoutError(f"SWD1 command {name} unacknowledged after 150 ms")

    def write(self, data):
        self.pending_line.extend(data)
        while b"\n" in self.pending_line:
            end = self.pending_line.index(10)
            line = bytes(self.pending_line[:end])
            del self.pending_line[:end+1]
            if not line.startswith(b"!"):
                raise ValueError("Expected !COMMAND followed by newline")
            self.send_command(line[1:].decode("ascii"))
        return len(data)

    @property
    def in_waiting(self):
        return len(self.received)

    def read(self, size=1):
        answer = bytes(self.received[:size])
        del self.received[:size]
        return answer

    def close(self):
        self.link.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc_info):
        self.close()


def open_stlink(elf_path, *, serial_number=None, cube_bin=None):
    segments, address = elf_image(elf_path)
    link = CubeLink(cube_bin)
    try:
        link.connect(serial_number)
        return Mailbox(link, segments, address)
    except BaseException:
        link.close()
        raise
