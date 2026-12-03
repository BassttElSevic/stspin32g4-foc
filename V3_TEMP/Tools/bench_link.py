"""Select the serial or live ST-LINK connection for a bench command."""
from pathlib import Path


def add_link_arguments(parser, *, required=True):
    group = parser.add_mutually_exclusive_group(required=required)
    group.add_argument("port", nargs="?", help="serial port, e.g. COM6")
    group.add_argument("--stlink", type=Path, metavar="ELF",
                       help="use ST-LINK with the ELF matching the running mailbox firmware")


def open_bench_link(args, *, write_timeout):
    if args.stlink is not None:
        from swd_mailbox import open_stlink
        return open_stlink(args.stlink)
    try:
        import serial
    except ImportError as error:
        raise RuntimeError("Serial connections require pyserial") from error
    link = serial.Serial(port=None, baudrate=2_000_000, timeout=0, write_timeout=write_timeout)
    link.port, link.rts, link.dtr = args.port, False, False
    return link
