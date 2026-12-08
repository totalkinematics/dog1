"""Raw serial port to the Teensy (decisions D2, D25)."""

from __future__ import annotations

import fcntl
import os
import termios
import tty
from pathlib import Path


def find_uart3() -> str:
    """The tty that dtoverlay=uart3 created, found by its device-tree node rather
    than a fixed /dev/ttyAMA number (the numbering depends on the overlays loaded)."""
    alias = Path("/proc/device-tree/aliases/uart3")
    if not alias.exists():
        raise FileNotFoundError("no uart3 alias: add dtoverlay=uart3 to /boot/firmware/config.txt and reboot")
    node = alias.read_bytes().rstrip(b"\0").decode()
    for tty_dir in sorted(Path("/sys/class/tty").glob("ttyAMA*")):
        of_node = tty_dir / "device" / "of_node"
        if of_node.exists() and os.path.realpath(of_node).endswith(node):
            return f"/dev/{tty_dir.name}"
    raise FileNotFoundError(f"no ttyAMA device for {node}")


def open_serial(path: str, baud: int) -> int:
    """Open a tty raw, exclusive (TIOCEXCL), and non-blocking at `baud`. Returns the file descriptor.
    A tty without that speed constant (a pty on macOS) keeps its own speed."""
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        if hasattr(termios, "TIOCEXCL"):
            fcntl.ioctl(fd, termios.TIOCEXCL)  # prevent a second opener (screen, minicom) splitting the stream
        tty.setraw(fd)
        attrs = termios.tcgetattr(fd)
        # Clear input/control flags Python 3.11's tty.setraw leaves untouched or a prior program set (PI-MIN-3).
        attrs[0] &= ~(
            termios.IGNBRK | termios.IGNPAR | termios.PARMRK | termios.INLCR | termios.IGNCR
            | termios.IXANY | termios.IXOFF
        )
        attrs[2] &= ~(getattr(termios, "CRTSCTS", 0) | termios.CSTOPB)
        attrs[2] |= termios.CLOCAL | termios.CREAD
        speed = getattr(termios, f"B{baud}", None)
        if speed is not None:
            attrs[4] = attrs[5] = speed
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        termios.tcflush(fd, termios.TCIOFLUSH)  # drop bytes queued under previous termios settings
    except Exception:
        os.close(fd)
        raise
    return fd
