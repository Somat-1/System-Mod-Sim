#!/usr/bin/env python3
"""Minimal ESP32 stage terminal that never changes DTR or RTS.

Keys are forwarded immediately.  Ctrl+C aborts motion and Ctrl+] closes the
terminal.  Opening the tty with os.open avoids the modem-line transitions that
can wedge the ESP32-S3 USB-Serial/JTAG peripheral.
"""

import os
import select
import sys
import termios
import time
import tty


PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/cu.usbmodem3101"
QUIT = b"\x1d"


def open_serial() -> int:
    serial_fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(serial_fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CLOCAL | termios.CREAD
    attrs[3] = 0
    attrs[4] = termios.B115200
    attrs[5] = termios.B115200
    termios.tcsetattr(serial_fd, termios.TCSANOW, attrs)
    return serial_fd


def main() -> int:
    serial_fd = None

    stdin_fd = sys.stdin.fileno()
    saved = termios.tcgetattr(stdin_fd)
    tty.setraw(stdin_fd, termios.TCSANOW)
    output_attrs = termios.tcgetattr(stdin_fd)
    output_attrs[1] |= termios.OPOST | termios.ONLCR
    termios.tcsetattr(stdin_fd, termios.TCSANOW, output_attrs)

    print(f"Stage terminal — {PORT}")
    print("h = home | n = NEG end | p = POS end | e = opposite end")
    print("t = home + NEG-to-POS traverse | s = status | 0 = motor off")
    print("Ctrl+C = ABORT | Ctrl+] = close\n")

    try:
        opened_at = 0.0
        responsive = False
        while True:
            if serial_fd is None:
                try:
                    serial_fd = open_serial()
                    opened_at = time.monotonic()
                    responsive = False
                    os.write(serial_fd, b"s")
                    print(f"[connected to {PORT}; checking controller]")
                except OSError:
                    time.sleep(0.5)
                    continue

            watch = [stdin_fd, serial_fd]
            readable, _, _ = select.select(watch, [], [], 0.5)
            if serial_fd in readable:
                try:
                    data = os.read(serial_fd, 4096)
                except (BlockingIOError, OSError):
                    data = b""
                if not data:
                    os.close(serial_fd)
                    serial_fd = None
                    print("[controller disconnected; waiting to reconnect]")
                    continue
                responsive = True
                os.write(sys.stdout.fileno(), data)
            if stdin_fd in readable:
                key = os.read(stdin_fd, 1)
                if not key or key == QUIT:
                    break
                try:
                    os.write(serial_fd, key)
                except OSError:
                    os.close(serial_fd)
                    serial_fd = None

            # A wedged USB-Serial/JTAG endpoint stays present but never
            # answers. Reopen without changing modem lines until a physical
            # RESET makes the controller responsive again.
            if (serial_fd is not None and not responsive and
                    time.monotonic() - opened_at > 3.0):
                os.close(serial_fd)
                serial_fd = None
                print("[no response: press RESET; retrying automatically]")
    finally:
        termios.tcsetattr(stdin_fd, termios.TCSADRAIN, saved)
        if serial_fd is not None:
            os.close(serial_fd)
        print("\n[closed]")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
