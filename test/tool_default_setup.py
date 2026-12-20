#!/usr/bin/env python3

import argparse
import re
import sys

import serial

from device_under_test import DeviceUnderTest

# Tool to get the device back to default setup

# Serial number (N) of each known device, keyed by the unique ID (uid in the n reply).
# Tests overwrite the serial number, so this tool writes it back.
# A device not listed here gets NA123 only if no serial number is stored.
DEVICE_SERIALS = {
    "0x203532463032501900100040": b"3C01",
    "0x203532463032501800590038": b"3C02",
}

# Commands that restore the default setup, in the order they have to be sent.
# The startup mode is stored while the channel is open, so O comes before Q0
# and C closes the channel again afterwards.
DEFAULT_SETUP_COMMANDS = (
    (b"S4\r", "nominal bit rate"),
    (b"Y2\r", "data bit rate"),
    (b"Z0\r", "timestamp"),
    (b"W0\r", "filter mode"),
    (b"M00000000\r", "filter code"),
    (b"mFFFFFFFF\r", "filter mask (pass all)"),
    (b"O\r", "open channel"),
    (b"Q0\r", "startup mode"),
    (b"C\r", "close channel"),
)


def get_argparser():
    """Get argument parser for this script."""
    parser = argparse.ArgumentParser(
        description="Get the device back to the default setup."
    )
    parser.add_argument(
        "devicename",
        type=str,
        nargs="?",
        default=None,
        help="device name like COM9 or /dev/ttyACM0 (default: COM9 or /dev/ttyACM0)"
    )
    return parser


def send_expect_ok(dut, cmd, what):
    """Send one command and report whether the device acknowledged it."""
    dut.send(cmd)
    reply = dut.receive()
    if reply != b"\r":
        print(f"ERROR: {what} ({cmd!r}) returned {reply!r}", file=sys.stderr)
        return False
    return True


def restore_serial_number(dut):
    """Write the serial number of a known device back.

    Tests overwrite it, so it is restored from DEVICE_SERIALS. A device that
    is not listed gets NA123, but only when no serial number is stored at all.
    """
    dut.send(b"n\r")
    match = re.search(rb"uid=(0x[0-9A-F]+)", dut.receive())
    uid = match.group(1).decode() if match else None

    dut.send(b"N\r")
    serial_number = dut.receive()

    if uid in DEVICE_SERIALS:
        known = b"N" + DEVICE_SERIALS[uid] + b"\r"
        if serial_number == known:
            return True
        return send_expect_ok(dut, known, "serial number")

    print(f"NOTE: Unique ID {uid} is not listed in DEVICE_SERIALS")
    if serial_number == b"\a":
        return send_expect_ok(dut, b"NA123\r", "serial number")
    return True


def main():
    """Main function."""
    argparser = get_argparser()
    args = argparser.parse_args()

    dut = DeviceUnderTest()
    try:
        dut.open(port=args.devicename)
    except serial.SerialException as err:
        print(f"ERROR: Could not open device {args.devicename or '(OS default)'}",
              file=sys.stderr)
        print(err, file=sys.stderr)
        return 1

    try:
        dut.setup()

        if not restore_serial_number(dut):
            return 1

        for cmd, what in DEFAULT_SETUP_COMMANDS:
            if not send_expect_ok(dut, cmd, what):
                return 1
    finally:
        dut.close()

    print("Restored the default setup.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
