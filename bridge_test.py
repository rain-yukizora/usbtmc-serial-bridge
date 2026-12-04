#!/usr/bin/env python3
"""USBTMC_Serial_Bridge check script (PyVISA).

Usage:
    pip install pyvisa          # plus a VISA library (NI-VISA etc.)
    python bridge_test.py               # local (CONV) checks only
    python bridge_test.py --instrument  # also query the instrument's *IDN?

The script looks for the bridge by its USB VID/PID (0xCAFE / 0x4022).
Local checks read the current serial settings, change the baud rate
to a different value and back (verifying both the query reply and
that the setting was actually applied), and read the error queue.
Nothing is forwarded to the instrument unless --instrument is given.
"""

import argparse
import sys

import pyvisa

BRIDGE_VID_PID = ("0xCAFE", "0x4022")


def find_bridge(rm):
    for res in rm.list_resources():
        if res.startswith("USB") and all(s in res for s in BRIDGE_VID_PID):
            return res
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--instrument", action="store_true",
                    help="also send *IDN? through to the serial instrument")
    ap.add_argument("--resource", default=None,
                    help="explicit VISA resource string (skip auto-detect)")
    args = ap.parse_args()

    rm = pyvisa.ResourceManager()
    resource = args.resource or find_bridge(rm)
    if not resource:
        print("Bridge not found (VID 0xCAFE / PID 0x4022). "
              "Connected resources:")
        for res in rm.list_resources():
            print("  ", res)
        return 1

    print("Opening:", resource)
    inst = rm.open_resource(resource)
    inst.timeout = 3000

    def q(cmd):
        ans = inst.query(cmd).strip()
        print(f"  {cmd:24s} -> {ans}")
        return ans

    print("Bridge identity / settings:")
    q("CONV:IDN?")
    summary = q("CONV:SER?")
    baud = int(q("CONV:SER:BAUD?"))
    parity = q("CONV:SER:PAR?")
    stop = q("CONV:SER:STOP?")
    assert summary == f"{baud},{parity},{stop}", "summary mismatch"

    print("Baud set/get round-trip (restores the original value):")
    other = 19200 if baud != 19200 else 9600
    inst.write(f"CONV:SER:BAUD {other}")
    got = int(inst.query("CONV:SER:BAUD?").strip())
    print(f"  set {other} -> read back {got}")
    assert got == other, "baud set failed"
    inst.write(f"CONV:SER:BAUD {baud}")
    assert int(inst.query("CONV:SER:BAUD?").strip()) == baud
    print(f"  restored to {baud}")

    print("Error queue after valid commands (expect no error):")
    q("CONV:ERR?")

    if args.instrument:
        print("Instrument through the bridge:")
        q("*IDN?")

    inst.close()
    print("OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
