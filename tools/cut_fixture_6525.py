#!/usr/bin/env python3
"""Cut the NI USB-6525 test fixture from USBPcap captures of NI-DAQmx.

usage: cut_fixture_6525.py OUT.json NAME=PCAP:DEV ...

The 6525 needs no firmware, so a section is one capture's bulk traffic for
the unit (device address DEV in the capture), in capture order: the
messages on ep01 and the replies on ep81 (the capture reader is
cut_fixture.py's). The enumeration's standard requests are the host stack's
and are left out. No NI code is in any of it: the messages are the protocol,
the replies the unit's state.

The 2026-12-03 captures (README "NI USB-6525"; each capture's DAQmx calls in
its own log beside the pcap, not kept here):
    plug-in       01-reenumerate: NI-DAQmx's start of the unit after its
                  enumeration, then one DI task (start, one read)
    di-read       02-di-read: one DI task, five reads
    relay-writes  04-relay-writes: one DO task, 18 writes: each line on and
                  off in turn, then 0xA5, then all off
    clear         05-clear: a DO task started, read (no traffic), stopped and
                  cleared, then one DI read
03-relay-readback is empty (DAQmx answers a DO read from memory) and is not cut.
"""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from cut_fixture import packets  # noqa: E402


def events(path, dev):
    out = []
    for p in packets(path):
        if p["dev"] != dev or p["xfer"] != 3 or not p["payload"]:
            continue
        if p["ep"] == 0x01:
            out.append({"out": "ep01", "hex": p["payload"].hex()})
        elif p["ep"] == 0x81:
            out.append({"in": "ep81", "hex": p["payload"].hex()})
    return out


def main():
    if len(sys.argv) < 3:
        raise SystemExit(__doc__)
    fixture = {"about": "NI-DAQmx 20 and a USB-6525, cut by tools/cut_fixture_6525.py", "sections": {}}
    for arg in sys.argv[2:]:
        name, spec = arg.split("=", 1)
        path, dev = spec.rsplit(":", 1)
        fixture["sections"][name] = events(path, int(dev))
    with open(sys.argv[1], "w") as f:
        json.dump(fixture, f, indent=1)
        f.write("\n")
    for k, v in fixture["sections"].items():
        print("%-20s %d events" % (k, len(v)))


if __name__ == "__main__":
    main()
