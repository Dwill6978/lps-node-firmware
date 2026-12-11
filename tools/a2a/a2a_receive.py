#!/usr/bin/env python3
"""
Receive anchor-to-anchor distances forwarded by Crazyflie firmware.

Firmware change adds a CRTP packet on:
  port    = CRTP_PORT_LOCALIZATION (0x06)
  channel = 1 (GENERIC_TYPE in firmware implementation)
  data[0] = 12 (LPS_A2A_DISTANCE_STREAM)
  then repeated items: srcId (u8), dstId (u8), distanceMm (u16 little endian)

This script prints: A2A <src> <dst> <mm>
"""

import argparse
import csv
import struct
import sys
import time
from datetime import datetime

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie


CRTP_PORT_LOCALIZATION = 0x06
CRTP_CHANNEL_GENERIC = 0x01
LPS_A2A_DISTANCE_STREAM = 12


csv_writer = None
csv_file = None


def on_packet(pk):
    # pk is a cflib.crtp.crtpstack.CrtpPacket
    if pk.port != CRTP_PORT_LOCALIZATION:
        return
    if pk.channel != CRTP_CHANNEL_GENERIC:
        return
    if not pk.data or pk.data[0] != LPS_A2A_DISTANCE_STREAM:
        return

    payload = bytes(pk.data[1:])
    # entries are 4 bytes each
    n = len(payload) // 4
    for i in range(n):
        src, dst, mm = struct.unpack_from("<BBH", payload, i * 4)
        print(f"A2A {src} {dst} {mm}")
        if csv_writer is not None:
            csv_writer.writerow([datetime.now().isoformat(timespec="milliseconds"),
                                 src, dst, mm])
            csv_file.flush()


def main():
    global csv_writer, csv_file

    parser = argparse.ArgumentParser(
        description="Receive A2A distances from Crazyflie and optionally log to CSV.")
    parser.add_argument("uri",
                        help="Crazyradio URI, e.g. radio://0/80/2M/E7E7E7E7E7")
    parser.add_argument("--csv", metavar="FILE", default=None,
                        help="Path to CSV file to append measurements to.")
    args = parser.parse_args()

    uri = args.uri

    if args.csv:
        # Append mode: keep a long-running log across multiple sessions.
        # Write header only when creating a new file.
        import os
        new_file = not os.path.exists(args.csv) or os.path.getsize(args.csv) == 0
        csv_file = open(args.csv, "a", newline="")
        csv_writer = csv.writer(csv_file)
        if new_file:
            csv_writer.writerow(["timestamp", "src_id", "dst_id", "distance_mm"])
            csv_file.flush()
        print(f"Logging to {args.csv}")

    cflib.crtp.init_drivers(enable_debug_driver=False)

    cf = Crazyflie(rw_cache="./cache")
    cf.add_port_callback(CRTP_PORT_LOCALIZATION, on_packet)

    with SyncCrazyflie(uri, cf=cf):
        # Enable streaming in firmware (param added: locSrv.enA2AStream)
        try:
            from cflib.crazyflie.param import ParamTocElement  # noqa: F401
            cf.param.set_value("locSrv.enA2AStream", "1")
        except Exception:
            # If param subsystem not ready yet, still keep receiving
            pass

        print("Listening for A2A packets... Ctrl+C to stop.")
        try:
            while True:
                time.sleep(1)
        finally:
            if csv_file is not None:
                csv_file.close()


if __name__ == "__main__":
    raise SystemExit(main())

