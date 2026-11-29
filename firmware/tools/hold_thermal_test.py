#!/usr/bin/env python3
"""
Yeah Hand - thermal test of the holding phase with streamed ROS commands (manufacturer use).

Sends the same ROS command at a fixed rate (default 10 Hz, like a ROS driver) while the
hand holds an object, and every --info-every seconds reads the five servos with INFO:
temperature, load, current and torque limit (MaxT). In the holding phase MaxT must be the
preset HOLD_LOAD (80); a MaxT back at the working torque (330 / 300) means the repeated
commands keep the hand out of the holding phase. Everything is logged to a CSV file and a
summary is printed at the end (maximum temperature per servo, readings out of hold).

A lost link is logged, then the script reconnects, authenticates and goes on.
At the end the hand is opened (ROS 0 0 0 0 <thumb rotation>).

Usage (Linux, hand paired and bound with: sudo rfcomm bind 0 <hand BT address> 1):
  pip install pyserial
  python3 hold_thermal_test.py --port /dev/rfcomm0 --minutes 45
  (the password is asked without echo; or set the YH_PASSWORD environment variable)
Stop early with Ctrl+C: the summary is printed anyway.
"""

import argparse
import csv
import datetime
import getpass
import os
import sys
import time

import serial  # pyserial

from emc_endurance_test import Hand, now


def read_info(hand: Hand, servo_id: int, timeout: float = 1.0):
    """INFO <id> -> dict with P, L, V, T, M, C, MaxT (ints), or None."""
    hand.ser.reset_input_buffer()
    hand.ser.write(f"INFO {servo_id}\n".encode("ascii"))
    hand.ser.flush()
    deadline = time.time() + timeout
    while time.time() < deadline:
        raw = hand.ser.readline()
        text = raw.decode("ascii", errors="replace").strip() if raw else ""
        if text.startswith(f"ID:{servo_id},"):
            values = {}
            for part in text.split(","):
                key, _, val = part.strip().partition(":")
                try:
                    values[key] = int(val)
                except ValueError:
                    pass
            return values
    return None


def main() -> int:
    ap = argparse.ArgumentParser(description="Yeah Hand holding-phase thermal test with streamed ROS commands")
    ap.add_argument("--port", required=True, help="serial port of the hand (e.g. /dev/rfcomm0)")
    ap.add_argument("--minutes", type=float, default=45.0, help="test duration")
    ap.add_argument("--rate", type=float, default=10.0, help="ROS commands per second (0 = send once)")
    ap.add_argument("--ros", default="100 100 100 100 90", help="the five ROS factors of the grasp")
    ap.add_argument("--info-every", type=float, default=30.0, help="seconds between INFO readings")
    ap.add_argument("--stoponhit", choices=["on", "off"], default=None, help="set STOPONHIT before the test")
    ap.add_argument("--hold", type=int, default=80, help="expected hold torque (preset HOLD_LOAD)")
    ap.add_argument("--log", default=None, help="CSV log file (default: hold_test_<timestamp>.csv)")
    args = ap.parse_args()

    password = os.environ.get("YH_PASSWORD") or getpass.getpass("Hand password: ")
    ros_line = f"ROS {args.ros}"
    open_line = "ROS 0 0 0 0 " + args.ros.split()[-1]
    log_name = args.log or f"hold_test_{datetime.datetime.now():%Y%m%d_%H%M%S}.csv"

    hand = Hand(args.port, password)
    if not hand.connect():
        print("STOP: cannot connect or authenticate (paired? right port? right password?)", file=sys.stderr)
        return 1
    hand.command("TELEMETRY OFF", "OK TELEMETRY OFF")
    if args.stoponhit:
        hand.command(f"STOPONHIT {args.stoponhit.upper()}", "OK STOPONHIT")

    max_t = {i: -1 for i in range(1, 6)}
    out_of_hold = 0
    readings = 0
    link_losses = 0
    start = time.time()
    end = start + args.minutes * 60
    next_info = start + 5.0  # first reading after the grasp has settled
    period = 1.0 / args.rate if args.rate > 0 else None

    with open(log_name, "w", newline="", encoding="utf-8") as f:
        log = csv.writer(f)
        log.writerow(["time", "minute", "servo", "T", "L", "C", "MaxT", "P", "note"])
        print(f"{now()} start: {ros_line} at {args.rate} Hz for {args.minutes} min, log {log_name}")
        try:
            hand.ser.write((ros_line + "\n").encode("ascii"))
            while time.time() < end:
                try:
                    if period:
                        hand.ser.write((ros_line + "\n").encode("ascii"))
                    if time.time() >= next_info:
                        next_info += args.info_every
                        minute = (time.time() - start) / 60
                        row = []
                        for sid in range(1, 6):
                            v = read_info(hand, sid)
                            if v is None:
                                log.writerow([now(), f"{minute:.1f}", sid, "", "", "", "", "", "no reply"])
                                row.append(f"{sid}:--")
                                continue
                            readings += 1
                            max_t[sid] = max(max_t[sid], v.get("T", -1))
                            note = ""
                            if v.get("MaxT", 0) > args.hold:
                                out_of_hold += 1
                                note = "NOT IN HOLD"
                            log.writerow([now(), f"{minute:.1f}", sid, v.get("T"), v.get("L"), v.get("C"),
                                          v.get("MaxT"), v.get("P"), note])
                            row.append(f"{sid}:{v.get('T')}C/{v.get('MaxT')}")
                        f.flush()
                        print(f"{now()} min {minute:5.1f}  T/MaxT  " + "  ".join(row))
                    time.sleep(period if period else 0.5)
                except (serial.SerialException, OSError):
                    link_losses += 1
                    log.writerow([now(), "", "", "", "", "", "", "", "LINK LOST"])
                    print(f"{now()} link lost, reconnecting...")
                    while time.time() < end and not hand.connect():
                        time.sleep(5)
                    hand.command("TELEMETRY OFF", "OK TELEMETRY OFF")
        except KeyboardInterrupt:
            print("stopped by the user")
        try:
            hand.ser.write((open_line + "\n").encode("ascii"))
        except (serial.SerialException, OSError, AttributeError):
            pass

    print()
    print(f"Duration: {(time.time() - start) / 60:.1f} min, ROS rate {args.rate} Hz, link losses {link_losses}")
    print("Max temperature per servo: " + "  ".join(f"{s}:{t} C" for s, t in max_t.items()))
    print(f"Finger readings out of the holding phase (MaxT > {args.hold}): {out_of_hold} of {readings}")
    print(f"Log: {log_name}")
    hand.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
