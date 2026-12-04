#!/usr/bin/env python3
"""Ask PX4 whether a number is prime, over MAVLink.

Usage:
    python3 ask_prime.py <port or udp url> <number>

Examples:
    python3 ask_prime.py /dev/ttyACM0 97             # flight controller on USB
    python3 ask_prime.py udpin:0.0.0.0:14550 97      # PX4 that sends MAVLink to UDP port 14550

Run ./make_dialect.sh once first: it writes ubicoders_msgs.py, which this script imports.
"""

import os
import sys
import time

# The ubicoders messages have IDs above 255, so they only exist in MAVLink 2.
os.environ["MAVLINK20"] = "1"

from pymavlink import mavutil  # noqa: E402

try:
    import ubicoders_msgs  # noqa: E402
except ImportError:
    sys.exit("ubicoders_msgs.py not found: run ./make_dialect.sh first")

# Make pymavlink use our dialect (common messages plus the two ubicoders messages).
mavutil.mavlink = ubicoders_msgs
mavutil.current_dialect = "ubicoders_msgs"

TIMEOUT_S = 5.0


def main():
    if len(sys.argv) != 3:
        print(__doc__)
        return 1

    device = sys.argv[1]
    number = int(sys.argv[2])

    # open the serial port or UDP socket
    conn = mavutil.mavlink_connection(device, baud=57600)

    # wait until PX4 is heard, so we know the link works (and, for UDP, where to send)
    print("waiting for a heartbeat from PX4 ...")
    if conn.wait_heartbeat(timeout=TIMEOUT_S) is None:
        print("no heartbeat from PX4")
        return 1
    print(f"heartbeat from system {conn.target_system}")

    # send the question
    conn.mav.ubicoders_prime_request_send(number)
    print(f"sent UBICODERS_PRIME_REQUEST number={number}")

    # wait for the answer for the same number
    deadline = time.time() + TIMEOUT_S
    while time.time() < deadline:
        msg = conn.recv_match(type="UBICODERS_PRIME_RESULT", blocking=True, timeout=1.0)
        if msg is None or msg.number != number:
            continue
        if msg.is_prime:
            print(f"{number} is prime")
        else:
            print(f"{number} is not prime")
        return 0

    print("no UBICODERS_PRIME_RESULT from PX4")
    return 1


if __name__ == "__main__":
    sys.exit(main())
