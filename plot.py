#!/usr/bin/env python3
"""
Live plot of two motor values read from a serial device.

Expected input: one line per sample containing two numbers, separated by
a comma, space, tab or semicolon, e.g.:
    123.4,98.7
    123.4 98.7

Install dependencies:
    pip install pyserial matplotlib

Usage:
    python motor_plot.py
    python motor_plot.py --port /dev/ttyACM1 --baud 115200 --window 30
"""

import argparse
import re
import threading
import time
from collections import deque

import matplotlib.pyplot as plt
import matplotlib.animation as animation
import serial

NUMBER_RE = re.compile(r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?")


def parse_args():
    p = argparse.ArgumentParser(description="Plot two motor values from serial.")
    p.add_argument("--port", default="/dev/ttyACM1", help="serial port")
    p.add_argument("--baud", type=int, default=115200, help="baud rate")
    p.add_argument("--window", type=float, default=30.0,
                   help="seconds of history shown on the x axis (0 = show all)")
    p.add_argument("--csv", default=None, help="optional CSV file to log data to")
    p.add_argument("--quiet", action="store_true", help="disable debug prints")
    return p.parse_args()


def main():
    args = parse_args()

    def debug(msg):
        if not args.quiet:
            print(msg, flush=True)

    try:
        ser = serial.Serial(args.port, args.baud, timeout=1)
        debug(f"Opened {args.port} at {args.baud} baud")
    except serial.SerialException as e:
        raise SystemExit(f"Could not open {args.port}: {e}\n"
                         "Check the port name and that you have permission "
                         "(e.g. add your user to the 'dialout' group).")

    times, motor1, motor2 = deque(), deque(), deque()
    lock = threading.Lock()
    stop = threading.Event()
    t0 = time.time()

    csv_file = open(args.csv, "w") if args.csv else None
    if csv_file:
        csv_file.write("time_s,motor1,motor2\n")

    def reader():
        # Discard any partial line sitting in the buffer
        ser.reset_input_buffer()
        while not stop.is_set():
            try:
                raw = ser.readline()
            except serial.SerialException as e:
                debug(f"Serial error: {e}")
                break
            if not raw:
                debug("(timeout, no data received in the last second)")
                continue
            line = raw.decode("utf-8", errors="ignore").strip()
            debug(f"RAW: {raw!r}")
            nums = NUMBER_RE.findall(line)
            if len(nums) < 2:
                debug(f"SKIPPED (need 2 numbers, found {len(nums)}): {line!r}")
                continue  # ignore malformed / partial lines
            try:
                a, b = float(nums[0]), float(nums[1])
            except ValueError:
                debug(f"SKIPPED (could not convert to float): {nums}")
                continue
            t = time.time() - t0
            debug(f"t={t:8.3f}s  motor1={a}  motor2={b}")
            with lock:
                times.append(t)
                motor1.append(a)
                motor2.append(b)
                if args.window > 0:
                    while times and t - times[0] > args.window:
                        times.popleft()
                        motor1.popleft()
                        motor2.popleft()
            if csv_file:
                csv_file.write(f"{t:.4f},{a},{b}\n")

    threading.Thread(target=reader, daemon=True).start()

    fig, ax = plt.subplots()
    (line1,) = ax.plot([], [], label="Motor 1")
    (line2,) = ax.plot([], [], label="Motor 2")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Value")
    ax.set_title(f"Motor values from {args.port}")
    ax.grid(True)
    ax.legend(loc="upper left")

    def update(_frame):
        with lock:
            x = list(times)
            y1 = list(motor1)
            y2 = list(motor2)
        if not x:
            return line1, line2
        line1.set_data(x, y1)
        line2.set_data(x, y2)
        if args.window > 0:
            ax.set_xlim(max(0, x[-1] - args.window), max(args.window, x[-1]))
        else:
            ax.set_xlim(0, max(1, x[-1]))
        lo = min(min(y1), min(y2))
        hi = max(max(y1), max(y2))
        pad = (hi - lo) * 0.1 or 1
        ax.set_ylim(lo - pad, hi + pad)
        return line1, line2

    _ani = animation.FuncAnimation(fig, update, interval=50,
                                   blit=False, cache_frame_data=False)

    try:
        plt.show()
    finally:
        stop.set()
        ser.close()
        if csv_file:
            csv_file.close()


if __name__ == "__main__":
    main()
