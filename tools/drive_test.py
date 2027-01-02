#!/usr/bin/env python3
"""Drive the main firmware from a laptop over USB, without ROS. Keep the wheels off the ground.

    pip3 install pyserial
    python3 tools/drive_test.py PORT watch
    python3 tools/drive_test.py PORT drive --speed 0.2 --seconds 3
    python3 tools/drive_test.py PORT timeout

PORT looks like /dev/cu.usbmodem1101 on a Mac or /dev/ttyACM0 on Linux. Ctrl-C stops the robot.
"""
import argparse
import struct
import sys
import time

import serial

MAX_SPEED = 0.3     # m/s
MAX_TURN = 1.0      # rad/s
CMD_VEL_ID = 100    # rosserial numbers subscribers from 100, and the firmware has one
TIME_ID = 10
STATES = {0: "WAITING for both IR sensors under 15 cm", 1: "READY", 2: "EDGE: stopped",
          3: "EDGE: backing up by itself", 4: "EDGE: moving forward by itself"}


class Robot:
    def __init__(self, port):
        self.link = serial.Serial(port, 115200, timeout=0.01, write_timeout=1)
        self.buffer = b""
        self.status_id = None
        self.status = None
        self.status_count = 0

    def send(self, topic, data=b""):
        size = struct.pack("<H", len(data))
        body = struct.pack("<H", topic) + data
        self.link.write(b"\xff\xfe" + size + bytes([255 - sum(size) % 256])
                        + body + bytes([255 - sum(body) % 256]))

    def drive(self, speed, turn):
        self.send(CMD_VEL_ID, struct.pack("<6d", speed, 0, 0, 0, 0, turn))

    def frames(self):
        self.buffer += self.link.read(4096)
        while True:
            start = self.buffer.find(b"\xff\xfe")
            if start < 0:
                self.buffer = self.buffer[-1:]
                return
            self.buffer = self.buffer[start:]
            if len(self.buffer) < 7:
                return
            size = struct.unpack_from("<H", self.buffer, 2)[0]
            if sum(self.buffer[2:5]) % 256 != 255 or size > 2048:
                self.buffer = self.buffer[1:]
                continue
            if len(self.buffer) < size + 8:
                return
            body = self.buffer[5:size + 8]
            if sum(body) % 256 != 255:
                self.buffer = self.buffer[1:]
                continue
            self.buffer = self.buffer[size + 8:]
            yield struct.unpack_from("<H", body)[0], body[2:-1]

    def poll(self):
        for topic, data in self.frames():
            if topic == TIME_ID:
                now = time.time()
                self.send(TIME_ID, struct.pack("<2I", int(now), int(now % 1 * 1e9)))
            elif topic == 0:    # the robot describing one of the topics it publishes
                name_size = struct.unpack_from("<I", data, 2)[0]
                if data[6:6 + name_size] == b"botstatus":
                    self.status_id = struct.unpack_from("<H", data)[0]
            elif topic == self.status_id and len(data) == 41:
                self.status = struct.unpack("<B10f", data)
                self.status_count += 1

    def connect(self):
        print("Connecting. Opening the port restarts the Mega, so this takes a few seconds.")
        end = time.time() + 15
        last_ask = 0
        while time.time() < end:
            if self.status_id is None and time.time() - last_ask > 1:
                last_ask = time.time()
                self.send(0)
            self.poll()
            if self.status:
                return
        sys.exit("No answer. Check the port, that the main firmware is loaded, and that the IMU is connected "
                 "(the firmware stops at startup without it).")

    def show(self):
        state, front, rear, right, left, _, _, _, vx, vy, turn = self.status
        # The firmware reports velocity along the map axes, so this is speed without a direction
        speed = (vx * vx + vy * vy) ** 0.5
        print("%-40s IR front %3.0f rear %3.0f cm | wheel command right %+.2f left %+.2f m/s"
              " | measured speed %.2f m/s | zVel_rps %+.2f"
              % (STATES.get(state, state), front, rear, right, left, speed, turn))

    def run(self, seconds, command=None, until=None):
        """Send a command 20 times a second (or nothing) while printing each status. True if until() was met."""
        end = time.time() + seconds
        next_send = 0
        shown = self.status_count
        while time.time() < end:
            if command and time.time() >= next_send:
                next_send = time.time() + 0.05
                self.drive(*command)
            self.poll()
            if self.status_count != shown:
                shown = self.status_count
                self.show()
                if until and until():
                    return True
        return False

    def stop(self):
        for _ in range(5):
            self.drive(0, 0)
            time.sleep(0.05)

    def wheels_commanded(self):
        return abs(self.status[3]) > 0.001 or abs(self.status[4]) > 0.001


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("port")
    parser.add_argument("action", choices=["watch", "drive", "timeout"])
    parser.add_argument("--speed", type=float, default=0.0, help="m/s, forward is positive, limit %.1f" % MAX_SPEED)
    parser.add_argument("--turn", type=float, default=0.0, help="rad/s, left is positive, limit %.1f" % MAX_TURN)
    parser.add_argument("--seconds", type=float, default=3.0)
    args = parser.parse_args()
    if not (abs(args.speed) <= MAX_SPEED and abs(args.turn) <= MAX_TURN):
        parser.error("speed or turn is over the limit")

    robot = Robot(args.port)
    try:
        robot.connect()
        if args.action == "watch":
            robot.run(float("inf"))
            return
        if robot.status[0] != 1 and not robot.run(5, until=lambda: robot.status[0] == 1):
            sys.exit("Not ready, so nothing was sent. Put something under 15 cm from both IR sensors.")
        if args.action == "drive":
            robot.run(args.seconds, (args.speed, args.turn))
            return
        print("Driving at 0.2 m/s, then going silent. The robot should stop by itself.")
        robot.run(2, (0.2, 0.0))
        if not robot.wheels_commanded():
            sys.exit("The wheels were never commanded, so this proves nothing. Check the state above.")
        silent = time.time()
        print("--- silent now ---")
        if robot.run(3, until=lambda: not robot.wheels_commanded()):
            print("PASS: stop seen %.1f s after the last command (status arrives 4 times a second)"
                  % (time.time() - silent))
        else:
            sys.exit("FAIL: still driving after 3 s. Turn off the power switch.")
    except KeyboardInterrupt:
        print("Stopping")
    except serial.SerialException as error:
        print("USB problem: %s" % error)
    finally:
        try:
            robot.stop()
        except serial.SerialException:
            print("Lost the USB link. The robot should stop by itself. If not, use the power switch.")


if __name__ == "__main__":
    main()
