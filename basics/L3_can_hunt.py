#!/usr/bin/env python3
"""SCUTTLE obstacle avoidance, periodic color search, and can approach.

Run from this repository's basics directory. See CAN_HUNT_README.md.
Angles: robot front/camera = 0; left = positive; rear LIDAR yaw = pi.
The rear-mounted 270-degree scanner cannot see directly forward. Therefore
roaming starts with a 90-degree look-ahead and return turn. Subsequent
camera sweeps also refresh the obstacle map. This observes STATIC obstacles;
it cannot provide live front coverage.
"""
import argparse
from dataclasses import dataclass
import math
import socket
import threading
import time

import cv2
import numpy as np

# EDIT THESE TO MATCH THE ACTUAL ROBOT, INCLUDING THE ARM.
LIDAR_X_M = -0.15             # LIDAR position relative to wheel-axis center.
LIDAR_Y_M = 0.0              # Positive left.
LIDAR_YAW_RAD = math.pi      # Sensor zero points out the BACK.
FRONT_EXTENT_M = 0.30        # Wheel-axis center to foremost robot/arm point.
HALF_WIDTH_M = 0.23          # Include the arm if wider than the chassis.
SPIN_RADIUS_M = 0.40         # Radius swept by the ENTIRE robot and arm.
CAMERA_TO_FRONT_M = 0.0      # Foremost robot point ahead of camera lens.
CAN_WIDTH_M = 0.066          # Assumed full width of a standard soda can.
CAMERA_HFOV_RAD = 1.0        # Repository's estimate; measure for better ranging.

SEARCH_INTERVAL_S = 5.0
STOP_GAP_M = 0.300
STOP_TOLERANCE_M = 0.025
STEP_M = 0.08               # Recheck look-ahead after at most 80 mm.
DRIVE_SPEED_M_S = 0.10
TURN_SPEED_RAD_S = 0.55
MIN_TURN_RAD_S = 0.35       # Helps overcome the lab motors' low-speed deadband.
AVOID_GAP_M = 0.45
SCAN_MAX_AGE_S = 0.6
FRAME_MAX_AGE_S = 0.6
LOOKAHEAD_MAX_AGE_S = 12.0
WIDTH, HEIGHT = 320, 240
LOOP_S = 0.05


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def focal_px():
    return WIDTH / (2 * math.tan(CAMERA_HFOV_RAD / 2))


def lidar_points(ranges, angles_deg):
    """Raw sensor polar coordinates -> robot x-forward/y-left, in meters."""
    ranges, angles = np.asarray(ranges), np.radians(angles_deg)
    good = np.isfinite(ranges) & (ranges >= 0.08) & (ranges <= 25.0)
    theta = angles[good] + LIDAR_YAW_RAD
    return np.column_stack((LIDAR_X_M + ranges[good] * np.cos(theta),
                            LIDAR_Y_M + ranges[good] * np.sin(theta))), theta


def to_world(points, pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return points @ np.array([[c, s], [-s, c]]) + [x, y]


def to_body(points, pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return (points - [x, y]) @ np.array([[c, -s], [s, c]])


@dataclass
class Target:
    box: tuple
    hue: float
    area: float

    @property
    def bearing(self):
        x, _, w, _ = self.box
        return -math.atan((x + w / 2 - WIDTH / 2) / focal_px())

    @property
    def gap(self):
        # Pinhole estimate to the front of robot, not a measured LIDAR range.
        return focal_px() * CAN_WIDTH_M / self.box[2] - CAMERA_TO_FRONT_M


def detect_can(frame, color="bright", locked_hue=None):
    """HSV + upright shape heuristic; this is NOT semantic can recognition."""
    hsv = cv2.cvtColor(cv2.resize(frame, (WIDTH, HEIGHT)), cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 90, 80), (179, 255, 255))
    hue = hsv[:, :, 0]
    if color == "red":
        mask[(hue > 12) & (hue < 168)] = 0
    elif color == "blue":
        mask[(hue < 95) | (hue > 130)] = 0
    elif color == "green":
        mask[(hue < 35) | (hue > 90)] = 0
    elif color == "yellow":
        mask[(hue < 16) | (hue > 35)] = 0
    if locked_hue is not None:
        delta = np.abs(hue.astype(float) - locked_hue)
        mask[np.minimum(delta, 180 - delta) > 18] = 0
    kernel = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    contours = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                               cv2.CHAIN_APPROX_SIMPLE)[-2]
    candidates = []
    for contour in contours:
        x, y, w, h = cv2.boundingRect(contour)
        area = cv2.contourArea(contour)
        if (area < 80 or not 1.2 <= h / max(w, 1) <= 3.2
                or area / (w * h) < 0.45 or w < 5
                or x <= 1 or y <= 1 or x + w >= WIDTH - 1 or y + h >= HEIGHT - 1):
            continue
        pixels = hue[y:y+h, x:x+w][mask[y:y+h, x:x+w] > 0]
        # Circular mean handles red spanning the 179/0 hue boundary.
        circular = pixels.astype(float) * math.pi / 90
        mean_hue = (math.atan2(np.sin(circular).mean(),
                              np.cos(circular).mean()) * 90 / math.pi) % 180
        candidates.append(Target((x, y, w, h), mean_hue, area))
    return max(candidates, key=lambda t: t.area) if candidates else None


class Camera:
    def __init__(self, source):
        self.cap = cv2.VideoCapture(int(source) if source.isdigit() else source)
        if not self.cap.isOpened():
            self.cap.release()
            raise RuntimeError("Camera did not open. Check --camera and MJPG-Streamer.")
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.lock = threading.Lock()
        self.frame, self.stamp, self.sequence = None, 0.0, 0
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()

    def _read(self):
        while not self.stop_event.is_set():
            ok, frame = self.cap.read()
            if not ok:
                return
            with self.lock:
                self.frame, self.stamp = frame, time.monotonic()
                self.sequence += 1

    def get(self):
        with self.lock:
            if self.frame is None or time.monotonic() - self.stamp > FRAME_MAX_AGE_S:
                raise RuntimeError("Camera frames stopped or became stale.")
            return self.frame.copy(), self.sequence

    def close(self):
        self.stop_event.set()
        # Do not release a VideoCapture while a background read is using it.
        self.thread.join(timeout=1)
        if not self.thread.is_alive():
            self.cap.release()


class LidarFeed:
    """Reuse the lab's connection/decoder, add timestamps and bounded cleanup."""
    def __init__(self, ip=None):
        import L1_lidar as lab_lidar
        self.lab = lab_lidar
        self.sensor = lab_lidar.Lidar(IP=ip) if ip else lab_lidar.Lidar()
        self.lock = threading.Lock()
        self.points, self.directions, self.stamp = None, None, 0.0
        self.error = None
        self.stop_event = threading.Event()
        self.sensor.connect()
        if not hasattr(self.sensor, "datagrams_generator"):
            self.sensor.lidar.close()
            raise RuntimeError("LIDAR connection failed. Check --lidar-ip.")
        self.sensor.lidar.settimeout(0.2)
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()

    def _read(self):
        buffer = b""
        try:
            while not self.stop_event.is_set():
                try:
                    chunk = self.sensor.lidar.recv(8192)
                except socket.timeout:
                    continue
                if not chunk:
                    raise RuntimeError("LIDAR socket closed.")
                buffer += chunk
                if len(buffer) > 65536:
                    raise RuntimeError("Invalid LIDAR datagram stream.")
                while b"\x03" in buffer:
                    packet, buffer = buffer.split(b"\x03", 1)
                    if b"\x02" not in packet:
                        continue
                    decoded = self.lab.decode_datagram(packet.rsplit(b"\x02", 1)[1])
                    if decoded is None:
                        continue
                    if len(decoded["Data"]) != len(self.sensor.angles):
                        raise RuntimeError("LIDAR resolution differs from L1_lidar.py.")
                    points, directions = lidar_points(decoded["Data"], self.sensor.angles)
                    if len(points) < 20:
                        raise RuntimeError("Too few valid LIDAR returns.")
                    with self.lock:
                        self.points, self.directions = points, directions
                        self.stamp = time.monotonic()
        except Exception as exc:
            self.error = exc

    def get(self):
        if self.error:
            raise RuntimeError("LIDAR failed: " + str(self.error))
        with self.lock:
            if self.points is None or time.monotonic() - self.stamp > SCAN_MAX_AGE_S:
                raise RuntimeError("LIDAR scan is missing or stale.")
            return self.points.copy(), self.directions.copy(), self.stamp

    def close(self):
        self.stop_event.set()
        try:
            self.sensor.lidar.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.sensor.lidar.close()
        self.thread.join(timeout=1)


class Drive:
    """Lab motor/kinematics API, encoder odometry, and a command watchdog."""
    def __init__(self):
        import L1_encoder as enc
        import L2_inverse_kinematics as ik
        import L2_speed_control as sc
        self.enc, self.ik, self.sc = enc, ik, sc
        self.lock = threading.Lock()
        self.pose = np.zeros(3)
        self.command, self.deadline = (0.0, 0.0), 0.0
        self.error = None
        self.stop_event = threading.Event()
        self.sc.driveOpenLoop(np.zeros(2))
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _positions(self):
        # L1_encoder.singleReading suppresses I2C errors and returns 0. Read
        # strictly here so an I2C error stops motion rather than faking odometry.
        angles = []
        for address in (self.enc.encL, self.enc.encR):
            high, low = self.enc.bus.read_i2c_block_data(address, 0xFE, 2)
            angles.append(((high << 6) | (low & 0x3F)) * 360 / 16384)
        return np.array([360 - angles[0], angles[1]])

    def _run(self):
        try:
            previous = self._positions()
            last = time.monotonic()
            while not self.stop_event.wait(LOOP_S):
                positions = self._positions()
                now = time.monotonic()
                delta = (positions - previous + 180) % 360 - 180
                if now - last > 0.25 or np.any(np.abs(delta) > 100):
                    raise RuntimeError("Encoder timing/jump error.")
                previous, last = positions, now
                # Same geometry and 0.5 shaft-to-wheel ratio as L2_kinematics.
                travel = np.radians(delta) * 0.5 * self.ik.R
                distance = (travel[0] + travel[1]) / 2
                rotation = (travel[1] - travel[0]) / (2 * self.ik.L)
                with self.lock:
                    middle = self.pose[2] + rotation / 2
                    self.pose += [distance * math.cos(middle),
                                  distance * math.sin(middle), rotation]
                    v, w = self.command if now <= self.deadline else (0.0, 0.0)
                self.sc.driveOpenLoop(self.ik.getPdTargets(np.array([v, w])))
        except Exception as exc:
            self.error = exc
        finally:
            self.sc.driveOpenLoop(np.zeros(2))

    def set(self, v=0.0, w=0.0):
        if self.error:
            raise RuntimeError("Drive failed: " + str(self.error))
        with self.lock:
            self.command = (v, w)
            self.deadline = time.monotonic() + 0.25

    def position(self):
        if self.error:
            raise RuntimeError("Drive failed: " + str(self.error))
        with self.lock:
            return self.pose.copy()

    def close(self):
        self.stop_event.set()
        self.thread.join(timeout=1)
        self.sc.driveOpenLoop(np.zeros(2))


@dataclass
class LookAhead:
    points: np.ndarray
    stamp: float

    def body(self, pose):
        if time.monotonic() - self.stamp > LOOKAHEAD_MAX_AGE_S:
            raise RuntimeError("Look-ahead observation expired; stopped.")
        return to_body(self.points, pose)

    def gap(self, pose):
        points = self.body(pose)
        lane = points[(points[:, 0] > 0) &
                      (np.abs(points[:, 1]) < HALF_WIDTH_M + 0.05)]
        return float(lane[:, 0].min() - FRONT_EXTENT_M) if len(lane) else math.inf

    def turn_direction(self, pose):
        points = self.body(pose)
        angles = np.arctan2(points[:, 1], points[:, 0])
        scores = []
        for side in (1, -1):
            selected = points[(side * angles > 0.2) & (side * angles < 1.8)]
            scores.append(float(np.linalg.norm(selected, axis=1).min())
                          if len(selected) else 0.0)
        return 1 if scores[0] >= scores[1] else -1

    def target_gap(self, pose, target):
        """Use range near target bearing only when consistent with vision."""
        points = self.body(pose)
        angles = np.arctan2(points[:, 1], points[:, 0])
        half_angle = math.atan(target.box[2] / (2 * focal_px()))
        selected = points[(points[:, 0] > 0) &
                          (np.abs(angles - target.bearing) < max(0.025, half_angle))]
        if len(selected):
            gap = float(selected[:, 0].min() - FRONT_EXTENT_M)
            if abs(gap - target.gap) < max(0.12, 0.3 * target.gap):
                return gap
        return None


class SearchDue(Exception):
    pass


class Hunter:
    def __init__(self, drive, lidar, camera, color, preview=False):
        self.drive, self.lidar, self.camera = drive, lidar, camera
        self.color, self.preview = color, preview

    def check(self, deadline=math.inf):
        # Stop for sensor/drive failures even during a turn.
        self.drive.position()
        points, _, _ = self.lidar.get()
        self.camera.get()
        if np.any(np.linalg.norm(points, axis=1) < SPIN_RADIUS_M):
            self.drive.set()
            raise RuntimeError("Obstacle inside the robot/arm swept radius. Stopped.")
        if time.monotonic() >= deadline:
            self.drive.set()
            raise SearchDue()

    def target(self, locked_hue=None):
        frame, sequence = self.camera.get()
        target = detect_can(frame, self.color, locked_hue)
        if self.preview:
            image = cv2.resize(frame, (WIDTH, HEIGHT))
            if target:
                x, y, w, h = target.box
                cv2.rectangle(image, (x, y), (x+w, y+h), (0, 255, 0), 2)
                cv2.putText(image, "vision %.0f mm" % (target.gap * 1000),
                            (5, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            cv2.imshow("Can search (q stops)", image)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                raise KeyboardInterrupt()
        return target, sequence

    def settle(self, seconds=0.2, deadline=math.inf):
        self.drive.set()
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.check(deadline)
            time.sleep(LOOP_S)

    def turn(self, angle, deadline=math.inf):
        goal = self.drive.position()[2] + angle
        timeout = time.monotonic() + 2.5 * abs(angle) / TURN_SPEED_RAD_S + 3
        while True:
            self.check(deadline)
            error = goal - self.drive.position()[2]
            if abs(error) < 0.035:
                break
            if time.monotonic() > timeout:
                raise RuntimeError("Turn stalled; check motors and encoders.")
            speed = math.copysign(min(TURN_SPEED_RAD_S, max(MIN_TURN_RAD_S, abs(error))), error)
            self.drive.set(0, speed)
            time.sleep(LOOP_S)
        self.settle(deadline=deadline)

    def peek(self, deadline=math.inf):
        print("LOOK AHEAD: turn left 90 degrees, scan, return")
        self.settle(deadline=deadline)
        initial_pose = self.drive.position()
        original, _, _ = self.lidar.get()
        original = to_world(original, initial_pose)
        self.turn(math.pi / 2, deadline)
        # Require a scan actually acquired after settling at the peek heading.
        after = time.monotonic()
        while True:
            self.check(deadline)
            points, directions, stamp = self.lidar.get()
            if stamp > after:
                break
            time.sleep(LOOP_S)
        pose = self.drive.position()
        front_rays = (directions + pose[2] - initial_pose[2] + math.pi) % (2*math.pi) - math.pi
        if np.count_nonzero(np.abs(front_rays) < math.radians(30)) < 10:
            raise RuntimeError("LIDAR did not observe the intended forward sector.")
        observation = LookAhead(np.vstack((original, to_world(points, pose))), stamp)
        self.turn(initial_pose[2] - self.drive.position()[2], deadline)
        return observation

    def forward_step(self, distance, observation, deadline=math.inf, hue=None):
        start = self.drive.position()
        direction = np.array([math.cos(start[2]), math.sin(start[2])])
        timeout = time.monotonic() + distance / DRIVE_SPEED_M_S * 4 + 2
        try:
            while True:
                self.check(deadline)
                pose = self.drive.position()
                if np.dot(pose[:2] - start[:2], direction) >= distance:
                    return
                if observation.gap(pose) <= STOP_GAP_M:
                    return
                if time.monotonic() > timeout:
                    raise RuntimeError("Forward movement stalled; stopped.")
                yaw_error = wrap(start[2] - pose[2])
                if hue is not None:
                    target, _ = self.target(hue)
                    # Do not continue toward an old target or an oversized image.
                    if target is None or abs(target.bearing) > 0.12 or target.gap <= STOP_GAP_M:
                        return
                    yaw_error = target.bearing
                self.drive.set(DRIVE_SPEED_M_S, float(np.clip(yaw_error, -0.2, 0.2)))
                time.sleep(LOOP_S)
        finally:
            self.drive.set()
        
    def search(self):
        print("SEARCH: stop forward travel and spin, looking for a colored can")
        self.settle()
        start = self.drive.position()[2]
        timeout = time.monotonic() + 2.5 * 2*math.pi / TURN_SPEED_RAD_S + 3
        previous, hits, sequence = None, 0, -1
        snapshots, last_stamp = [], -1.0
        try:
            while self.drive.position()[2] - start < 2*math.pi:
                self.check()
                points, _, stamp = self.lidar.get()
                if stamp > last_stamp + 0.15:
                    snapshots.append((stamp, to_world(points, self.drive.position())))
                    snapshots = [(t, p) for t, p in snapshots if stamp-t < 8]
                    last_stamp = stamp
                target, new_sequence = self.target()
                if new_sequence != sequence:
                    sequence = new_sequence
                    same = (previous is not None and target is not None and
                            abs(wrap((target.hue-previous.hue)*math.pi/90)) < 0.35 and
                            abs(target.bearing-previous.bearing) < 0.2)
                    hits = hits + 1 if same else (1 if target else 0)
                    previous = target
                    if hits >= 3:
                        print("CAN CANDIDATE: three consistent camera frames")
                        return target
                if time.monotonic() > timeout:
                    raise RuntimeError("Search spin stalled.")
                self.drive.set(0, TURN_SPEED_RAD_S)
                time.sleep(LOOP_S)
            print("No can detected; resume obstacle avoidance")
            self.search_observation = LookAhead(
                np.vstack([points for _, points in snapshots]), time.monotonic())
            return None
        finally:
            self.drive.set()

    def approach(self, found):
        print("APPROACH: center the camera target and aim for a 300 mm front gap")
        hue, timeout = found.hue, time.monotonic() + 180
        lost_since, centered_hits, last_sequence = None, 0, -1
        while time.monotonic() < timeout:
            self.check()
            target, sequence = self.target(hue)
            if target is None:
                self.drive.set()
                lost_since = lost_since or time.monotonic()
                if time.monotonic() - lost_since > 1.0:
                    print("Target lost; return to search")
                    return False
                time.sleep(LOOP_S)
                continue
            lost_since = None
            if abs(target.bearing) > 0.045:
                centered_hits = 0
                self.drive.set(0, math.copysign(
                    min(TURN_SPEED_RAD_S, max(MIN_TURN_RAD_S, abs(target.bearing))), target.bearing))
                time.sleep(LOOP_S)
                continue
            self.drive.set()
            if sequence != last_sequence:
                centered_hits += 1
                last_sequence = sequence
            if centered_hits < 3:
                time.sleep(LOOP_S)
                continue
            observation = self.peek()
            target, _ = self.target(hue)
            if target is None:
                print("Target lost after look-ahead; return to search")
                return False
            if abs(target.bearing) > 0.08:
                centered_hits = 0
                continue
            pose = self.drive.position()
            measured = observation.target_gap(pose, target)
            gap = measured if measured is not None else target.gap
            source = "LIDAR/vision association" if measured is not None else "vision estimate"
            print("Target front gap: %.0f mm (%s)" % (1000*gap, source))
            if gap <= STOP_GAP_M + STOP_TOLERANCE_M:
                self.drive.set()
                print("ARRIVED: motors stopped.")
                return True
            clear_gap = observation.gap(pose)
            if clear_gap <= STOP_GAP_M + 0.02:
                print("Another obstacle blocks the target; resume search")
                return False
            step = min(STEP_M, 0.5*(gap - STOP_GAP_M), clear_gap-STOP_GAP_M-0.02)
            if step > 0.005:
                self.forward_step(step, observation, hue=hue)
            centered_hits = 0
        self.drive.set()
        print("Approach timed out; resume search")
        return False

    def run(self):
        # Establish forward coverage before the first forward movement.
        # Reuse this static-obstacle map during the five-second roam window;
        # otherwise a 90-degree peek/return could consume the entire window.
        observation = self.peek()
        next_search = time.monotonic() + SEARCH_INTERVAL_S
        while True:
            if time.monotonic() >= next_search:
                target = self.search()
                if target:
                    if self.approach(target):
                        return
                    observation = self.peek()
                else:
                    observation = self.search_observation
                next_search = time.monotonic() + SEARCH_INTERVAL_S
            try:
                print("ROAM: forward with LIDAR obstacle avoidance")
                pose = self.drive.position()
                gap = observation.gap(pose)
                if gap < AVOID_GAP_M:
                    side = observation.turn_direction(pose)
                    print("Obstacle %.0f mm ahead; turn %s" % (1000*gap, "left" if side > 0 else "right"))
                    self.turn(side * math.pi / 4, next_search)
                else:
                    self.forward_step(STEP_M, observation, next_search)
            except SearchDue:
                # A search deadline can interrupt a look-ahead turn. The next
                # iteration starts a camera sweep from that actual heading.
                self.drive.set()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", default="0", help="USB index or unfiltered MJPEG URL")
    parser.add_argument("--lidar-ip", default=None, help="default: L1_lidar.SENSOR_IP")
    parser.add_argument("--color", choices=("bright", "red", "blue", "green", "yellow"), default="bright")
    parser.add_argument("--preview", action="store_true", help="requires a desktop/display")
    args = parser.parse_args()
    drive = lidar = camera = None
    try:
        drive = Drive()
        lidar = LidarFeed(args.lidar_ip)
        camera = Camera(args.camera)
        # No motion until all three interfaces have delivered fresh data.
        end = time.monotonic() + 5
        while True:
            try:
                drive.position(); lidar.get(); camera.get()
                break
            except RuntimeError:
                if time.monotonic() > end:
                    raise
                time.sleep(0.1)
        Hunter(drive, lidar, camera, args.color, args.preview).run()
    except KeyboardInterrupt:
        print("Stopped by user")
    finally:
        if drive is not None:
            drive.close()
        if lidar is not None:
            lidar.close()
        if camera is not None:
            camera.close()
        if args.preview:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
