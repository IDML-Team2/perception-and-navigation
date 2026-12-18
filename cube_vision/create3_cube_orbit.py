#!/usr/bin/env python3
"""Odometry-guided stop-and-look Cube orbit for iRobot Create 3 / ROS 2 Humble.

At each stop the robot aims its *forward-facing camera* toward a stationary Cube.
A discrete waypoint trajectory is used because a differential-drive robot cannot
move sideways while keeping its nose pointed toward the Cube.

The --radius parameter is the CAMERA-TO-CUBE viewing distance, not the robot
base_link trajectory radius. The script accounts for the camera's x/y offset.

Assumptions:
- Start with the robot stationary, its camera looking directly toward the Cube.
- The Cube is --radius meters in front of the camera optical origin, in ground
  projection (approximately, ignoring camera pitch and target height).
- The Cube stays stationary and the floor/route is clear.
- The camera faces in the robot's forward direction in the horizontal plane.
- Wheel odometry is continuous. No obstacle avoidance or visual re-centering.

Default is PREVIEW ONLY. Supply --execute explicitly to move the robot.

Examples:
  python3 create3_cube_orbit.py
  python3 create3_cube_orbit.py --execute --radius 0.25 --positions 8
  python3 create3_cube_orbit.py --execute --radius 0.45 --dwell 5 --direction cw
"""

import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def quaternion_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class CubeOrbit(Node):
    def __init__(self, args):
        super().__init__('cube_orbit_collector')
        self.args = args
        self.cmd_pub = self.create_publisher(Twist, args.cmd_topic, 10)
        self.odom_sub = self.create_subscription(
            Odometry, args.odom_topic, self.on_odom, qos_profile_sensor_data)
        self.timer = self.create_timer(0.05, self.on_timer)  # 20 Hz

        self.pose = None             # (x, y, yaw) in odom frame
        self.odom_received_at = None
        self.started_at = time.monotonic()
        self.state = 'WAIT_ODOM'
        self.state_since = self.started_at
        self.done = False
        self.failed = False
        self.center = None
        self.waypoints = []          # index 0..N, final N = initial spot
        self.station = 0
        self.announced_dwell = -1
        self.get_logger().info(
            f"Listening to {args.odom_topic}; velocity topic {args.cmd_topic}. "
            + ('AUTOMATIC MOTION ENABLED' if args.execute else 'PREVIEW ONLY (no motion).'))

    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        vals = (p.x, p.y, quaternion_yaw(q))
        if all(math.isfinite(v) for v in vals):
            self.pose = vals
            self.odom_received_at = time.monotonic()

    def publish_velocity(self, vx=0.0, wz=0.0):
        if not self.args.execute:
            return
        cmd = Twist()
        cmd.linear.x = float(vx)
        cmd.angular.z = float(wz)
        self.cmd_pub.publish(cmd)

    def stop(self):
        # For emergency stop use CTRL+C; zero Twist is sent on the next timer
        # tick and again during normal shutdown. Do not rely on this as an E-stop.
        try:
            for _ in range(3):
                self.publish_velocity(0.0, 0.0)
        except Exception:
            pass

    def enter(self, state):
        self.state = state
        self.state_since = time.monotonic()
        self.publish_velocity()

    def fail(self, reason):
        if self.done:
            return
        self.get_logger().error(reason)
        self.failed = True
        self.done = True
        self.stop()

    def finish(self):
        self.get_logger().info('Orbit finished; robot stopped.')
        self.done = True
        self.stop()

    def initialize_route(self):
        x0, y0, yaw0 = self.pose
        a = self.args
        # Vector from base_link to Cube at first stop, including lateral offset.
        # Camera center Pcam = Pbase + R(yaw)[camera_x, camera_y].
        # Cube = Pcam + radius * R(yaw)[1, 0].
        forward = a.radius + a.camera_x
        lateral = a.camera_y
        cx = x0 + forward * math.cos(yaw0) - lateral * math.sin(yaw0)
        cy = y0 + forward * math.sin(yaw0) + lateral * math.cos(yaw0)
        self.center = (cx, cy)
        self.base_radius = math.hypot(forward, lateral)
        direction = 1.0 if a.direction == 'ccw' else -1.0

        self.waypoints = []
        for i in range(a.positions + 1):
            heading = yaw0 + direction * 2.0 * math.pi * i / a.positions
            # Base positions chosen so that camera remains at --radius from Cube
            # and looks at it when the base yaw is `heading`.
            wx = cx - forward * math.cos(heading) + lateral * math.sin(heading)
            wy = cy - forward * math.sin(heading) - lateral * math.cos(heading)
            self.waypoints.append((wx, wy, wrap_angle(heading)))

        self.get_logger().info(
            f'Cube center (odom estimate): ({cx:.3f}, {cy:.3f}) m; '
            f'camera viewing radius={a.radius:.3f} m; '
            f'base_link orbit radius={self.base_radius:.3f} m; '
            f'{a.positions} viewpoints; direction={a.direction}.')
        for i, (wx, wy, yaw) in enumerate(self.waypoints):
            self.get_logger().info(
                f'  Point {i:02d}: x={wx:.3f} y={wy:.3f} '
                f'yaw={math.degrees(yaw):+.1f} deg'
                + (' (return to start)' if i == a.positions else ''))

    def turn_towards(self, desired_yaw):
        err = wrap_angle(desired_yaw - self.pose[2])
        if abs(err) < self.args.yaw_tolerance:
            self.publish_velocity()
            return True
        w = clamp(1.5 * err, -self.args.angular_speed,
                  self.args.angular_speed)
        # Avoid extremely tiny commands that might not overcome wheel friction.
        if 0 < abs(w) < 0.08:
            w = math.copysign(0.08, w)
        self.publish_velocity(0.0, w)
        return False

    def on_timer(self):
        if self.done:
            return
        now = time.monotonic()
        if self.pose is None:
            if now - self.started_at > self.args.startup_timeout:
                self.fail('No odometry received. Check topic, namespace, QoS and robot power.')
            return
        if now - self.odom_received_at > self.args.odom_timeout:
            self.fail('Odometry stale; stopping for safety.')
            return
        if self.state == 'WAIT_ODOM':
            self.initialize_route()
            if not self.args.execute:
                self.get_logger().info(
                    'Dry run complete. Add --execute ONLY after checking the route '
                    'and clearing all obstacles.')
                self.done = True
                return
            # DDS discovery may lag behind the first odometry message.
            # Never move until a command subscriber is actually discovered.
            self.get_logger().info(
                f'Waiting up to {self.args.subscriber_timeout:.1f} s for a '
                f'subscriber on {self.args.cmd_topic} (Twist)...')
            self.enter('WAIT_CMD_SUBSCRIBER')
            return

        if self.state == 'WAIT_CMD_SUBSCRIBER':
            if self.cmd_pub.get_subscription_count() > 0:
                self.get_logger().info(
                    f'Command subscriber discovered on {self.args.cmd_topic}.')
                self.get_logger().warn(
                    'MOVEMENT STARTS IN 5 s. Press Ctrl+C to cancel. '
                    'Keep the full route clear; no automatic obstacle avoidance.')
                self.enter('COUNTDOWN')
            elif now - self.state_since > self.args.subscriber_timeout:
                self.fail(
                    f'No subscriber found on {self.args.cmd_topic} after '
                    f'{self.args.subscriber_timeout:.1f} s. '
                    'Check `ros2 topic info /Robi2/cmd_vel -v`, '
                    'namespace, robot power, ROS_DOMAIN_ID and network.')
            return

        if self.state == 'COUNTDOWN':
            self.publish_velocity()
            if now - self.state_since >= 5.0:
                self.get_logger().info('Starting at station 0; camera facing Cube.')
                self.enter('FACE_CUBE')
            return

        if self.state == 'FACE_CUBE':
            # Reorient toward Cube using planned yaw, compensated for camera y.
            goal_yaw = self.waypoints[self.station][2]
            if self.turn_towards(goal_yaw):
                self.announced_dwell = -1
                self.enter('DWELL')
            elif now - self.state_since > self.args.turn_timeout:
                self.fail('Timeout turning toward Cube.')
            return

        if self.state == 'DWELL':
            self.publish_velocity()
            if self.announced_dwell != self.station:
                self.get_logger().info(
                    f'VIEW {self.station:02d}/{self.args.positions:02d}: '
                    f'camera facing Cube; recording pause {self.args.dwell:.1f} s.')
                self.announced_dwell = self.station
            if now - self.state_since >= self.args.dwell:
                if self.station == self.args.positions:
                    self.finish()
                else:
                    self.enter('TURN_FOR_TRAVEL')
            return

        gx, gy, _ = self.waypoints[self.station + 1]
        x, y, yaw = self.pose
        dx, dy = gx - x, gy - y
        distance = math.hypot(dx, dy)
        bearing = math.atan2(dy, dx)

        if self.state == 'TURN_FOR_TRAVEL':
            if distance < self.args.position_tolerance:
                self.station += 1
                self.enter('FACE_CUBE')
            elif self.turn_towards(bearing):
                self.get_logger().info(
                    f'Traveling to station {self.station + 1}/{self.args.positions}, '
                    f'distance {distance:.2f} m.')
                self.enter('DRIVE_TO_POINT')
            elif now - self.state_since > self.args.turn_timeout:
                self.fail('Timeout turning for travel.')
            return

        if self.state == 'DRIVE_TO_POINT':
            if distance < self.args.position_tolerance:
                self.station += 1
                self.get_logger().info(f'Arrived at station {self.station}.')
                self.enter('FACE_CUBE')
                return
            if now - self.state_since > self.args.drive_timeout:
                self.fail('Timeout driving to next station.')
                return
            # Basic radial guard against large odometry/steering errors.
            distance_to_cube = math.hypot(x - self.center[0], y - self.center[1])
            minimum_center_distance = self.args.camera_x + max(0.08, self.args.radius * 0.35)
            if distance_to_cube < minimum_center_distance:
                self.fail('Robot unexpectedly too close to estimated Cube center.')
                return
            heading_error = wrap_angle(bearing - yaw)
            if abs(heading_error) > 0.25:
                # Reorient first instead of driving a sharp uncontrolled arc.
                self.enter('TURN_FOR_TRAVEL')
                return
            if abs(heading_error) > 0.12:
                self.publish_velocity(0.0, clamp(1.5 * heading_error,
                                                  -self.args.angular_speed,
                                                  self.args.angular_speed))
                return
            speed = clamp(0.55 * distance, 0.025, self.args.linear_speed)
            speed *= max(0.35, math.cos(heading_error))
            w = clamp(1.4 * heading_error, -0.15, 0.15)
            self.publish_velocity(speed, w)
            return

        self.fail(f'Unexpected motion state {self.state}')


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parser.add_argument('--radius', type=float, default=0.25,
                        help='Camera-to-Cube viewing distance in meters (NOT base_link orbit radius).')
    parser.add_argument('--camera-x', type=float, default=0.26,
                        help='Camera origin forward offset from robot base_link (meters).')
    parser.add_argument('--camera-y', type=float, default=0.0475,
                        help='Camera origin left offset from robot base_link (meters).')
    parser.add_argument('--positions', type=int, default=8,
                        help='Number of evenly-spaced camera viewpoints per lap.')
    parser.add_argument('--dwell', type=float, default=4.0,
                        help='Stationary capture time in seconds at each viewpoint.')
    parser.add_argument('--direction', choices=['cw', 'ccw'], default='cw',
                        help='Orbit direction when viewed from above.')
    parser.add_argument('--linear-speed', type=float, default=0.06,
                        help='Max straight-line velocity (m/s).')
    parser.add_argument('--angular-speed', type=float, default=0.28,
                        help='Max turning velocity (rad/s).')
    parser.add_argument('--position-tolerance', type=float, default=0.035)
    parser.add_argument('--yaw-tolerance', type=float, default=0.06)
    parser.add_argument('--odom-timeout', type=float, default=1.0)
    parser.add_argument('--startup-timeout', type=float, default=15.0)
    parser.add_argument('--subscriber-timeout', type=float, default=20.0,
                        help='Seconds to wait for robot velocity subscriber before refusing to move.')
    parser.add_argument('--drive-timeout', type=float, default=45.0)
    parser.add_argument('--turn-timeout', type=float, default=35.0)
    parser.add_argument('--cmd-topic', default='/Robi2/cmd_vel')
    parser.add_argument('--odom-topic', default='/Robi2/odom')
    parser.add_argument('--execute', action='store_true',
                        help='Actually drive the robot. Omit for a safe waypoint preview.')
    args = parser.parse_args()
    if args.radius < 0.15:
        parser.error('For this example, --radius must be >= 0.15 m. Check camera clearance.')
    if not (1.0 <= args.subscriber_timeout <= 120.0):
        parser.error('--subscriber-timeout must be between 1 and 120 s.')
    if args.camera_x < 0.0:
        parser.error('--camera-x must be nonnegative.')
    if args.positions < 4 or args.positions > 36:
        parser.error('--positions must be between 4 and 36.')
    if not (0.0 <= args.dwell <= 60.0):
        parser.error('--dwell must be between 0 and 60 s.')
    if not (0.015 <= args.linear_speed <= 0.15):
        parser.error('--linear-speed must be between 0.015 and 0.15 m/s.')
    if not (0.10 <= args.angular_speed <= 0.6):
        parser.error('--angular-speed must be between 0.10 and 0.6 rad/s.')
    return args


def main():
    args = parse_args()
    rclpy.init()
    node = CubeOrbit(args)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        node.get_logger().warn('Interrupt / ROS shutdown: STOP requested.')
    finally:
        node.stop()
        # Allow outgoing zero-velocity messages to be processed if ROS still runs.
        if rclpy.ok():
            for _ in range(2):
                rclpy.spin_once(node, timeout_sec=0.05)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if node.failed:
        raise SystemExit(1)


if __name__ == '__main__':
    main()