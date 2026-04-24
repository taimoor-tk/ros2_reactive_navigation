#!/usr/bin/env python3

# obstacle_avoider_node.py
# Author: Taimoor
# Date: April 2026
#
# Reactive obstacle avoidance for TurtleBot3 in Webots.
# Uses TwistStamped for /cmd_vel as required by the Webots diffdrive controller.
#
# Corner escape strategy:
#   1. CORNER_TURN  — rotate 90 degrees toward more open side
#   2. CORNER_DRIVE — drive forward for 1 second to leave the corner
#   3. Resume normal FORWARD / TURNING navigation

import math
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped

SAFE_DISTANCE      = 0.45
LINEAR_SPEED       = 0.15
ANGULAR_SPEED      = 0.5
TIMER_RATE         = 10.0
STUCK_TIMEOUT      = 2.0
TURN_90_DURATION   = (math.pi / 2) / ANGULAR_SPEED  # ~3.14 seconds
CORNER_DRIVE_TIME  = 2.0   # seconds to drive forward after corner turn


class ObstacleAvoider(Node):
    """
    Four-state reactive navigation:
      FORWARD      — drive ahead when path is clear
      TURNING      — rotate away from obstacle
      CORNER_TURN  — forced 90 degree turn when stuck
      CORNER_DRIVE — drive forward briefly after corner turn to leave wall
    """

    def __init__(self):
        super().__init__('obstacle_avoider_node')
        self.get_logger().info('Obstacle avoider node starting up...')

        self.latest_scan = None
        self.state = 'FORWARD'
        self.state_start_time = time.time()
        self.turn_direction = 1.0  # +1 = left, -1 = right

        self.scan_subscriber = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10
        )
        self.cmd_publisher = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.control_timer = self.create_timer(1.0 / TIMER_RATE, self.control_loop)

        self.get_logger().info(
            f'Ready. Safe distance: {SAFE_DISTANCE} m | '
            f'Forward speed: {LINEAR_SPEED} m/s | '
            f'Turn speed: {ANGULAR_SPEED} rad/s'
        )

    def scan_callback(self, msg: LaserScan):
        """Store the latest scan for use in the control loop."""
        self.latest_scan = msg

    def get_distance_at_angle(self, scan, target_angle_deg):
        """
        Returns the closest valid range reading near target_angle_deg.
        Handles Webots negative scan increment correctly.
        """
        target_rad = math.radians(target_angle_deg)
        angle_increment = scan.angle_increment

        if angle_increment == 0:
            return float('inf')

        index = int(round((target_rad - scan.angle_min) / angle_increment))
        index = max(0, min(index, len(scan.ranges) - 1))

        best = float('inf')
        for i in range(max(0, index - 5), min(len(scan.ranges), index + 5)):
            r = scan.ranges[i]
            if not math.isnan(r) and not math.isinf(r) and r > 0.0:
                best = min(best, r)
        return best

    def get_sector_min(self, scan, start_deg, end_deg):
        """
        Returns the minimum distance across a sector.
        Samples every 2 degrees for reliable detection.
        """
        min_dist = float('inf')
        if start_deg <= end_deg:
            angles = range(int(start_deg), int(end_deg), 2)
        else:
            angles = list(range(int(start_deg), 360, 2)) + \
                     list(range(0, int(end_deg), 2))
        for angle in angles:
            d = self.get_distance_at_angle(scan, angle)
            if d < min_dist:
                min_dist = d
        return min_dist

    def set_state(self, new_state):
        """Switch to a new state and reset the state timer."""
        if new_state != self.state:
            self.get_logger().info(f'State: {self.state} → {new_state}')
            self.state = new_state
            self.state_start_time = time.time()

    def time_in_state(self):
        """Returns seconds spent in the current state."""
        return time.time() - self.state_start_time

    def control_loop(self):
        """
        Main control loop running at TIMER_RATE Hz.
        Reads sensor data, updates state, publishes velocity.
        """
        if self.latest_scan is None:
            self.get_logger().warn(
                'Waiting for LiDAR data on /scan...',
                throttle_duration_sec=2.0
            )
            self.publish_velocity(0.0, 0.0)
            return

        scan = self.latest_scan
        forward_dist = self.get_sector_min(scan, 340, 20)
        left_dist    = self.get_sector_min(scan, 10,  90)
        right_dist   = self.get_sector_min(scan, 270, 350)

        self.get_logger().info(
            f'[{self.state}] '
            f'Front: {forward_dist:.2f} m | '
            f'Left: {left_dist:.2f} m | '
            f'Right: {right_dist:.2f} m'
        )

        # ---- CORNER_TURN state ----
        # Rotate 90 degrees toward the more open side.
        # Time-based — ignores sensors during the turn so it always completes.
        if self.state == 'CORNER_TURN':
            if self.time_in_state() < TURN_90_DURATION:
                self.publish_velocity(0.0, ANGULAR_SPEED * self.turn_direction)
            else:
                # Turn complete — now drive forward to leave the corner
                self.get_logger().info('90 degree turn done — driving away from corner.')
                self.set_state('CORNER_DRIVE')
                self.publish_velocity(LINEAR_SPEED, 0.0)
            return

        # ---- CORNER_DRIVE state ----
        # Drive forward for CORNER_DRIVE_TIME seconds after the corner turn.
        # This moves the robot away from the wall before resuming normal logic.
        # If something blocks us during this drive, stop and go back to TURNING.
        if self.state == 'CORNER_DRIVE':
            if self.time_in_state() < CORNER_DRIVE_TIME:
                if forward_dist > 0.20:
                    # Still enough space — keep driving forward
                    self.publish_velocity(LINEAR_SPEED, 0.0)
                else:
                    # Something appeared directly ahead — stop and turn
                    self.get_logger().warn('Obstacle during corner drive — switching to TURNING.')
                    self.set_state('TURNING')
                    self.publish_velocity(0.0, ANGULAR_SPEED * self.turn_direction)
            else:
                # Finished corner drive — back to normal navigation
                self.get_logger().info('Corner escape complete — resuming normal navigation.')
                self.set_state('FORWARD')
                self.publish_velocity(LINEAR_SPEED, 0.0)
            return

        # ---- TURNING state ----
        # Rotate toward open side. If stuck too long, trigger corner escape.
        if self.state == 'TURNING':
            if forward_dist > SAFE_DISTANCE:
                self.set_state('FORWARD')
                self.publish_velocity(LINEAR_SPEED, 0.0)
            elif self.time_in_state() > STUCK_TIMEOUT:
                self.turn_direction = 1.0 if left_dist >= right_dist else -1.0
                self.get_logger().warn(
                    f'Stuck! Forcing 90 degree turn '
                    f'{"left" if self.turn_direction > 0 else "right"}.'
                )
                self.set_state('CORNER_TURN')
                self.publish_velocity(0.0, ANGULAR_SPEED * self.turn_direction)
            else:
                self.turn_direction = 1.0 if left_dist >= right_dist else -1.0
                self.publish_velocity(0.0, ANGULAR_SPEED * self.turn_direction)
            return

        # ---- FORWARD state ----
        # Drive ahead. Switch to TURNING if obstacle detected.
        if forward_dist > SAFE_DISTANCE:
            self.set_state('FORWARD')
            self.publish_velocity(LINEAR_SPEED, 0.0)
        else:
            self.turn_direction = 1.0 if left_dist >= right_dist else -1.0
            self.set_state('TURNING')
            self.publish_velocity(0.0, ANGULAR_SPEED * self.turn_direction)

    def publish_velocity(self, linear_x: float, angular_z: float):
        """Build and publish a TwistStamped message to /cmd_vel."""
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = linear_x
        msg.twist.angular.z = angular_z
        self.cmd_publisher.publish(msg)

    def stop_robot(self):
        """Send zero velocity to stop the robot cleanly on shutdown."""
        self.get_logger().info('Shutting down — stopping robot.')
        self.publish_velocity(0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoider()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
