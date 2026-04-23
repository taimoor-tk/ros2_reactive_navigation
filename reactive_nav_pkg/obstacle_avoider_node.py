#!/usr/bin/env python3

# obstacle_avoider_node.py
# Author: [Your Name]
# Date: April 2026
#
# This is the main ROS 2 node for reactive obstacle avoidance.
# The robot uses a simple sense-process-act loop:
#   1. Read LiDAR data from /scan
#   2. Check distances in front, left, and right sectors
#   3. Publish velocity commands to /cmd_vel based on what is detected
#
# The logic is intentionally simple so it is easy to debug and extend.
# No map or path planning is involved — the robot reacts purely to sensor input.

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


# Distance threshold in metres. If an obstacle is closer than this
# in the forward direction, the robot will stop and turn.
SAFE_DISTANCE = 0.35

# How fast the robot moves forward when the path is clear (m/s).
LINEAR_SPEED = 0.15

# How fast the robot rotates when turning away from an obstacle (rad/s).
# Positive = left turn, negative = right turn (ROS convention).
ANGULAR_SPEED = 0.5

# How often (in Hz) we recalculate and publish a new velocity command.
# 10 Hz gives us a fresh decision every 100 ms which is fast enough
# for a slow-moving robot in a static environment.
TIMER_RATE = 10.0


class ObstacleAvoider(Node):
    """
    A ROS 2 node that makes a differential drive robot navigate
    around obstacles using only LiDAR range data.

    The robot moves forward when the way is clear.
    When something blocks the forward sector, it compares the left
    and right readings and turns toward the more open side.
    """

    def __init__(self):
        super().__init__('obstacle_avoider_node')

        self.get_logger().info('Obstacle avoider node starting up...')

        # This will hold the most recent LaserScan message we received.
        # We initialise it to None so we can check if data has arrived yet.
        self.latest_scan = None

        # Subscribe to the LiDAR topic. The callback just stores the message
        # so our timer-driven control loop can use it at a steady rate.
        self.scan_subscriber = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10  # QoS queue depth of 10 messages
        )

        # Publisher for velocity commands. We send Twist messages to /cmd_vel.
        self.cmd_publisher = self.create_publisher(Twist, '/cmd_vel', 10)

        # Timer that fires at TIMER_RATE Hz and drives the control loop.
        # Using a timer instead of acting directly inside scan_callback
        # gives us a consistent output rate regardless of sensor publish rate.
        self.control_timer = self.create_timer(
            1.0 / TIMER_RATE,
            self.control_loop
        )

        self.get_logger().info(
            f'Ready. Safe distance: {SAFE_DISTANCE} m | '
            f'Forward speed: {LINEAR_SPEED} m/s | '
            f'Turn speed: {ANGULAR_SPEED} rad/s'
        )

    # ------------------------------------------------------------------
    # Sensor callback
    # ------------------------------------------------------------------

    def scan_callback(self, msg: LaserScan):
        """
        Called every time a new LaserScan message arrives on /scan.
        We just store the message here. The actual decision-making
        happens in the control loop timer callback below.
        """
        self.latest_scan = msg

    # ------------------------------------------------------------------
    # Helper: extract the minimum distance in an angle sector
    # ------------------------------------------------------------------

    def get_min_distance_in_sector(self, ranges, total_readings,
                                   angle_min_deg, angle_max_deg):
        """
        Returns the minimum (closest obstacle) distance found within
        a sector defined by angle_min_deg and angle_max_deg.

        The LaserScan ranges array is indexed 0 to len-1, where index 0
        corresponds to angle_min in the message and each index step is
        angle_increment radians. We convert the desired sector angles
        to index positions and slice the array.

        If the sector spans the 0-degree boundary (e.g., 350 to 10 degrees)
        we split it into two slices and combine them.

        Any NaN or infinity values are ignored — they mean the sensor
        returned no valid reading at that angle.
        """
        # Work out how many index steps correspond to one degree
        indices_per_degree = total_readings / 360.0

        start_idx = int(angle_min_deg * indices_per_degree)
        end_idx = int(angle_max_deg * indices_per_degree)

        # Handle the wrap-around case (sector crosses the 0/360 boundary)
        if start_idx > end_idx:
            sector = list(ranges[start_idx:]) + list(ranges[:end_idx])
        else:
            sector = list(ranges[start_idx:end_idx])

        # Filter out invalid readings before taking the minimum
        valid_readings = [
            r for r in sector
            if not math.isnan(r) and not math.isinf(r) and r > 0.0
        ]

        if len(valid_readings) == 0:
            # No valid data in this sector — treat it as very far away
            # so we do not trigger an unnecessary stop
            return float('inf')

        return min(valid_readings)

    # ------------------------------------------------------------------
    # Main control loop
    # ------------------------------------------------------------------

    def control_loop(self):
        """
        This function runs at TIMER_RATE Hz. It reads the latest scan,
        decides what the robot should do, and publishes a Twist command.

        Decision priority:
          1. If no scan data yet — stop and wait
          2. If forward sector is clear — drive forward
          3. If forward is blocked and left has more space — turn left
          4. If forward is blocked and right has more space — turn right
          5. If both sides equally blocked — default to turning left
        """

        # If we have not received any sensor data yet, just wait quietly
        if self.latest_scan is None:
            self.get_logger().warn(
                'Waiting for LiDAR data on /scan...', throttle_duration_sec=2.0
            )
            self.publish_velocity(0.0, 0.0)
            return

        scan = self.latest_scan
        num_readings = len(scan.ranges)

        if num_readings == 0:
            self.get_logger().warn('Received empty scan — skipping cycle.')
            self.publish_velocity(0.0, 0.0)
            return

        # ---- Read the three directional sectors ----
        #
        # Forward: 355 to 5 degrees (the narrow cone directly ahead)
        # Left:     45 to 90 degrees
        # Right:   270 to 315 degrees
        #
        # These ranges were chosen to give a wide enough view to catch
        # obstacles approaching from slightly off-centre, while keeping
        # left and right clearly separated to avoid ambiguity.

        forward_dist = self.get_min_distance_in_sector(
            scan.ranges, num_readings, 355, 5
        )
        left_dist = self.get_min_distance_in_sector(
            scan.ranges, num_readings, 45, 90
        )
        right_dist = self.get_min_distance_in_sector(
            scan.ranges, num_readings, 270, 315
        )

        # Log the current readings at debug level (visible with --ros-args --log-level debug)
        self.get_logger().debug(
            f'Front: {forward_dist:.2f} m | Left: {left_dist:.2f} m | Right: {right_dist:.2f} m'
        )

        # ---- Apply decision rules ----

        if forward_dist > SAFE_DISTANCE:
            # Path ahead is clear — move forward
            self.get_logger().debug('Path clear — moving forward.')
            self.publish_velocity(LINEAR_SPEED, 0.0)

        else:
            # Something is blocking the forward path
            self.get_logger().info(
                f'Obstacle detected at {forward_dist:.2f} m — deciding turn direction.'
            )

            if left_dist >= right_dist:
                # Left side has equal or more space — turn left
                self.get_logger().info('Turning left (more space on the left).')
                self.publish_velocity(0.0, ANGULAR_SPEED)
            else:
                # Right side has more space — turn right
                self.get_logger().info('Turning right (more space on the right).')
                self.publish_velocity(0.0, -ANGULAR_SPEED)

    # ------------------------------------------------------------------
    # Helper: build and publish a Twist message
    # ------------------------------------------------------------------

    def publish_velocity(self, linear_x: float, angular_z: float):
        """
        Creates a Twist message and publishes it to /cmd_vel.

        linear_x  — forward speed in m/s (negative = backwards)
        angular_z — rotation speed in rad/s (positive = left, negative = right)
        """
        msg = Twist()
        msg.linear.x = linear_x
        msg.angular.z = angular_z
        self.cmd_publisher.publish(msg)

    # ------------------------------------------------------------------
    # Clean shutdown
    # ------------------------------------------------------------------

    def stop_robot(self):
        """
        Publishes a zero-velocity command to bring the robot to a full stop.
        Called automatically when the node is shutting down.
        """
        self.get_logger().info('Shutting down — stopping robot.')
        self.publish_velocity(0.0, 0.0)


# ------------------------------------------------------------------
# Entry point
# ------------------------------------------------------------------

def main(args=None):
    rclpy.init(args=args)

    node = ObstacleAvoider()

    try:
        # Keep the node alive and processing callbacks until Ctrl+C
        rclpy.spin(node)
    except KeyboardInterrupt:
        # This is the normal way to stop the node during development
        pass
    finally:
        # Make sure the robot stops moving before we exit
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
