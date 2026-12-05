import math
import sys
import threading
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Point
from nav_msgs.msg import Odometry


class GoToGoal(Node):
    def __init__(self, goal_x, goal_y, goal_theta=None):
        super().__init__('goto_goal_node')

        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        self.error_pub_ = self.create_publisher(Point, '/control_error', 10)
        self.subscriber_ = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        self.lock = threading.Lock()

        self.goal_x = 0.0
        self.goal_y = 0.0
        self.goal_theta = None

        self.current_x = 0.0
        self.current_y = 0.0
        self.current_theta = 0.0
        self.pose_initialized = False

        # State machine: 0 = Driving to goal, 1 = Turning (optional), 2 = Ready / Goal reached
        self.state = 0

        self.set_goal(goal_x, goal_y, goal_theta, log_msg=True)

        self.timer = self.create_timer(0.1, self.control_loop)

        self.input_thread = threading.Thread(target=self.online_goal_loop, daemon=True)
        self.input_thread.start()
        self.get_logger().info(
            "Online goal ready: type '<x> <y>' or '<x> <y> <theta>' and press Enter."
        )

    def set_goal(self, goal_x, goal_y, goal_theta=None, log_msg=True):
        gx = float(goal_x)
        gy = float(goal_y)
        gth = float(goal_theta) if goal_theta is not None else None

        with self.lock:
            self.goal_x = gx
            self.goal_y = gy
            self.goal_theta = gth
            self.state = 0

        self.publisher_.publish(Twist())

        if log_msg:
            if gth is not None:
                self.get_logger().info(f'Goal: x={gx}, y={gy}, theta={gth}')
            else:
                self.get_logger().info(f'Goal: x={gx}, y={gy}')

    def online_goal_loop(self):
        while rclpy.ok():
            try:
                line = sys.stdin.readline()
                if not line:
                    break
                parts = line.strip().split()
                if not parts:
                    continue
                if len(parts) == 2:
                    self.set_goal(parts[0], parts[1], None, log_msg=True)
                elif len(parts) == 3:
                    self.set_goal(parts[0], parts[1], parts[2], log_msg=True)
                else:
                    self.get_logger().warn("Give 2 or 3 values: '<x> <y>' or '<x> <y> <theta>'")
            except ValueError:
                self.get_logger().warn("Invalid numbers. Expected: '<x> <y>' or '<x> <y> <theta>'")
            except Exception as exc:
                self.get_logger().error(f"Online goal input error: {exc}")
                break

    def euler_from_quaternion(self, quaternion):
        x, y, z, w = quaternion.x, quaternion.y, quaternion.z, quaternion.w
        siny_cosp = 2 * (w * z + x * y)
        cosy_cosp = 1 - 2 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    def normalize_angle(self, angle):
        """Keeps angle between [-pi, pi] to assure the shortest path."""
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle

    def odom_callback(self, msg):
        with self.lock:
            self.current_x = msg.pose.pose.position.x
            self.current_y = msg.pose.pose.position.y
            self.current_theta = self.euler_from_quaternion(msg.pose.pose.orientation)
            self.pose_initialized = True

    def publish_error(self, distance_err, heading_err, theta_err):
        err_msg = Point()
        err_msg.x = float(distance_err)
        err_msg.y = float(heading_err)
        err_msg.z = float(theta_err)
        self.error_pub_.publish(err_msg)

    def control_loop(self):
        with self.lock:
            if not self.pose_initialized:
                return
            cx, cy, cth = self.current_x, self.current_y, self.current_theta
            gx, gy, gth = self.goal_x, self.goal_y, self.goal_theta
            state = self.state

        distance = math.sqrt((gx - cx)**2 + (gy - cy)**2)
        angle_to_goal = math.atan2(gy - cy, gx - cx)
        heading_error = self.normalize_angle(angle_to_goal - cth)
        theta_error = self.normalize_angle(gth - cth) if gth is not None else 0.0

        if state == 2:
            self.publish_error(0.0, 0.0, 0.0)
            return

        move_cmd = Twist()

        if state == 0:
            # PHASE 1: Driving to point [x, y]
            self.publish_error(distance, heading_error, theta_error)

            if distance <= 0.15:
                self.publisher_.publish(Twist())  # Pysäytys

                # Checking if angle required
                if gth is not None:
                    self.get_logger().info('Goal reached, taking given angle...')
                    with self.lock:
                        if self.state == 0:
                            self.state = 1
                else:
                    self.get_logger().info('Goal reached!')
                    with self.lock:
                        if self.state == 0:
                            self.state = 2
                return

            if abs(heading_error) > 0.35:
                move_cmd.linear.x = 0.0
                move_cmd.angular.z = 1.5 * heading_error
            else:
                move_cmd.linear.x = 0.3 * distance
                if move_cmd.linear.x > 0.22:
                    move_cmd.linear.x = 0.22
                move_cmd.angular.z = 1.0 * heading_error

        elif state == 1:
            # PHASE 2: Taking required angle (executing only if angle is given)
            self.publish_error(0.0, 0.0, theta_error)

            if abs(theta_error) <= 0.05:  # Tolerance approx. 3 degrees
                self.publisher_.publish(Twist())
                self.get_logger().info('End pose reached!')
                with self.lock:
                    if self.state == 1:
                        self.state = 2
                return

            move_cmd.linear.x = 0.0
            move_cmd.angular.z = 1.5 * theta_error

        # Angular velocity limit
        if move_cmd.angular.z > 2.0:
            move_cmd.angular.z = 2.0
        elif move_cmd.angular.z < -2.0:
            move_cmd.angular.z = -2.0

        self.publisher_.publish(move_cmd)

    def stop_turtlebot(self):
        self.get_logger().info('Stopping the robot...')
        self.publisher_.publish(Twist())
        time.sleep(0.2)


def main(args=None):
    # Checking the amount of the arguments: requiring program's name + x + y (totally at least 3).
    # Optional theta is 4th argument.
    if len(sys.argv) < 3 or len(sys.argv) > 4:
        print("Usage: ros2 run tb3_control goto_goal <x> <y> [theta_in_radians]")
        print("Example 1 (Only point): ros2 run tb3_control goto_goal -1.0 0.0")
        print("Example 2 (Point and pose): ros2 run tb3_control goto_goal -1.0 0.0 1.57")
        sys.exit(1)

    goal_x = sys.argv[1]
    goal_y = sys.argv[2]
    goal_theta = sys.argv[3] if len(sys.argv) == 4 else None

    rclpy.init(args=args)
    controller = None
    try:
        controller = GoToGoal(goal_x, goal_y, goal_theta)
        rclpy.spin(controller)
    except KeyboardInterrupt:
        if controller is not None:
            controller.stop_turtlebot()
    finally:
        if controller is not None:
            controller.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
