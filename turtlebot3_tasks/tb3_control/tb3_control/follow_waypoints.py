import sys
import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point

class FollowWaypoints(Node):
    def __init__(self):
        super().__init__('follow_waypoints_node')
        
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        self.subscriber_ = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.error_pub_ = self.create_publisher(Point, '/control_error', 10)
        
        # Define the path by driving the robot manually and observing
        # the /odom topic.
        self.waypoints = [
            (-1.5, -0.5),   # Point 1
            (-1.5, 0.0),   # Point 2
            (-2.0, 0.0),   # Point 3
            (-2.0, -0.5)    # Point 4
        ]
        self.current_wp_index = 0
        
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_theta = 0.0
        self.pose_initialized = False
        
        # self.timer = self.create_timer(0.1, self.control_loop_1)
        self.timer = self.create_timer(0.1, self.control_loop_2)
        self.get_logger().info('Starting to follow the path...')

    def euler_from_quaternion(self, quaternion):
        x, y, z, w = quaternion.x, quaternion.y, quaternion.z, quaternion.w
        siny_cosp = 2 * (w * z + x * y)
        cosy_cosp = 1 - 2 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle

    def odom_callback(self, msg):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        self.current_theta = self.euler_from_quaternion(msg.pose.pose.orientation)
        self.pose_initialized = True

    def control_loop_1(self):
        if not self.pose_initialized:
            return

        # If all the points reached
        if self.current_wp_index >= len(self.waypoints):
            self.publisher_.publish(Twist()) # Assuring stopping
            self.get_logger().info('Path completed!')
            self.timer.cancel()
            return

        # Fetching the coordinates of the current goal
        goal_x, goal_y = self.waypoints[self.current_wp_index]

        distance = math.sqrt((goal_x - self.current_x)**2 + (goal_y - self.current_y)**2)
        angle_to_goal = math.atan2(goal_y - self.current_y, goal_x - self.current_x)
        heading_error = self.normalize_angle(angle_to_goal - self.current_theta)

        move_cmd = Twist()

        # Is point achieved? (Tolerance 0.15 meters)
        if distance <= 0.15:
            self.get_logger().info(f'Ponit {self.current_wp_index + 1} achieved: ({goal_x}, {goal_y})')
            self.current_wp_index += 1
            return # Returning, next timer turn takes a new point

        # Control logic towards a point
        if abs(heading_error) > 0.35:
            # Turning toward the point
            move_cmd.linear.x = 0.0
            move_cmd.angular.z = 1.5 * heading_error
        else:
            # Driving forward while fixing the angle
            move_cmd.linear.x = 0.3 * distance
            if move_cmd.linear.x > 0.22: move_cmd.linear.x = 0.22
            move_cmd.angular.z = 1.0 * heading_error

        # Limiting angular velocity
        if move_cmd.angular.z > 2.0: move_cmd.angular.z = 2.0
        elif move_cmd.angular.z < -2.0: move_cmd.angular.z = -2.0
        
        error_msg = Point()
        error_msg.x = float(distance)
        error_msg.y = float(heading_error)
        self.error_pub_.publish(error_msg)
        
        self.publisher_.publish(move_cmd)

    def control_loop_2(self):
        if not self.pose_initialized:
            return

        if self.current_wp_index >= len(self.waypoints):
            self.publisher_.publish(Twist())
            self.get_logger().info('Path completed!')
            self.timer.cancel()
            return

        goal_x, goal_y = self.waypoints[self.current_wp_index]

        distance = math.sqrt((goal_x - self.current_x)**2 + (goal_y - self.current_y)**2)
        angle_to_goal = math.atan2(goal_y - self.current_y, goal_x - self.current_x)
        heading_error = self.normalize_angle(angle_to_goal - self.current_theta)

        move_cmd = Twist()

        if distance <= 0.15:
            self.get_logger().info(f'Passing point {self.current_wp_index + 1}, heading towards the next one.')
            self.current_wp_index += 1
            return 

        if abs(heading_error) > 0.8:
            move_cmd.linear.x = 0.05 
        else:
            move_cmd.linear.x = 0.15 
        
        move_cmd.angular.z = 1.5 * heading_error

        if move_cmd.angular.z > 2.0: move_cmd.angular.z = 2.0
        elif move_cmd.angular.z < -2.0: move_cmd.angular.z = -2.0

        error_msg = Point()
        error_msg.x = float(distance)
        error_msg.y = float(heading_error)
        self.error_pub_.publish(error_msg)

        self.publisher_.publish(move_cmd)

    def stop_turtlebot(self):
        self.publisher_.publish(Twist())
        time.sleep(0.2)

def main(args=None):
    rclpy.init(args=args)
    try:
        controller = FollowWaypoints()
        rclpy.spin(controller)
    except KeyboardInterrupt:
        controller.stop_turtlebot()
        controller.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
