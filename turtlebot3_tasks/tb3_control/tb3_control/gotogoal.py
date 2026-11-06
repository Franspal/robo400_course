import sys
import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

class GoToGoal(Node):
    def __init__(self, goal_x, goal_y, goal_theta=None):
        super().__init__('goto_goal_node')
        
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        self.subscriber_ = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        
        self.goal_x = float(goal_x)
        self.goal_y = float(goal_y)
        # If theta is given, saving it as a float.
        self.goal_theta = float(goal_theta) if goal_theta is not None else None
        
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_theta = 0.0
        self.pose_initialized = False
        
        # State generator: 0 = Driving to goal, 1 = Turning (optional), 2 = Ready
        self.state = 0 
        
        self.timer = self.create_timer(0.1, self.control_loop)
        
        if self.goal_theta is not None:
            self.get_logger().info(f'Goal: x={self.goal_x}, y={self.goal_y}, theta={self.goal_theta}')
        else:
            self.get_logger().info(f'Goal: x={self.goal_x}, y={self.goal_y}')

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
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        self.current_theta = self.euler_from_quaternion(msg.pose.pose.orientation)
        self.pose_initialized = True

    def control_loop(self):
        if not self.pose_initialized or self.state == 2:
            return

        move_cmd = Twist()

        if self.state == 0:
            # PHASE 1: Driving to point [x, y]
            distance = math.sqrt((self.goal_x - self.current_x)**2 + (self.goal_y - self.current_y)**2)
            angle_to_goal = math.atan2(self.goal_y - self.current_y, self.goal_x - self.current_x)
            heading_error = self.normalize_angle(angle_to_goal - self.current_theta)

            if distance <= 0.15:
                self.publisher_.publish(Twist()) # Pysähdys
                
                # Checking if angle required
                if self.goal_theta is not None:
                    self.get_logger().info('Goal reached, taking given angle...')
                    self.state = 1
                else:
                    self.get_logger().info('Goal reached!')
                    self.state = 2
                    self.timer.cancel()
                return

            if abs(heading_error) > 0.35:
                move_cmd.linear.x = 0.0
                move_cmd.angular.z = 1.5 * heading_error
            else:
                move_cmd.linear.x = 0.3 * distance
                if move_cmd.linear.x > 0.22: move_cmd.linear.x = 0.22
                move_cmd.angular.z = 1.0 * heading_error

        elif self.state == 1:
            # PHASE 2: Taking required angle (executing only if angle is given)
            theta_error = self.normalize_angle(self.goal_theta - self.current_theta)
            
            if abs(theta_error) <= 0.05: # Tolerance approx. 3 degrees
                self.publisher_.publish(Twist())
                self.get_logger().info('End pose reached!')
                self.state = 2
                self.timer.cancel()
                return
                
            move_cmd.linear.x = 0.0
            move_cmd.angular.z = 1.5 * theta_error

        # Angular velocity limit
        if move_cmd.angular.z > 2.0: move_cmd.angular.z = 2.0
        elif move_cmd.angular.z < -2.0: move_cmd.angular.z = -2.0
        
        self.publisher_.publish(move_cmd)

    def stop_turtlebot(self):
        self.get_logger().info('Stopping the robot...')
        self.publisher_.publish(Twist())
        time.sleep(0.2)

def main(args=None):
    # Checking the amount of the arguments: requiring program's name + x + y (totally at least 3).
    # Optional theta is 4th argument.
    if len(sys.argv) < 3 or len(sys.argv) > 4:
        print("Usage: python3 goto_goal.py <x> <y> [theta_in_radians]")
        print("Example 1 (Only point): python3 goto_goal.py 1.0 0.5")
        print("Example 2 (Point and pose): python3 goto_goal.py 1.0 0.5 1.57")
        sys.exit(1)
        
    goal_x = sys.argv[1]
    goal_y = sys.argv[2]
    
    # Saving theta if given
    goal_theta = sys.argv[3] if len(sys.argv) == 4 else None

    rclpy.init(args=args)
    try:
        controller = GoToGoal(goal_x, goal_y, goal_theta)
        rclpy.spin(controller)
    except KeyboardInterrupt:
        controller.stop_turtlebot()
        controller.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
