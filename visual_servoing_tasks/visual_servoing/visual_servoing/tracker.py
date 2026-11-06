import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import cv2
import numpy as np
import math

class VisualServoingNode(Node):
    def __init__(self):
        super().__init__('visual_servoing_node')

        self.loop_counter = 0
        self.obstacle_detected = False
        self.min_front_dist = 999.0

        # Camera image subscriber
        self.subscription = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10)

        self.scan_subscription = self.create_subscription(
            LaserScan,
            '/lidar',
            self.scan_callback,
            10)

        # Velocity publisher
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)

        self.bridge = CvBridge()

    def scan_callback(self, msg):
        front_ranges = msg.ranges[300:340]

        valid_ranges = [r for r in front_ranges if not math.isinf(r) and not math.isnan(r) and r > 0.05]

        if valid_ranges:
            self.min_front_dist = min(valid_ranges) - 0.5
            # The limit (chassis + clearance)
            if self.min_front_dist < 0.05:
                self.obstacle_detected = True
            else:
                self.obstacle_detected = False

    def image_callback(self, msg):
        # Image from ROS to OpenCV form
        cv_image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')

        # Hue, saturation, value (0-179, 0-255, 0-255)
        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)

        # Filter the red parts of the image to white, and the rest to black.
        lower_red1 = np.array([0, 100, 100])
        upper_red1 = np.array([10, 255, 255])
        mask1 = cv2.inRange(hsv, lower_red1, upper_red1)

        lower_red2 = np.array([160, 100, 100])
        upper_red2 = np.array([179, 255, 255])
        mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
        
        mask = cv2.bitwise_or(mask1, mask2)

        M = cv2.moments(mask)

        cmd = Twist()

        self.loop_counter += 1

        if self.obstacle_detected:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            self.publisher_.publish(cmd)

            self.get_logger().info("Target reached (or obstacle detected)! Stopping.")
            raise SystemExit
        else:
            # m00 = white area ~ red area
            if M['m00'] > 0:
                # Avg x-coordinate of the white (~red) area
                cx = int(M['m10'] / M['m00'])
                # image is 640 x 480 -> The x-center is at 320
                error = 320 - cx

                # P-controller logic
                cmd.angular.z = float(error) * 0.005
                cmd.linear.x = 0.2
                
                if self.loop_counter % 10 == 0:
                    self.get_logger().info(f"Distance: {self.min_front_dist:.2f}, Target: X={cx}, Turn: {cmd.angular.z:.2f}")
            else:
                cmd.linear.x = 0.0
                cmd.angular.z = 1.0
                
                if self.loop_counter % 10 == 0:
                    self.get_logger().info("Looking for the target...")
        
        self.publisher_.publish(cmd)
        cv2.imshow("Camera", cv_image)
        cv2.imshow("Mask", mask)
        cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    node = VisualServoingNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
