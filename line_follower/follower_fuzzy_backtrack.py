#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from gpiozero import DigitalInputDevice
import math

# --- Configuration ---
SENSOR_PINS = [17, 27, 22, 23, 24] # S1, S2, S3, S4, S5
CLP_PIN = 25
NEAR_PIN = 6
SENSOR_WEIGHTS = [-2, -1, 0, 1, 2]

FORWARD_SPEED = 0.18
MAX_TURN_SPEED = 2.84
LOOP_RATE = 0.01

OUTPUT_PB = -2.6  # Turn Hard Right
OUTPUT_PS = -0.6  # Turn Soft Right
OUTPUT_Z  =  0.0  # Go Straight
OUTPUT_NS =  0.6  # Turn Soft Left
OUTPUT_NB =  2.6  # Turn Hard Left

class LineFollower(Node):
    def __init__(self):
        super().__init__('line_follower_node')
        
        # Publishers & Subscribers
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        
        # Hardware Setup
        self.sensors_ = [DigitalInputDevice(pin) for pin in SENSOR_PINS]
        self.near_sensor = DigitalInputDevice(NEAR_PIN)
        self.clp_switch = DigitalInputDevice(CLP_PIN)
        
        # Tracking
        self.start_time = self.get_clock().now()
        self.total_distance = 0.0
        self.last_x = None
        self.last_y = None
        self.collision_detected = False
        
        # Accuracy Tracking
        self.total_readings = 0
        self.perfect_center_readings = 0
        
        self.timer_ = self.create_timer(LOOP_RATE, self.publish_movement_command)
        self.get_logger().info('Line Follower Initialized with Fuzzy Logic Control.')

    def odom_callback(self, msg):
        curr_x = msg.pose.pose.position.x
        curr_y = msg.pose.pose.position.y
        if self.last_x is not None:
            dist = math.sqrt((curr_x - self.last_x)**2 + (curr_y - self.last_y)**2)
            if 0.0005 < dist < 0.1:
                self.total_distance += dist
        self.last_x = curr_x
        self.last_y = curr_y

    def read_sensors(self):
        return [sensor.is_active for sensor in self.sensors_]

    def calculate_error(self, sensor_states):
        active_count = 0
        weighted_sum = 0
        
        if any(sensor_states):
            self.total_readings += 1
            if sensor_states[2]: 
                self.perfect_center_readings += 1

        for i, is_active in enumerate(sensor_states):
            if is_active:
                weighted_sum += SENSOR_WEIGHTS[i]
                active_count += 1
        
        return weighted_sum / active_count if active_count > 0 else 0


    def get_membership(self, value, center, width):
        # Triangle shape: starts at center-width, peaks at center, ends at center+width
        if value <= center - width or value >= center + width: return 0.0
        elif value == center: return 1.0
        elif value < center: return (value - (center - width)) / width
        else: return ((center + width) - value) / width

    def calculate_fuzzy_output(self, error):
        # Fuzzification
        mu_NB = self.get_membership(error, -2.0, 1.0) # Negative Big
        mu_NS = self.get_membership(error, -1.0, 1.0) # Negative Small
        mu_Z  = self.get_membership(error,  0.0, 1.0) # Zero
        mu_PS = self.get_membership(error,  1.0, 1.0) # Positive Small
        mu_PB = self.get_membership(error,  2.0, 1.0) # Positive Big

        # Inference
        turn_numerator = (mu_NB * OUTPUT_NB) + \
                    (mu_NS * OUTPUT_NS) + \
                    (mu_Z  * OUTPUT_Z)  + \
                    (mu_PS * OUTPUT_PS) + \
                    (mu_PB * OUTPUT_PB)

        denominator = mu_NB + mu_NS + mu_Z + mu_PS + mu_PB

        angular_z = 0.0
        if denominator > 0:
            angular_z = turn_numerator / denominator

        # Defuzzification
        speed_numerator = (mu_Z * FORWARD_SPEED) + \
                          ((mu_NS + mu_PS) * (FORWARD_SPEED * 0.5)) + \
                          ((mu_NB + mu_PB) * 0.0)
        
        linear_x = 0.0
        if denominator > 0:
            linear_x = speed_numerator / denominator

        return angular_z, linear_x

    def publish_movement_command(self):
        twist_msg = Twist()

        if self.collision_detected or self.near_sensor.is_active:
            if not self.collision_detected:
                self.get_logger().warning("OBJECT DETECTED. STOPPING...")
                self.collision_detected = True
                self.log_diagnostics(final=True)
            
            # Force Stop
            twist_msg.linear.x = 0.0
            twist_msg.angular.z = 0.0
            self.publisher_.publish(twist_msg)
            return

        sensor_states = self.read_sensors()
        
        if any(sensor_states):
            error = self.calculate_error(sensor_states)
            self.last_valid_error = error

            angular_z, linear_x = self.calculate_fuzzy_output(error)
            
            twist_msg.linear.x = linear_x
            twist_msg.angular.z = max(min(angular_z, MAX_TURN_SPEED), -MAX_TURN_SPEED)
        else:
            twist_msg.linear.x = 0.0
            if self.last_valid_error > 0:
                twist_msg.angular.z = MAX_TURN_SPEED
            else:
                twist_msg.angular.z = -MAX_TURN_SPEED
            self.get_logger().info("Line Lost! Recovering...", once=True)
            
        self.publisher_.publish(twist_msg)
        self.log_diagnostics()

    def log_diagnostics(self, final=False):
        elapsed_time = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
        accuracy = 0.0
        if self.total_readings > 0:
            accuracy = (self.perfect_center_readings / self.total_readings) * 100

        if final or (int(elapsed_time * 10) % 20 == 0):
            self.get_logger().info(
                f"\n--- Statistics (Fuzzy) ---\n"
                f"Dist: {self.total_distance:.2f}m | Time: {elapsed_time:.1f}s\n"
                f"Accuracy: {accuracy:.1f}%\n"
                f"--------------------------"
            )


def main(args=None):
    rclpy.init(args=args)
    node = LineFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publisher_.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()