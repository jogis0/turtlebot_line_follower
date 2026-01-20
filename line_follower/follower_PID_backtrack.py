#!/usr/bin/env python3
import time
from gpiozero import DigitalInputDevice
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math

# Configuration
KP = 1.4
KI = 0.1 
KD = 0.1

SENSOR_PINS = [17, 27, 22, 23, 24] # S1, S2, S3, S4, S5
CLP_PIN = 25
NEAR_PIN = 6
SENSOR_WEIGHTS = [-2, -1, 0, 1, 2]

FORWARD_SPEED = 0.18
MAX_TURN_SPEED = 2.84
LOOP_RATE = 0.01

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
        
        # Logging/Tracking Variables
        self.start_time = self.get_clock().now()
        self.total_distance = 0.0
        self.last_x = None
        self.last_y = None
        self.collision_detected = False
        
        # PID State Variables
        self.prev_error = 0.0
        self.integral = 0.0
        self.last_valid_error = 0.0
        
        # Accuracy Tracking 
        self.total_readings = 0
        self.perfect_center_readings = 0
        
        self.timer_ = self.create_timer(LOOP_RATE, self.publish_movement_command)
        self.get_logger().info(f'Line Follower Initialized. PID: P={KP}, I={KI}, D={KD}')

    def odom_callback(self, msg):
        curr_x = msg.pose.pose.position.x
        curr_y = msg.pose.pose.position.y

        if self.last_x is not None and self.last_y is not None:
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

    def calculate_pid_output(self, error):
        # Proportional
        P = KP * error

        # Integral
        self.integral += error * LOOP_RATE
        self.integral = max(min(self.integral, 2.0), -2.0) 
        I = KI * self.integral

        # Derivative
        derivative = (error - self.prev_error) / LOOP_RATE
        D = KD * derivative

        angular_velocity = P + I + D
        
        self.prev_error = error
        return angular_velocity

    def publish_movement_command(self):
        twist_msg = Twist()

        if self.collision_detected or self.near_sensor.is_active:
            if not self.collision_detected:
                self.get_logger().warning("OBJECT DETECTED. STOPPING...")
                self.collision_detected = True
                self.log_diagnostics(final=True)
            
            twist_msg.linear.x = 0.0
            twist_msg.angular.z = 0.0
            self.publisher_.publish(twist_msg)
            return

        sensor_states = self.read_sensors()
        
        if any(sensor_states):
            error = self.calculate_error(sensor_states)
            
            # Save error so robot knows which way to spin
            self.last_valid_error = error 

            # Calculate PID output
            pid_output = -self.calculate_pid_output(error)
            
            twist_msg.angular.z = max(min(pid_output, MAX_TURN_SPEED), -MAX_TURN_SPEED)
            
            if abs(error) > 1.5: 
                twist_msg.linear.x = 0.0
            elif abs(error) > 0.8:
                twist_msg.linear.x = FORWARD_SPEED * 0.4
            else:
                twist_msg.linear.x = FORWARD_SPEED

        else:
            twist_msg.linear.x = 0.0
            
            if self.last_valid_error >= 0:
                twist_msg.angular.z = MAX_TURN_SPEED
            elif self.last_valid_error < 0:
                twist_msg.angular.z = -MAX_TURN_SPEED
                
            self.get_logger().info("Recovering...", once=True)
            
            self.integral = 0.0
            
        self.publisher_.publish(twist_msg)
        self.log_diagnostics()

    def log_diagnostics(self, final=False):
        elapsed_time = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
        
        accuracy = 0.0
        if self.total_readings > 0:
            accuracy = (self.perfect_center_readings / self.total_readings) * 100

        if final or (int(elapsed_time * 10) % 20 == 0):
            self.get_logger().info(
                f"\n--- Statistics ---\n"
                f"Dist: {self.total_distance:.2f}m | Time: {elapsed_time:.1f}s\n"
                f"Accuracy: {accuracy:.1f}%\n"
                f"PID P: {self.prev_error:.2f}\n"
                f"------------------"
            )

def main(args=None):
    rclpy.init(args=args)
    node = LineFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.log_diagnostics()
        node.publisher_.publish(Twist()) 
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()