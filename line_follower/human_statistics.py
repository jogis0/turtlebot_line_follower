#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from gpiozero import DigitalInputDevice
import math

SENSOR_PINS = [17, 27, 22, 23, 24]
NEAR_PIN = 6
CLP_PIN = 25

SENSOR_WEIGHTS = [-2, -1, 0, 1, 2]

LOOP_RATE = 0.01

class HumanBenchmarkTracker(Node):
    def __init__(self):
        super().__init__('human_benchmark_node')
        
        # Publishers & Subscribers
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        
        # Hardware Setup
        self.sensors_ = [DigitalInputDevice(pin) for pin in SENSOR_PINS]
        self.near_sensor = DigitalInputDevice(NEAR_PIN)
        self.clp_switch = DigitalInputDevice(CLP_PIN)
        
        # Tracking Variables
        self.tracking_active = False
        self.start_time = None
        self.total_distance = 0.0
        self.last_x = None
        self.last_y = None
        
        # Accuracy Tracking 
        self.total_readings = 0
        self.perfect_center_readings = 0
        
        # Countdown Setup
        self.countdown_val = 5
        self.countdown_timer = self.create_timer(1.0, self.countdown_tick)
        self.stats_timer = None
        
        self.get_logger().info('BENCHMARK MODE STARTED.')

    def countdown_tick(self):
        if self.countdown_val > 0:
            self.get_logger().info(f"Tracking starts in: {self.countdown_val}...")
            self.countdown_val -= 1
        else:
            self.get_logger().info("--- TRACKING ACTIVE ---")
            self.tracking_active = True
            self.start_time = self.get_clock().now()
            
            self.countdown_timer.destroy()
            self.stats_timer = self.create_timer(LOOP_RATE, self.track_stats)

    def odom_callback(self, msg):
        curr_x = msg.pose.pose.position.x
        curr_y = msg.pose.pose.position.y

        if self.tracking_active and self.last_x is not None and self.last_y is not None:
            dist = math.sqrt((curr_x - self.last_x)**2 + (curr_y - self.last_y)**2)
            # Filter minimal noise
            if 0.0005 < dist < 0.1:
                self.total_distance += dist
            
        self.last_x = curr_x
        self.last_y = curr_y

    def read_sensors(self):
        return [sensor.is_active for sensor in self.sensors_]

    def track_stats(self):
        if self.clp_switch.is_active:
            self.get_logger().warn("FINISH LINE / OBSTACLE DETECTED! STOPPING.")
            self.finish_run()
            return

        sensor_states = self.read_sensors()

        self.total_readings += 1
        if any(sensor_states):
            if sensor_states[2]: # Center sensor
                self.perfect_center_readings += 1

        # Log Live Stats
        self.log_diagnostics()

    def finish_run(self):
        # stop_msg = Twist()
        # self.publisher_.publish(stop_msg)
        
        # Print Final Report
        self.log_diagnostics(final=True)
        
        # Shutdown
        self.tracking_active = False
        if self.stats_timer:
            self.stats_timer.destroy()
        
        raise KeyboardInterrupt 

    def log_diagnostics(self, final=False):
        if not self.start_time:
            return

        elapsed_time = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
        
        accuracy = 0.0
        if self.total_readings > 0:
            accuracy = (self.perfect_center_readings / self.total_readings) * 100

        if final or (int(elapsed_time * 10) % 20 == 0):
            header = "--- FINAL BENCHMARK REPORT ---" if final else "--- Live Human Stats ---"
            self.get_logger().info(
                f"\n{header}\n"
                f"Total Distance: {self.total_distance:.2f} m\n"
                f"Total Time:     {elapsed_time:.2f} s\n"
                f"Line Accuracy:  {accuracy:.1f} %\n"
                f"------------------------------"
            )

def main(args=None):
    rclpy.init(args=args)
    node = HumanBenchmarkTracker()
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