#!/usr/bin/env python3
import rclpy
import numpy as np
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

class WheelControl_Node(Node):
    def __init__(self):
        super().__init__("wheel_control_node")
        
        # Create individual publishers for each wheel joint
        self.wheel_publishers = {
            'br_wheel': self.create_publisher(Float64, '/world/pendulum_world/model/pendulum_cart/joint/br_wheel/cmd_vel', 10),
            'fr_wheel': self.create_publisher(Float64, '/world/pendulum_world/model/pendulum_cart/joint/fr_wheel/cmd_vel', 10),
            'bl_wheel': self.create_publisher(Float64, '/world/pendulum_world/model/pendulum_cart/joint/bl_wheel/cmd_vel', 10),
            'fl_wheel': self.create_publisher(Float64, '/world/pendulum_world/model/pendulum_cart/joint/fl_wheel/cmd_vel', 10)
        }
        
        # Subscribers for feedback (same as before)
        self.odom_sub = self.create_subscription(Odometry, '/model/pendulum_cart/odometry', self.get_odom, 10)
        self.joint_sub1 = self.create_subscription(JointState, '/world/pendulum_world/model/pendulum_cart/joint_state', self.joint_state_callback, 10)
        self.joint_sub2 = self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)
        
        # State variables
        self.m = 0.1     # pendulum mass
        self.M = 1.0     # cart mass
        self.L = 0.375   # pendulum length
        self.k = 0.5     # friction coefficient
        self.theta = 0.0 # pendulum angle
        self.y = 0.0     # cart position
        self.theta_dot = 0.0 # pendulum velocity
        self.y_dot = 0.0 # cart velocity
        self.target_position = 1.0  # Target position
        
        # Wheel parameters
        self.wheel_radius = 0.05
        # Control timer
        self.control_timer = self.create_timer(0.1, self.control_loop)

    def wrap_angle(self, angle):
        """Wrap angle to [-π, π] range"""
        return (angle + np.pi) % (2 * np.pi) - np.pi

    def joint_state_callback(self, msg):
        try:
            idx = msg.name.index('pendulum_pivot')
            raw_theta = msg.position[idx]      
            self.theta_dot = msg.velocity[idx]
        
            # Wrap the angle to [-π, π] range
            self.theta = self.wrap_angle(raw_theta)
    
            self.get_logger().info(
                f"[PENDULUM] raw: {raw_theta:.3f} rad, wrapped: {self.theta:.3f} rad ({np.degrees(self.theta):.1f}°), "
                f"θ̇: {self.theta_dot:.3f} rad/s",
                throttle_duration_sec=1.0
            )
        except (ValueError, IndexError) as e:
            pass

    def get_odom(self, msg):
        # Update cart position and velocity
        self.y = msg.pose.pose.position.y
        self.y_dot = msg.twist.twist.linear.y

    def set_all_wheel_velocities(self, wheel_velocity):
        """Set the same velocity for all wheels (in radians/second)"""
        msg = Float64()
        msg.data = float(wheel_velocity)
        
        for publisher in self.wheel_publishers.values():
            publisher.publish(msg)

    def control_loop(self):
        """Simple test control to move cart back and forth using wheel velocities"""
        error = self.target_position - self.y
        
        if abs(error) < 0.1:
            self.target_position = -self.target_position
        
        cart_velocity_cmd = 2.0 * error
        
        cart_velocity_cmd = max(min(cart_velocity_cmd, 3.0), -3.0)
        
        wheel_velocity_cmd = cart_velocity_cmd / self.wheel_radius
        
        self.set_all_wheel_velocities(wheel_velocity_cmd)
        
        """self.get_logger().info(
            f"Target: {self.target_position:.1f}m, "
            f"Pos: {self.y:.2f}m, "
            f"CartVel: {cart_velocity_cmd:.2f}m/s, "
            f"WheelVel: {wheel_velocity_cmd:.2f}rad/s",
            throttle_duration_sec=1.0
        )"""

def main(args=None):
    rclpy.init(args=args)
    node = WheelControl_Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
