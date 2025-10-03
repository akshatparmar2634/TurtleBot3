#!/usr/bin/env python3

"""
Reactive Navigation Node

This node implements a simple obstacle avoidance approach:
1. Uses only sensor data (LiDAR)
2. Implements stop and turn avoidance method
3. No global map or preplanned path
"""

import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy, QoSReliabilityPolicy
from std_msgs.msg import Header

class ReactiveNavigation(Node):
    """Reactive navigation node for TurtleBot3 using simple obstacle avoidance."""

    def __init__(self):
        """Initialize the reactive navigation node."""
        super().__init__('reactive_navigation')
        
        # Parameters
        self.declare_parameter('goal_x', 0.0)
        self.declare_parameter('goal_y', 0.0)
        self.declare_parameter('goal_theta', 0.0)
        self.declare_parameter('max_time', 180.0)  # Max time in seconds (3 minutes)
        self.declare_parameter('max_linear_speed', 0.22)  # m/s, default for TurtleBot3 Burger
        self.declare_parameter('max_angular_speed', 0.6)  # rad/s, reduced from 1.0 for slower turning
        self.declare_parameter('min_scan_distance', 0.22)  # meters
        
        # Goal state
        self.goal_x = None
        self.goal_y = None
        self.goal_theta = None
        self.goal_active = False
        
        # QoS profile for sensor data
        sensor_qos = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        
        # Create publishers and subscribers
        self.cmd_vel_pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        
        self.odom_sub = self.create_subscription(
            Odometry, 'odom', self.odom_callback, 10)
        
        self.scan_sub = self.create_subscription(
            LaserScan, 'scan', self.scan_callback, sensor_qos)
        
        # Timer for control loop
        self.timer = self.create_timer(0.1, self.control_loop)
        
        # Internal state variables
        self.start_time = None
        self.current_pose = None
        self.goal_reached = False
        self.path_length = 0.0
        self.prev_pose = None
        self.near_collision_count = 0
        self.latest_scan = None
        
        # Robot orientation for navigation
        self.robot_pose = 0.0  # Current robot orientation
        
        # Timer to check goal status
        self.status_timer = self.create_timer(1.0, self.check_status)
        
        self.get_logger().info('Reactive Navigation node initialized')
        
        # Start navigation
        self.start_time = time.time()
    
    def odom_callback(self, msg):
        """Process odometry data to track path length and robot pose."""
        if self.prev_pose is None:
            self.get_logger().info('Received first odometry message')
            self.prev_pose = msg.pose.pose
            self.current_pose = msg.pose.pose
            
            # Initialize robot pose for state machine
            qx = msg.pose.pose.orientation.x
            qy = msg.pose.pose.orientation.y
            qz = msg.pose.pose.orientation.z
            qw = msg.pose.pose.orientation.w
            siny_cosp = 2 * (qw * qz + qx * qy)
            cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
            self.robot_pose = math.atan2(siny_cosp, cosy_cosp)
            return
            
        # Update current pose
        self.current_pose = msg.pose.pose
        
        # Update robot pose for state machine
        qx = msg.pose.pose.orientation.x
        qy = msg.pose.pose.orientation.y
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w
        siny_cosp = 2 * (qw * qz + qx * qy)
        cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
        self.robot_pose = math.atan2(siny_cosp, cosy_cosp)
        
        # Calculate distance
        dx = self.current_pose.position.x - self.prev_pose.position.x
        dy = self.current_pose.position.y - self.prev_pose.position.y
        distance = math.sqrt(dx*dx + dy*dy)
        
        if distance > 0.001:  # Filter out small noise movements
            self.path_length += distance
            self.prev_pose = self.current_pose
            
        # Check if we reached goal
        if self.start_time is not None:
            # Get goal pose
            goal_x = self.get_parameter('goal_x').value
            goal_y = self.get_parameter('goal_y').value
            
            # Calculate distance to goal
            dx = self.current_pose.position.x - goal_x
            dy = self.current_pose.position.y - goal_y
            distance_to_goal = math.sqrt(dx*dx + dy*dy)
            
            if distance_to_goal < 0.3 and not self.goal_reached:
                self.goal_reached = True
                elapsed_time = time.time() - self.start_time
                self.get_logger().info(f'Goal reached! Time: {elapsed_time:.1f}s, Path: {self.path_length:.2f}m, Near collisions: {self.near_collision_count}')
                self.print_metrics()
                
                # Stop the robot
                twist_msg = Twist()
                stop_msg = TwistStamped()
                stop_msg.header = Header()
                stop_msg.header.stamp = self.get_clock().now().to_msg()
                stop_msg.twist = twist_msg
                self.cmd_vel_pub.publish(stop_msg)
    
    def scan_callback(self, msg):
        """Process laser scan data for obstacle detection."""
        if self.latest_scan is None:
            self.get_logger().info('Received first laser scan')
            
        self.latest_scan = msg
        
        # Count near-collisions using minimum distance
        ranges = np.array(msg.ranges)
        valid_ranges = ranges[(ranges > 0.01) & (ranges < msg.range_max)]
        if len(valid_ranges) > 0:
            min_distance = np.min(valid_ranges)
            if min_distance < self.get_parameter('min_scan_distance').value:
                self.near_collision_count += 1
    
    def control_loop(self):
        """Enhanced reactive navigation with goal-directed obstacle avoidance."""
        if self.current_pose is None or self.latest_scan is None:
            return
        if not self.goal_active or self.goal_reached:
            return
        if self.goal_x is None or self.goal_y is None:
            return
            
        # Calculate distance and angle to goal
        dx = self.goal_x - self.current_pose.position.x
        dy = self.goal_y - self.current_pose.position.y
        distance_to_goal = math.sqrt(dx*dx + dy*dy)
        goal_angle_world = math.atan2(dy, dx)
        angle_to_goal = goal_angle_world - self.robot_pose
        # Normalize angle to [-pi, pi]
        angle_to_goal = (angle_to_goal + math.pi) % (2 * math.pi) - math.pi
        
        # Get laser scan data
        scan = self.latest_scan
        ranges = np.array(scan.ranges)
        angles = np.linspace(scan.angle_min, scan.angle_max, len(ranges))
        
        # Replace inf values with max range
        ranges[np.isinf(ranges)] = scan.range_max
        ranges[ranges == 0] = scan.range_max  # Replace zero values
        
        # Safety parameters
        safe_distance = 0.5  # meters
        collision_distance = 0.2  # meters - emergency stop threshold
        max_linear_speed = self.get_parameter('max_linear_speed').value
        max_angular_speed = self.get_parameter('max_angular_speed').value
        
        # Find minimum distance to obstacles
        min_obstacle_distance = np.min(ranges)
        
        # Calculate potential field forces
        # Attractive force towards goal
        attractive_force_x = dx / distance_to_goal if distance_to_goal > 0 else 0
        attractive_force_y = dy / distance_to_goal if distance_to_goal > 0 else 0
        
        # Repulsive forces from obstacles
        repulsive_force_x = 0.0
        repulsive_force_y = 0.0
        
        for i, (angle, range_val) in enumerate(zip(angles, ranges)):
            if range_val < safe_distance:
                # Calculate repulsive force
                obstacle_x = range_val * math.cos(angle + self.robot_pose)
                obstacle_y = range_val * math.sin(angle + self.robot_pose)
                
                # Force magnitude inversely proportional to distance
                force_magnitude = (safe_distance - range_val) / safe_distance
                force_magnitude = force_magnitude ** 2  # Square for stronger repulsion
                
                # Direction away from obstacle
                if range_val > 0.01:  # Avoid division by zero
                    force_x = -obstacle_x / range_val * force_magnitude
                    force_y = -obstacle_y / range_val * force_magnitude
                    repulsive_force_x += force_x
                    repulsive_force_y += force_y
        
        # Combine forces
        total_force_x = attractive_force_x + repulsive_force_x * 2.0  # Weight repulsive higher
        total_force_y = attractive_force_y + repulsive_force_y * 2.0
        
        # Calculate desired heading
        if abs(total_force_x) > 0.01 or abs(total_force_y) > 0.01:
            desired_heading = math.atan2(total_force_y, total_force_x)
            heading_error = desired_heading - self.robot_pose
            # Normalize angle
            heading_error = (heading_error + math.pi) % (2 * math.pi) - math.pi
        else:
            heading_error = angle_to_goal
        
        # Emergency stop if too close to obstacle
        if min_obstacle_distance < collision_distance:
            linear_vel = 0.0
            angular_vel = max_angular_speed * 0.3 if heading_error > 0 else -max_angular_speed * 0.3  # Reduced to 30% speed
            self.get_logger().warn(f'Emergency stop! Obstacle at {min_obstacle_distance:.2f}m', throttle_duration_sec=1.0)
        else:
            # Calculate velocities
            # Linear velocity: reduce when turning or near obstacles
            angle_factor = max(0.1, 1.0 - abs(heading_error) / math.pi)
            distance_factor = min(1.0, min_obstacle_distance / safe_distance)
            linear_vel = max_linear_speed * angle_factor * distance_factor
            
            # Angular velocity: proportional to heading error with reduced gain
            kp_angular = 1.0  # Reduced from 2.0 to 1.0 for slower turning
            angular_vel = max(min(heading_error * kp_angular, max_angular_speed * 0.5), -max_angular_speed * 0.5)  # Limited to 50% max speed
        
        # Apply minimum turning radius - stop if need to turn sharply
        if abs(heading_error) > math.pi / 3:  # 60 degrees
            linear_vel = 0.0
        
        # Create and publish velocity command
        self.update_cmd_vel(linear_vel, angular_vel)
        
        # Logging every 2 seconds
        current_time = time.time()
        if not hasattr(self, 'last_log_time') or current_time - self.last_log_time > 2.0:
            self.get_logger().info(f'Goal distance: {distance_to_goal:.2f}m, Min obstacle: {min_obstacle_distance:.2f}m, Heading error: {math.degrees(heading_error):.1f}°')
            self.last_log_time = current_time
            
    def update_cmd_vel(self, linear, angular):
        """Update velocity command like in C++ code."""
        # Create TwistStamped message
        cmd_vel = TwistStamped()
        cmd_vel.header = Header()
        cmd_vel.header.stamp = self.get_clock().now().to_msg()
        cmd_vel.twist.linear.x = linear
        cmd_vel.twist.angular.z = angular
        
        # Publish command
        self.cmd_vel_pub.publish(cmd_vel)
    
    def check_status(self):
        """Check if we've exceeded the maximum time limit."""
        if self.start_time is None:
            return
        
        elapsed_time = time.time() - self.start_time
        max_time = self.get_parameter('max_time').value
        
        if elapsed_time > max_time and not self.goal_reached:
            self.get_logger().info(f'Max time ({max_time}s) exceeded. Navigation failed.')
            self.print_metrics()
            
            # Stop the robot
            twist_msg = Twist()
            stop_msg = TwistStamped()
            stop_msg.header = Header()
            stop_msg.header.stamp = self.get_clock().now().to_msg()
            stop_msg.twist = twist_msg
            self.cmd_vel_pub.publish(stop_msg)
            
            self.goal_reached = True  # To avoid printing multiple times
    
    def send_goal(self):
        """Send a goal to start reactive navigation."""
        # Get goal parameters
        self.goal_x = self.get_parameter('goal_x').value
        self.goal_y = self.get_parameter('goal_y').value
        self.goal_theta = self.get_parameter('goal_theta').value
        
        # Log info
        self.get_logger().info(f'Starting reactive navigation to goal: x={self.goal_x}, y={self.goal_y}, theta={self.goal_theta}')
        
        # Initialize navigation
        self.start_time = time.time()
        self.goal_reached = False
        self.path_length = 0.0
        self.near_collision_count = 0
        self.goal_active = True  # Set the goal as active
        
    def cancel_goal(self):
        """Cancel the current navigation goal."""
        if self.goal_active:
            self.goal_active = False
            self.goal_reached = False
            
            # Stop the robot
            twist_msg = Twist()
            stop_msg = TwistStamped()
            stop_msg.header = Header()
            stop_msg.header.stamp = self.get_clock().now().to_msg()
            stop_msg.twist = twist_msg
            self.cmd_vel_pub.publish(stop_msg)
            
            self.get_logger().info('Goal cancelled')
            self.print_metrics()

    def print_metrics(self):
        """Print the navigation metrics."""
        success = 1 if self.goal_reached else 0
        elapsed_time = time.time() - self.start_time if self.start_time else 0.0
        
        self.get_logger().info('------- NAVIGATION METRICS -------')
        self.get_logger().info(f'Success: {success}')
        self.get_logger().info(f'Time: {elapsed_time:.2f} seconds')
        self.get_logger().info(f'Path length: {self.path_length:.2f} meters')
        self.get_logger().info(f'Near collisions: {self.near_collision_count}')
        self.get_logger().info('--------------------------------')

def main():
    """Main function."""
    rclpy.init()
    node = ReactiveNavigation()
    
    try:
        # Delay to make sure all topics and services are available
        rclpy.spin_once(node, timeout_sec=1.0)
        node.send_goal()
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Keyboard interrupt detected')
        node.print_metrics()
        
        # Stop the robot before shutting down
        twist_msg = Twist()
        stop_msg = TwistStamped()
        stop_msg.header = Header()
        stop_msg.header.stamp = node.get_clock().now().to_msg()
        stop_msg.twist = twist_msg
        node.cmd_vel_pub.publish(stop_msg)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()