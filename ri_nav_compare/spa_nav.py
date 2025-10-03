#!/usr/bin/env python3

"""
SPA (Sense-Plan-Act) Navigation Node

This node implements the classical SPA architecture:
1. Sense the environment (via map and initial pose)
2. Plan a path to the goal once
3. Act by following the plan without replanning, even if blocked
"""

import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from lifecycle_msgs.srv import GetState
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import GetCostmap
from sensor_msgs.msg import LaserScan
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy, QoSReliabilityPolicy

class SPANavigation(Node):
    """SPA Navigation node for TurtleBot3."""

    def __init__(self):
        """Initialize the SPA navigation node."""
        super().__init__('spa_navigation')
        
        # Parameters
        self.declare_parameter('goal_x', 0.0)
        self.declare_parameter('goal_y', 0.0)
        self.declare_parameter('goal_theta', 0.0)
        self.declare_parameter('max_time', 180.0)  # Max time in seconds (3 minutes)
        
        # QoS profile for sensor data
        sensor_qos = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
        )

        # Callback group for concurrent callbacks
        self.callback_group = ReentrantCallbackGroup()
        
        # Create action clients and subscribers
        self.nav_to_pose_client = ActionClient(
            self, NavigateToPose, 'navigate_to_pose', callback_group=self.callback_group)
        
        # Subscribe to odometry and laser scan
        self.odom_sub = self.create_subscription(
            Odometry, 'odom', self.odom_callback, 10)
        
        self.scan_sub = self.create_subscription(
            LaserScan, 'scan', self.scan_callback, sensor_qos)
        
        # Subscribe to plan (path)
        self.plan_sub = self.create_subscription(
            Path, '/plan', self.plan_callback, 10)
        
        # Internal state variables
        self.start_time = None
        self.goal_reached = False
        self.path_length = 0.0
        self.prev_pose = None
        self.near_collision_count = 0
        self.path = None
        self.plan_received = False
        
        # Timer to check goal status
        self.timer = self.create_timer(1.0, self.check_status)
        
        self.get_logger().info('SPA Navigation node initialized')
    
    def odom_callback(self, msg):
        """Process odometry data to track path length."""
        if self.prev_pose is None:
            self.prev_pose = msg.pose.pose
            return
        
        # Calculate distance
        dx = msg.pose.pose.position.x - self.prev_pose.position.x
        dy = msg.pose.pose.position.y - self.prev_pose.position.y
        distance = math.sqrt(dx*dx + dy*dy)
        
        if distance > 0.001:  # Filter out small noise movements
            self.path_length += distance
            self.prev_pose = msg.pose.pose
            
        # Check if we reached goal
        if self.start_time is not None:
            # Get goal pose
            goal_x = self.get_parameter('goal_x').value
            goal_y = self.get_parameter('goal_y').value
            
            # Calculate distance to goal
            dx = msg.pose.pose.position.x - goal_x
            dy = msg.pose.pose.position.y - goal_y
            distance_to_goal = math.sqrt(dx*dx + dy*dy)
            
            if distance_to_goal < 0.3 and not self.goal_reached:
                self.goal_reached = True
                elapsed_time = time.time() - self.start_time
                self.get_logger().info(f'Goal reached! Time: {elapsed_time:.1f}s, Path: {self.path_length:.2f}m, Near collisions: {self.near_collision_count}')
                self.print_metrics()
    
    def scan_callback(self, msg):
        """Process laser scan data to detect near-collisions."""
        if not msg.ranges:
            return
        
        # Count near-collisions (min distance < 0.22m)
        min_distance = min(range for range in msg.ranges if range > 0.01)
        if min_distance < 0.22:
            self.near_collision_count += 1
    
    def plan_callback(self, msg):
        """Store the received plan."""
        if not self.plan_received:
            self.path = msg
            self.plan_received = True
            self.get_logger().info(f'Received global plan with {len(self.path.poses)} waypoints')
    
    def send_goal(self):
        """Send a goal to the robot using navigate_to_pose action."""
        # Wait for action server
        while not self.nav_to_pose_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().info('Waiting for NavigateToPose action server...')
        
        # Get goal parameters
        goal_x = self.get_parameter('goal_x').value
        goal_y = self.get_parameter('goal_y').value
        goal_theta = self.get_parameter('goal_theta').value
        
        # Create goal message
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = goal_x
        goal_msg.pose.pose.position.y = goal_y
        goal_msg.pose.pose.orientation.z = math.sin(goal_theta / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(goal_theta / 2.0)
        
        # Log info
        self.get_logger().info(f'Sending goal: x={goal_x}, y={goal_y}, theta={goal_theta}')
        
        # Send goal and get future
        send_goal_future = self.nav_to_pose_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.goal_response_callback)
        
        # Record start time
        self.start_time = time.time()
    
    def goal_response_callback(self, future):
        """Handle the goal response."""
        goal_handle = future.result()
        
        if not goal_handle.accepted:
            self.get_logger().error('Goal rejected')
            return
        
        self.get_logger().info('Goal accepted')
        
        # In SPA, we don't need to monitor the goal result once it's accepted
        # We're following the initial plan regardless of outcome
    
    def check_status(self):
        """Check if we've exceeded the maximum time limit."""
        if self.start_time is None:
            return
        
        elapsed_time = time.time() - self.start_time
        max_time = self.get_parameter('max_time').value
        
        if elapsed_time > max_time and not self.goal_reached:
            self.get_logger().info(f'Max time ({max_time}s) exceeded. Navigation failed.')
            self.print_metrics()
            self.goal_reached = True  # To avoid printing multiple times
    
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
    node = SPANavigation()
    
    try:
        # Delay to make sure all topics and services are available
        rclpy.spin_once(node, timeout_sec=1.0)
        node.send_goal()
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Keyboard interrupt detected')
        node.print_metrics()
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()