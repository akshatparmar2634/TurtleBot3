#!/usr/bin/env python3

"""
Hybrid Navigation Node

This node implements a hybrid navigation approach:
1. Start with a global plan (SPA)
2. If progress stalls (e.g., robot stuck for >5s), switch into reactive mode
3. After clearing the obstacle, replan and resume global plan
"""

import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from lifecycle_msgs.srv import GetState
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import GetCostmap
from sensor_msgs.msg import LaserScan
from action_msgs.msg import GoalStatus
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy, QoSReliabilityPolicy

class HybridNavigation(Node):
    """Hybrid Navigation node for TurtleBot3."""
    
    # Navigation states
    STATE_IDLE = 0
    STATE_PLANNING = 1
    STATE_FOLLOWING_PLAN = 2
    STATE_REACTIVE = 3
    
    def __init__(self):
        """Initialize the hybrid navigation node."""
        super().__init__('hybrid_navigation')
        
        # Parameters
        self.declare_parameter('goal_x', 0.0)
        self.declare_parameter('goal_y', 0.0)
        self.declare_parameter('goal_theta', 0.0)
        self.declare_parameter('max_time', 180.0)  # Max time in seconds (3 minutes)
        self.declare_parameter('stall_timeout', 5.0)  # Seconds before switching to reactive mode
        self.declare_parameter('reactive_duration', 5.0)  # Seconds to stay in reactive mode
        self.declare_parameter('max_linear_speed', 0.15)  # m/s
        self.declare_parameter('max_angular_speed', 0.5)  # rad/s
        self.declare_parameter('min_scan_distance', 0.22)  # meters
        self.declare_parameter('bubble_radius', 0.4)  # safety bubble radius
        self.declare_parameter('progress_threshold', 0.05)  # Minimum progress required
        
        # QoS profile for sensor data
        sensor_qos = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        
        # Callback groups
        self.callback_group = ReentrantCallbackGroup()
        self.exclusive_group = MutuallyExclusiveCallbackGroup()
        
        # Action clients
        self.nav_to_pose_client = ActionClient(
            self, NavigateToPose, 'navigate_to_pose', callback_group=self.callback_group)
        
        # Publishers
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        
        # Subscribers
        self.odom_sub = self.create_subscription(
            Odometry, 'odom', self.odom_callback, 10)
        
        self.scan_sub = self.create_subscription(
            LaserScan, 'scan', self.scan_callback, sensor_qos)
        
        self.plan_sub = self.create_subscription(
            Path, '/plan', self.plan_callback, 10)
        
        # Internal state variables
        self.start_time = None
        self.current_pose = None
        self.goal_reached = False
        self.path_length = 0.0
        self.prev_pose = None
        self.prev_time = None
        self.near_collision_count = 0
        self.latest_scan = None
        self.path = None
        self.plan_received = False
        self.current_state = self.STATE_IDLE
        self.stall_start_time = None
        self.reactive_start_time = None
        self.goal_handle = None
        self.last_progress_time = None
        self.last_progress_pos = None
        self.current_goal_id = None
        
        # Timers
        self.control_timer = self.create_timer(0.1, self.control_loop, callback_group=self.exclusive_group)
        self.status_timer = self.create_timer(1.0, self.check_status, callback_group=self.exclusive_group)
        
        self.get_logger().info('Hybrid Navigation node initialized')
    
    def odom_callback(self, msg):
        """Process odometry data to track path and current pose."""
        self.current_pose = msg.pose.pose
        current_time = time.time()
        
        if self.prev_pose is None:
            self.prev_pose = self.current_pose
            self.prev_time = current_time
            self.last_progress_pos = self.current_pose
            self.last_progress_time = current_time
            return
        
        # Calculate distance
        dx = self.current_pose.position.x - self.prev_pose.position.x
        dy = self.current_pose.position.y - self.prev_pose.position.y
        distance = math.sqrt(dx*dx + dy*dy)
        
        if distance > 0.001:  # Filter out small noise movements
            self.path_length += distance
            self.prev_pose = self.current_pose
            
        # Check progress for stall detection
        if self.current_state == self.STATE_FOLLOWING_PLAN and self.last_progress_pos is not None:
            dx = self.current_pose.position.x - self.last_progress_pos.position.x
            dy = self.current_pose.position.y - self.last_progress_pos.position.y
            progress = math.sqrt(dx*dx + dy*dy)
            
            # Update progress time if we've moved enough
            if progress > self.get_parameter('progress_threshold').value:
                self.last_progress_pos = self.current_pose
                self.last_progress_time = current_time
                
                # If we were stalled, we're making progress again
                if self.stall_start_time is not None:
                    self.stall_start_time = None
                    self.get_logger().info('Progress detected, continuing plan following')
            elif self.stall_start_time is None and (current_time - self.last_progress_time) > 2.0:
                # No progress for 2 seconds, start stall timer
                self.stall_start_time = current_time
                self.get_logger().info('Potential stall detected, monitoring progress')
        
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
                elapsed_time = current_time - self.start_time
                self.get_logger().info(f'Goal reached! Time: {elapsed_time:.1f}s, Path: {self.path_length:.2f}m, Near collisions: {self.near_collision_count}')
                self.print_metrics()
                
                # Stop the robot
                stop_msg = Twist()
                self.cmd_vel_pub.publish(stop_msg)
                
                # Set state to finished to prevent further navigation
                self.current_state = self.STATE_IDLE
                
                # Cancel any active goals if needed
                if self.goal_handle is not None and self.current_state != self.STATE_REACTIVE:
                    self.cancel_goal()
    
    def scan_callback(self, msg):
        """Process laser scan data for reactive navigation and collision detection."""
        self.latest_scan = msg
        
        # Count near-collisions (min distance < 0.22m)
        min_distance = min(range for range in msg.ranges if range > 0.01)
        if min_distance < self.get_parameter('min_scan_distance').value:
            self.near_collision_count += 1
    
    def plan_callback(self, msg):
        """Store the received plan."""
        self.path = msg
        self.plan_received = True
        self.get_logger().info(f'Received global plan with {len(self.path.poses)} waypoints')
    
    def send_goal(self):
        """Send a goal to the robot using navigate_to_pose action."""
        # Reset navigation state
        self.goal_reached = False
        self.path_length = 0.0
        self.near_collision_count = 0
        self.current_state = self.STATE_PLANNING
        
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
        self.goal_handle = None
        send_goal_future = self.nav_to_pose_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.goal_response_callback)
        
        # Record start time if this is the first goal
        if self.start_time is None:
            self.start_time = time.time()
            self.last_progress_time = time.time()
        if self.start_time is None:
            self.start_time = time.time()
            self.last_progress_time = time.time()
    
    def goal_response_callback(self, future):
        """Handle the goal response."""
        goal_handle = future.result()
        
        if not goal_handle.accepted:
            self.get_logger().error('Goal rejected')
            self.current_state = self.STATE_IDLE
            return
        
        self.goal_handle = goal_handle
        self.current_goal_id = goal_handle.goal_id
        self.get_logger().info(f'Goal accepted with ID: {self.current_goal_id}')
        
        # Request result
        self.current_state = self.STATE_FOLLOWING_PLAN
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.get_result_callback)
        
        # Reset progress tracking
        self.stall_start_time = None
        self.last_progress_time = time.time()
        if self.current_pose is not None:
            self.last_progress_pos = self.current_pose
    
    def get_result_callback(self, future):
        """Handle the goal result."""
        if self.current_state == self.STATE_REACTIVE:
            # We're in reactive mode, ignore the result
            return
            
        result = future.result().result
        status = future.result().status
        
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Goal execution succeeded')
            self.goal_reached = True
        elif status == GoalStatus.STATUS_ABORTED:
            self.get_logger().info('Goal execution aborted')
        elif status == GoalStatus.STATUS_CANCELED:
            self.get_logger().info('Goal execution canceled')
        else:
            self.get_logger().info(f'Goal execution finished with status: {status}')
        
        # Only try sending a new goal if we haven't reached the destination and are not finished
        if self.current_state == self.STATE_FOLLOWING_PLAN and not self.goal_reached:
            self.current_state = self.STATE_IDLE
            # Try sending a new goal if we haven't reached the destination yet
            self.send_goal()
        else:
            # If goal is reached or canceled due to goal completion, stop navigation
            if self.goal_reached:
                self.current_state = self.STATE_IDLE
                self.get_logger().info('Navigation completed successfully')
    
    def cancel_goal(self):
        """Cancel the current navigation goal."""
        if self.goal_handle is None:
            return
            
        self.get_logger().info('Cancelling current goal')
        
        # Use the goal handle's cancel_goal method
        cancel_future = self.goal_handle.cancel_goal_async()
        self.goal_handle = None
    
    def reactive_navigation(self):
        """Execute reactive navigation for obstacle avoidance."""
        if self.current_pose is None or self.latest_scan is None:
            # Not enough data yet
            cmd_vel = Twist()
            self.cmd_vel_pub.publish(cmd_vel)
            return
            
        # Get goal position
        goal_x = self.get_parameter('goal_x').value
        goal_y = self.get_parameter('goal_y').value
        
        # Calculate angle to goal in robot frame
        dx = goal_x - self.current_pose.position.x
        dy = goal_y - self.current_pose.position.y
        
        # Extract orientation quaternion
        qx = self.current_pose.orientation.x
        qy = self.current_pose.orientation.y
        qz = self.current_pose.orientation.z
        qw = self.current_pose.orientation.w
        
        # Convert quaternion to Euler angles (yaw)
        siny_cosp = 2 * (qw * qz + qx * qy)
        cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        
        # Calculate angle to goal in world frame
        goal_angle_world = math.atan2(dy, dx)
        
        # Calculate angle to goal in robot frame
        angle_to_goal = goal_angle_world - yaw
        # Normalize angle
        angle_to_goal = (angle_to_goal + math.pi) % (2 * math.pi) - math.pi
        
        # Get LiDAR data
        scan = self.latest_scan
        ranges = np.array(scan.ranges)
        angles = np.linspace(scan.angle_min, scan.angle_max, len(ranges))
        
        # Replace inf values with max range
        ranges[np.isinf(ranges)] = scan.range_max
        
        # Get bubble radius
        bubble_radius = self.get_parameter('bubble_radius').value
        
        # Apply safety bubble: reduce readings by bubble_radius
        ranges = ranges - bubble_radius
        ranges[ranges < 0] = 0.0  # Clamp negative values to zero
        
        # Find the largest gap
        gap_start_idx = None
        max_gap_size = 0
        current_gap_start = None
        
        for i in range(len(ranges)):
            if ranges[i] > 0:  # Free space
                if current_gap_start is None:
                    current_gap_start = i
            else:  # Obstacle
                if current_gap_start is not None:
                    gap_size = i - current_gap_start
                    if gap_size > max_gap_size:
                        max_gap_size = gap_size
                        gap_start_idx = current_gap_start
                    current_gap_start = None
        
        # Check if we ended with an open gap
        if current_gap_start is not None:
            gap_size = len(ranges) - current_gap_start
            if gap_size > max_gap_size:
                max_gap_size = gap_size
                gap_start_idx = current_gap_start
        
        # Calculate the heading
        if gap_start_idx is not None and max_gap_size > 0:
            gap_end_idx = (gap_start_idx + max_gap_size) % len(ranges)
            gap_center_idx = (gap_start_idx + max_gap_size // 2) % len(ranges)
            gap_angle = angles[gap_center_idx]
            
            # Blend between gap center and goal direction
            # If we're far from obstacles, prefer the goal direction
            min_range = np.min(ranges[ranges > 0] if np.any(ranges > 0) else [1.0])
            blend_factor = min(min_range / 1.0, 1.0)  # Blend based on min obstacle distance
            
            target_angle = blend_factor * angle_to_goal + (1 - blend_factor) * gap_angle
        else:
            # No good gaps found, try to move away from the closest obstacle
            closest_idx = np.argmin(scan.ranges)
            escape_angle = angles[closest_idx] + math.pi  # Turn away from obstacle
            target_angle = escape_angle
        
        # Create velocity command
        cmd_vel = Twist()
        
        # Calculate linear velocity (slow down when turning)
        max_linear = self.get_parameter('max_linear_speed').value
        angular_factor = max(0, 1.0 - abs(target_angle) / math.pi)  # Reduce speed when turning
        cmd_vel.linear.x = max_linear * angular_factor
        
        # Calculate angular velocity with P controller
        max_angular = self.get_parameter('max_angular_speed').value
        kp = 1.0  # Proportional gain
        cmd_vel.angular.z = max(min(target_angle * kp, max_angular), -max_angular)
        
        # Publish command
        self.cmd_vel_pub.publish(cmd_vel)
        
    def control_loop(self):
        """Main control loop for hybrid navigation."""
        # Don't do anything if we've reached the goal
        if self.goal_reached:
            return
            
        # If we're in the idle state and we have a goal, start planning (but only if goal not reached)
        if self.current_state == self.STATE_IDLE:
            if self.start_time is None and not self.goal_reached:  # First run and goal not reached
                self.send_goal()
            return
            
        # Check for stalled progress
        if self.current_state == self.STATE_FOLLOWING_PLAN and self.stall_start_time is not None:
            stall_duration = time.time() - self.stall_start_time
            stall_timeout = self.get_parameter('stall_timeout').value
            
            if stall_duration > stall_timeout:
                self.get_logger().info(f'Stalled for {stall_duration:.1f}s, switching to reactive mode')
                
                # Cancel the current goal
                self.cancel_goal()
                
                # Switch to reactive mode
                self.current_state = self.STATE_REACTIVE
                self.reactive_start_time = time.time()
                
        # Handle reactive mode
        if self.current_state == self.STATE_REACTIVE:
            reactive_duration = time.time() - self.reactive_start_time
            max_reactive_duration = self.get_parameter('reactive_duration').value
            
            self.reactive_navigation()
            
            if reactive_duration > max_reactive_duration:
                self.get_logger().info(f'Reactive navigation completed after {reactive_duration:.1f}s, replanning')
                
                # Stop the robot before replanning
                stop_msg = Twist()
                self.cmd_vel_pub.publish(stop_msg)
                
                # Switch back to planning mode and send a new goal
                self.current_state = self.STATE_IDLE
                self.send_goal()
    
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
            stop_msg = Twist()
            self.cmd_vel_pub.publish(stop_msg)
            
            # Cancel any active goals
            if self.goal_handle is not None:
                self.cancel_goal()
                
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
    node = HybridNavigation()
    
    try:
        # Delay to make sure all topics and services are available
        rclpy.spin_once(node, timeout_sec=1.0)
        node.send_goal()
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Keyboard interrupt detected')
        node.print_metrics()
        
        # Stop the robot before shutting down
        stop_msg = Twist()
        node.cmd_vel_pub.publish(stop_msg)
        
        # Cancel any active goals
        if node.goal_handle is not None:
            node.cancel_goal()
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()