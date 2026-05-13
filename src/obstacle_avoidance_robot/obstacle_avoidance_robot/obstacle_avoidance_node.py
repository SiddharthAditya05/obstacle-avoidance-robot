#!/usr/bin/env python3
"""
obstacle_avoidance_node.py

ROS2 Python node for autonomous obstacle avoidance.

Subscribes to: /scan  (sensor_msgs/LaserScan)
Publishes to:  /cmd_vel (geometry_msgs/Twist)

Algorithm:
  - Divides LiDAR scan into sectors (front, front-left, front-right)
  - If obstacle detected ahead → rotate away
  - If path clear → move forward
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import math


class ObstacleAvoidanceNode(Node):
    """
    A ROS2 node that implements reactive obstacle avoidance.
    
    Inherits from rclpy.node.Node which provides all ROS2 functionality.
    """

    def __init__(self):
        """
        Constructor: called when the node is created.
        Sets up subscribers, publishers, and configuration parameters.
        """
        # Initialize the Node with a name
        # This name appears in ros2 node list, ros2 topic list, etc.
        super().__init__('obstacle_avoidance_node')

        # ============================================================
        # PARAMETERS
        # These control the behavior of the robot.
        # Using ROS2 parameters allows changing them without recompiling.
        # ============================================================
        
        # Declare parameters with default values
        self.declare_parameter('forward_speed', 0.5)       # m/s
        self.declare_parameter('rotation_speed', 2.0)     # rad/s
        self.declare_parameter('stop_distance', 0.4)     # meters
        self.declare_parameter('slow_distance', 0.8)      # meters
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')

        # Read the parameter values
        self.forward_speed  = self.get_parameter('forward_speed').value
        self.rotation_speed = self.get_parameter('rotation_speed').value
        self.stop_distance  = self.get_parameter('stop_distance').value
        self.slow_distance  = self.get_parameter('slow_distance').value
        scan_topic          = self.get_parameter('scan_topic').value
        cmd_vel_topic       = self.get_parameter('cmd_vel_topic').value

        # ============================================================
        # STATE VARIABLES
        # ============================================================
        self.last_scan = None             # Stores the latest LaserScan message
        self.rotation_direction = 1.0    # +1 = left, -1 = right
        self.state = 'FORWARD'           # Current behavior state
        self.turn_counter = 0            # How long we've been turning

        # ============================================================
        # SUBSCRIBER
        # Creates a subscription to the /scan topic.
        # Every time a new LaserScan message arrives, scan_callback() is called.
        # Queue size 10 means: buffer up to 10 unprocessed messages.
        # ============================================================
        self.scan_subscriber = self.create_subscription(
            LaserScan,           # Message type
            scan_topic,          # Topic name
            self.scan_callback,  # Callback function
            10                   # Queue size (QoS history depth)
        )
        self.get_logger().info(f'Subscribed to {scan_topic}')

        # ============================================================
        # PUBLISHER
        # Creates a publisher on the /cmd_vel topic.
        # We call self.cmd_vel_publisher.publish(msg) to send commands.
        # ============================================================
        self.cmd_vel_publisher = self.create_publisher(
            Twist,             # Message type
            cmd_vel_topic,     # Topic name
            10                 # Queue size
        )
        self.get_logger().info(f'Publishing to {cmd_vel_topic}')

        # ============================================================
        # TIMER (Safety stop)
        # Publishes zero velocity if no scan received for 1 second.
        # This is a safety feature — if LiDAR stops working, robot stops.
        # ============================================================
        self.safety_timer = self.create_timer(
            1.0,                    # Period in seconds
            self.safety_callback    # Function to call
        )
        self.scan_received_recently = False

        self.get_logger().info('=== Obstacle Avoidance Node Started ===')
        self.get_logger().info(f'Forward speed:  {self.forward_speed} m/s')
        self.get_logger().info(f'Rotation speed: {self.rotation_speed} rad/s')
        self.get_logger().info(f'Stop distance:  {self.stop_distance} m')
        self.get_logger().info(f'Slow distance:  {self.slow_distance} m')

    # ================================================================
    def scan_callback(self, msg: LaserScan):
        """
        Called automatically every time a new LaserScan message arrives.
        
        This is the heart of the obstacle avoidance algorithm.
        
        Args:
            msg: LaserScan message containing distance measurements
        """
        self.scan_received_recently = True
        self.last_scan = msg

        # ============================================================
        # STEP 1: Extract sector distances
        # ============================================================
        sectors = self.analyze_scan(msg)

        # ============================================================
        # STEP 2: Make decision based on sectors
        # ============================================================
        twist = self.make_decision(sectors)

        # ============================================================
        # STEP 3: Publish the velocity command
        # ============================================================
        self.cmd_vel_publisher.publish(twist)

    # ================================================================
    def analyze_scan(self, msg: LaserScan) -> dict:
        """
        Analyzes the LaserScan data and returns minimum distances
        for different sectors around the robot.
        
        Returns a dictionary with sector distances:
          {
            'front':       float (min distance directly ahead)
            'front_left':  float (min distance front-left diagonal)
            'front_right': float (min distance front-right diagonal)
            'left':        float (min distance to the left)
            'right':       float (min distance to the right)
          }
        """
        ranges = msg.ranges
        num_ranges = len(ranges)

        # Clamp infinite/NaN values to a large number
        # (inf means no obstacle detected in that direction)
        def clean_range(r):
            if math.isinf(r) or math.isnan(r):
                return msg.range_max
            if r < msg.range_min:
                return msg.range_max
            return r

        clean_ranges = [clean_range(r) for r in ranges]

        # ============================================================
        # SECTOR DEFINITIONS
        # For a 360-sample scan from -π to +π:
        #
        #   Angle 0 (front) is at index: num_ranges/2 = index 180
        #   Each index covers: 360°/360 = 1° = 0.01745 rad
        #
        # Sector boundaries (in indices):
        #   Front:        [160, 200]  = ±20° from center
        #   Front-left:   [200, 260]  = 20° to 80° (left-forward)
        #   Front-right:  [100, 160]  = -80° to -20° (right-forward)
        #   Left:         [260, 300]  = 80° to 120°
        #   Right:        [60,  100]  = -120° to -80°
        #
        # NOTE: These are approximate. The exact mapping depends on
        # how your URDF orients the lidar_link. Adjust if needed.
        # ============================================================

        # Helper to get min range in an index range (handles wrap-around)
        def sector_min(start_idx, end_idx):
            if start_idx < end_idx:
                sector = clean_ranges[start_idx:end_idx]
            else:
                # Wrap around array
                sector = clean_ranges[start_idx:] + clean_ranges[:end_idx]
            return min(sector) if sector else msg.range_max

        # Calculate sector boundaries based on actual scan size
        center = num_ranges // 2  # This is the "front" index

        # Sector: straight ahead (±20°)
        front_start = (center - 20) % num_ranges
        front_end   = (center + 20) % num_ranges

        # Sector: front-left (20° to 80°)
        fl_start = (center + 20)  % num_ranges
        fl_end   = (center + 80)  % num_ranges

        # Sector: front-right (-80° to -20°)
        fr_start = (center - 80) % num_ranges
        fr_end   = (center - 20) % num_ranges

        # Sector: left (80° to 120°)
        l_start = (center + 80)  % num_ranges
        l_end   = (center + 120) % num_ranges

        # Sector: right (-120° to -80°)
        r_start = (center - 120) % num_ranges
        r_end   = (center - 80)  % num_ranges

        sectors = {
            'front':       sector_min(front_start, front_end),
            'front_left':  sector_min(fl_start, fl_end),
            'front_right': sector_min(fr_start, fr_end),
            'left':        sector_min(l_start, l_end),
            'right':       sector_min(r_start, r_end),
        }

        return sectors

    # ================================================================
    def make_decision(self, sectors: dict) -> Twist:
        """
        Applies the obstacle avoidance state machine.
        
        States:
          FORWARD  → Moving straight ahead
          TURNING  → Rotating to avoid obstacle
          CAUTIOUS → Near obstacle, slowing down
          
        Returns:
          Twist message with appropriate velocities
        """
        twist = Twist()

        front       = sectors['front']
        front_left  = sectors['front_left']
        front_right = sectors['front_right']

        # ============================================================
        # STATE MACHINE
        # ============================================================

        if front < self.stop_distance:
            # OBSTACLE DIRECTLY AHEAD — must rotate
            self.state = 'TURNING'
            self.turn_counter += 1

            # Choose rotation direction:
            # Turn toward whichever side has MORE space
            if self.turn_counter == 1:
                # First detection — pick direction based on available space
                if front_left > front_right:
                    self.rotation_direction = 1.0   # Turn left
                    direction_str = "LEFT"
                else:
                    self.rotation_direction = -1.0  # Turn right
                    direction_str = "RIGHT"
                self.get_logger().info(
                    f'[TURNING {direction_str}] Front={front:.2f}m '
                    f'FL={front_left:.2f}m FR={front_right:.2f}m'
                )

            # Stop forward motion, rotate in place
            twist.linear.x  = 0.0
            twist.angular.z = self.rotation_speed * self.rotation_direction

        elif front < self.slow_distance:
            # OBSTACLE NEARBY — slow down and start preparing to turn
            self.state = 'CAUTIOUS'
            self.turn_counter = 0  # Reset turn counter

            self.get_logger().debug(
                f'[CAUTIOUS] Front={front:.2f}m'
            )

            # Move slowly and start drifting toward clearer side
            twist.linear.x = self.forward_speed * 0.5

            # Gentle turn toward the more open side
            if front_left > front_right:
                twist.angular.z = self.rotation_speed * 0.3   # gentle left
            else:
                twist.angular.z = -self.rotation_speed * 0.3  # gentle right

        else:
            # PATH IS CLEAR — move forward
            self.state = 'FORWARD'
            self.turn_counter = 0  # Reset turn counter

            twist.linear.x  = self.forward_speed
            twist.angular.z = 0.0

        return twist

    # ================================================================
    def safety_callback(self):
        """
        Called every 1 second by the safety timer.
        
        If we haven't received a scan recently, publish zero velocity
        to stop the robot. This prevents runaway behavior if the
        LiDAR stops publishing.
        """
        if not self.scan_received_recently:
            self.get_logger().warn(
                'No scan data received! Stopping robot for safety.'
            )
            # Publish stop command
            stop_cmd = Twist()
            stop_cmd.linear.x  = 0.0
            stop_cmd.angular.z = 0.0
            self.cmd_vel_publisher.publish(stop_cmd)

        # Reset the flag for the next second
        self.scan_received_recently = False


# ==================================================================
# MAIN FUNCTION
# Called when the script is run directly
# ==================================================================
def main(args=None):
    """
    Entry point for the node.
    
    args: Command line arguments (passed by ROS2 launch system)
    """
    # Initialize ROS2 communication
    # This MUST be called before creating any nodes
    rclpy.init(args=args)

    # Create our node instance
    # This calls __init__ above
    node = ObstacleAvoidanceNode()

    try:
        # spin() keeps the node alive and processes callbacks
        # It blocks here until Ctrl+C is pressed or node is shut down
        rclpy.spin(node)

    except KeyboardInterrupt:
        # User pressed Ctrl+C — clean shutdown
        node.get_logger().info('Keyboard interrupt — shutting down...')

    finally:
        # Always publish a stop command when shutting down
        stop_cmd = Twist()
        node.cmd_vel_publisher.publish(stop_cmd)
        node.get_logger().info('Published stop command. Node destroyed.')

        # Clean up
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()