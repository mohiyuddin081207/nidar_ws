import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLocalPosition, VehicleStatus

class OffboardCheckpointNode(Node):
    def __init__(self):
        super().__init__('offboard_checkpoint_node')
        self.hover_time=None
        # 1. Configure QoS profile for PX4 communication
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # 2. Publishers
        self.offboard_control_mode_pub = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', qos_profile)
        self.trajectory_setpoint_pub = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos_profile)
        self.vehicle_command_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', qos_profile)

        # 3. Subscribers
        self.vehicle_local_position_sub = self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.position_callback, qos_profile)
        self.vehicle_status_sub = self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status', self.status_callback, qos_profile)

        # 4. Variables
        self.current_pos = [0.0, 0.0, 0.0]
        self.nav_state = None
        self.checkpoint_index = 0
        
        # Define Checkpoints [North, East, Down]
        # Remember: -5.0 is 5 meters UP.
        self.checkpoints = [
            [0.0, 0.0, -5.0],   # Takeoff to 5m
            [5.0, 0.0, -5.0],   # Move 5m North
            [5.0, 5.0, -5.0],   # Move 5m East
            [0.0, 5.0, -5.0],   # Move 5m South
            [0.0, 0.0, -5.0],   # Back to start
            [0.0, 0.0, 0.0]     # Land
        ]

        # 5. Timer (PX4 needs a constant stream of setpoints at >2Hz)
        self.timer = self.create_timer(0.05, self.timer_callback) # 20Hz
        self.offboard_setpoint_counter = 0

    def position_callback(self, msg):
        self.current_pos = [msg.x, msg.y, msg.z]
        self.get_logger().info("values are being subscribed")

    def status_callback(self, msg):
        self.nav_state = msg.nav_state

    def timer_callback(self):
        # Always publish OffboardControlMode first
        self.publish_offboard_control_mode()

        if self.offboard_setpoint_counter < 10:
            self.offboard_setpoint_counter += 1
        elif self.offboard_setpoint_counter == 10:
            # Change to Offboard mode and Arm after receiving a few heartbeats
            self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
            self.arm()
            self.offboard_setpoint_counter += 1
        
        self.navigate_checkpoints()

    def navigate_checkpoints(self):
        target = self.checkpoints[self.checkpoint_index]
        self.publish_trajectory_setpoint(target[0], target[1], target[2])

        # Check if we reached the checkpoint (within 0.3 meters)
        dist = ((target[0] - self.current_pos[0])**2 + (target[1] - self.current_pos[1])**2 + (target[2] - self.current_pos[2])**2)**0.5
        self.get_logger().info(f' {self.current_pos[0]},{self.current_pos[1]},{self.current_pos[2]}')
        if dist < 0.5 and self.checkpoint_index < len(self.checkpoints) - 1:
            self.get_logger().info(f'Reached checkpoint {self.checkpoint_index}. Moving to next...')
            if self.checkpoint_index==2:
                 
                 if self.hover_time==None:
                     self.hover_time=self.get_clock().now().nanoseconds/1e9

                 if (self.get_clock().now().nanoseconds/1e9-self.hover_time )<10:
                    self.checkpoint_index =2     

                 else:
                     self.checkpoint_index=3
                        
            else:
                    self.checkpoint_index += 1

    def arm(self):
        self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

    def publish_offboard_control_mode(self):
        msg = OffboardControlMode()
        msg.position = True
        # Tells the drone to ignore the velocity fields. If you set this to True, 
        # the drone would prioritize how fast it's moving over where it actually is.
        msg.velocity = False
        msg.acceleration = False
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        #converts to micro seconds compatible with uorb system
        self.offboard_control_mode_pub.publish(msg)

    def publish_trajectory_setpoint(self, x, y, z):
        msg = TrajectorySetpoint()
        msg.position = [x, y, z]
        msg.yaw = 1.57 # Rotate to face East
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.trajectory_setpoint_pub.publish(msg)
        

    def publish_vehicle_command(self, command, p1=0.0, p2=0.0):
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = p1
        msg.param2 = p2
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.vehicle_command_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = OffboardCheckpointNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()