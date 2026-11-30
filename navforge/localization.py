import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu , JointState

from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion

class Localization(Node):

    def __init__(self):
        super().__init__('Localization')

        self.wheel_radius = 0.1  #take it from URDF file
        self.wheel_separation = 0.4  #take it from URDF file

        self.prev_left_position = None
        self.prev_right_position = None

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.last_imu_time = None

        self.gyro_z = 0.0
        self.accel_x = 0.0
        self.accel_y = 0.0
        self.accel_z = 0.0

        self.joint_sub = self.create_subscription(
            JointState, '/joint_states', self.joint_callback, 10
        )

        self.imu_sub = self.create_subscription(
            Imu, '/imu', self.imu_callback, 10
        )


        self.odom_pub = self.create_publisher(
             Odometry,'/my_odom',10
        )

        self.last_joint_time = None

        self.get_logger().info('Localization Node Started.')

    
    def imu_callback(self, msg: Imu):
        self.accel_x = msg.linear_acceleration.x
        self.accel_y = msg.linear_acceleration.y
        self.accel_z = msg.linear_acceleration.z

        self.gyro_z = msg.angular_velocity.z

        current_time_imu = self.get_clock().now()
        if self.last_imu_time is not None:
            dt = (current_time_imu - self.last_imu_time).nanoseconds / 1e9
            self.theta += self.gyro_z * dt
            self.theta = math.atan2(math.sin(self.theta), math.cos(self.theta))

        self.last_imu_time = current_time_imu

    def joint_callback(self, msg: JointState):

        try:
            left_index = msg.name.index('left_wheel_joint')
            right_index = msg.name.index('right_wheel_joint')
        except ValueError:
            return

        left_position = msg.position[left_index]
        right_position = msg.position[right_index]


        # Initialize on first message
        current_time = self.get_clock().now()

        if self.prev_left_position is None:
            self.prev_left_position = left_position
            self.prev_right_position = right_position
            self.last_joint_time = current_time
            return
        
        if self.last_joint_time is None:
            self.last_joint_time = current_time
            return

        dt = (current_time - self.last_joint_time).nanoseconds / 1e9

        if dt <= 0:
            return


        self.last_joint_time = current_time

        # Calculate wheel angular changes
        delta_left_angle = left_position - self.prev_left_position
        delta_right_angle = right_position - self.prev_right_position

        self.prev_left_position = left_position
        self.prev_right_position = right_position

        # Convert angular changes to wheel distances
        delta_left_distance = delta_left_angle * self.wheel_radius
        delta_right_distance = delta_right_angle * self.wheel_radius

        # Calculate linear and angular displacement
        delta_distance = (delta_left_distance + delta_right_distance) / 2.0

        delta_yaw_wheels = (delta_right_distance - delta_left_distance) / self.wheel_separation

        # Calculate velocities
        linear_velocity = delta_distance / dt

        # Use IMU angular velocity
        angular_velocity = self.gyro_z

        # Detect motion
        if abs(delta_distance) < 1e-5 and abs(delta_yaw_wheels) < 1e-5:
            direction = 'STOPPED'

        elif abs(delta_yaw_wheels) > 1e-5:

            if delta_yaw_wheels < 0:
                direction = 'TURNING RIGHT'
            else:
                direction = 'TURNING LEFT'

        elif delta_distance > 0:
            direction = 'FORWARD'

        else:
            direction = 'BACKWARD'


        # Update position using IMU heading
        self.x += delta_distance * math.cos(self.theta)
        self.y += delta_distance * math.sin(self.theta)

        self.get_logger().info(
            f'Motion: {direction:15s} | '
            f'Left Δd: {delta_left_distance:.4f}m | '
            f'Right Δd: {delta_right_distance:.4f}m | '
            f'Distance: {delta_distance:.4f}m | '
            f'Wheel ΔYaw: {math.degrees(delta_yaw_wheels):.2f}deg | '
            f'Pos: (x={self.x:.3f}, y={self.y:.3f}) | '
            f'IMU Heading: {math.degrees(self.theta):.2f}deg'
        )

        self.publish_odom(linear_velocity, angular_velocity)

    def publish_odom(self, linear_velocity, angular_velocity):

        odom_msg = Odometry()

        # Header
        odom_msg.header.stamp = self.get_clock().now().to_msg()
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'base_link'

        # Position
        odom_msg.pose.pose.position.x = self.x
        odom_msg.pose.pose.position.y = self.y
        odom_msg.pose.pose.position.z = 0.0

        # Orientation (Convert yaw to quaternion)
        odom_msg.pose.pose.orientation.x = 0.0
        odom_msg.pose.pose.orientation.y = 0.0
        odom_msg.pose.pose.orientation.z = math.sin(self.theta / 2.0)
        odom_msg.pose.pose.orientation.w = math.cos(self.theta / 2.0)

        # Linear velocity
        odom_msg.twist.twist.linear.x = linear_velocity
        odom_msg.twist.twist.linear.y = 0.0
        odom_msg.twist.twist.linear.z = 0.0

        # Angular velocity
        odom_msg.twist.twist.angular.x = 0.0
        odom_msg.twist.twist.angular.y = 0.0
        odom_msg.twist.twist.angular.z = angular_velocity

        # Publish
        self.odom_pub.publish(odom_msg)

def main(args=None):
    rclpy.init(args=args)
    node = Localization()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
