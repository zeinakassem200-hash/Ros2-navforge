import math 
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Int8
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

MOTION_STRAIGHT = 0
MOTION_RIGHT = 1
MOTION_LEFT = 2


class EncoderImuTracker(Node):

    def __init__(self):
        super().__init__('encoder_imu_tracker')
        self.left_wheel_joint = 'left_wheel_joint'
        self.right_wheel_joint = 'right_wheel_joint'
        self.wheel_radius = 0.1

        self.prev_left_pos = None
        self.prev_right_pos = None
        self.prev_enc_time = None

        self.motion = MOTION_STRAIGHT
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.last_imu_time = None
        self.vx=0.0
        self.vy=0.0
        self.gyro_z = 0.0

        self.joint_sub = self.create_subscription(
            JointState, '/joint_states', self.joints_callback, 10
        )
        self.imu_sub = self.create_subscription(
            Imu, '/imu', self.imu_callback, 10
        )
        self.motion_sub = self.create_subscription(
            Int8, '/motion', self.motion_callback, 10
        )
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
    

    def motion_callback(self, msg: Int8):
        """Save motion state (0=straight, 1=right, 2=left)."""
        self.motion = msg.data

    def imu_callback(self, msg: Imu):
        self.gyro_z = msg.angular_velocity.z
        current_time = self.get_clock().now()
        if self.last_imu_time is not None:
            dt = (current_time - self.last_imu_time).nanoseconds / 1e9
            if dt > 0.0:
                self.theta += self.gyro_z * dt
                self.theta = math.atan2(math.sin(self.theta), math.cos(self.theta))

        self.last_imu_time = current_time
        now_ns = current_time.nanoseconds
        odom = Odometry()
        odom.header.stamp.sec = int(now_ns // 1_000_000_000)
        odom.header.stamp.nanosec = int(now_ns % 1_000_000_000)
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation = self.quaternion_from_yaw(self.theta)
        odom.twist.twist.linear.x = self.vx
        odom.twist.twist.linear.y = self.vy
        odom.twist.twist.linear.z = 0.0
        odom.twist.twist.angular.z = self.gyro_z
        odom.twist.twist.angular.x= 0.0
        odom.twist.twist.angular.y= 0.0
        self.odom_pub.publish(odom)
       
       

        
    def joints_callback(self, msg: JointState):
        current_time = self.get_clock().now()

        if (
            self.left_wheel_joint not in msg.name
            or self.right_wheel_joint not in msg.name
        ):
            return

        lind = msg.name.index(self.left_wheel_joint)
        rind = msg.name.index(self.right_wheel_joint)
        if lind >= len(msg.position) or rind >= len(msg.position):
            return

        leftpos = msg.position[lind]
        rightpos = msg.position[rind]

        if self.prev_left_pos is None or self.prev_right_pos is None:
            self.prev_left_pos = leftpos
            self.prev_right_pos = rightpos
            self.prev_enc_time = current_time
            return

        d_left = (leftpos - self.prev_left_pos) * self.wheel_radius
        d_right = (rightpos - self.prev_right_pos) * self.wheel_radius
        distance = 0.5 * (d_left + d_right)

        self.prev_left_pos = leftpos
        self.prev_right_pos = rightpos

        self.x += distance * math.cos(self.theta)
        self.y += distance * math.sin(self.theta)

        if lind < len(msg.velocity) and rind < len(msg.velocity):
            left_wheel_vel = msg.velocity[lind] * self.wheel_radius
            right_wheel_vel = msg.velocity[rind] * self.wheel_radius
            vel = 0.5 * (left_wheel_vel + right_wheel_vel)
        else:
            dt = (current_time - self.prev_enc_time).nanoseconds / 1e9
            vel = (distance / dt) if dt > 0.0 else 0.0

        self.vx = vel
        self.vy = 0.0
        self.prev_enc_time = current_time
        self.tf_broadcaster = TransformBroadcaster(self)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'

        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = math.sin(self.theta / 2.0)
        t.transform.rotation.w = math.cos(self.theta / 2.0)
        self.tf_broadcaster.sendTransform(t)
      

    def quaternion_from_yaw(self, theta: float) -> Quaternion:
        q = Quaternion()
        q.x = 0.0
        q.y = 0.0
        q.z = math.sin(theta / 2.0)
        q.w = math.cos(theta / 2.0)
        return q


def main(args=None):
    rclpy.init(args=args)
    node = EncoderImuTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()