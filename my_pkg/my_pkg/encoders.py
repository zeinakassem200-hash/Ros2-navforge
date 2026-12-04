import math
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
import serial


class DiffDriveEncoderOdometry(Node):

  def __init__(self):
    super().__init__("diff_drive_encoder_odom")

    self.declare_parameter("port", "/dev/ttyACM0")
    self.declare_parameter("baud", 115200)
    self.declare_parameter("wheel_radius", 0.033)  
    self.declare_parameter("wheel_separation", 0.20) 
    self.declare_parameter("left_ticks_per_rev", 1000.0)
    self.declare_parameter("right_ticks_per_rev", 1000.0)
    self.declare_parameter("frame_id", "odom")
    self.declare_parameter("child_frame_id", "base_link")

    port = self.get_parameter("port").value
    baud = int(self.get_parameter("baud").value)

    self.ser = serial.Serial(port, baud, timeout=0.05)
    self.odom_pub = self.create_publisher(Odometry, "odometry", 10)

    self.prev_left_ticks = None
    self.prev_right_ticks = None
    self.prev_time_sec = None

   
    self.x = 0.0
    self.y = 0.0
    self.theta = 0.0

    self.timer = self.create_timer(0.02, self.update_odometry)  # 50 Hz

  def _parse_latest_ticks(self):
  
    latest_pair = None
    while self.ser.in_waiting > 0:
      raw_line = self.ser.readline().decode("utf-8", errors="ignore").strip()
      if not raw_line:
        continue
      parts = raw_line.split(",")
      if len(parts) != 2:
        continue
      try:
        left_ticks = int(parts[0].strip())
        right_ticks = int(parts[1].strip())
        latest_pair = (left_ticks, right_ticks)
      except ValueError:
        continue
    return latest_pair

  @staticmethod
  def _normalize_angle(angle):
    """Wrap angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))

  def update_odometry(self):
    parsed = self._parse_latest_ticks()
    if parsed is None:
      return

    left_ticks, right_ticks = parsed
    now = self.get_clock().now()
    now_sec = now.nanoseconds * 1e-9

    if (
        self.prev_left_ticks is None
        or self.prev_right_ticks is None
        or self.prev_time_sec is None
    ):
      self.prev_left_ticks = left_ticks
      self.prev_right_ticks = right_ticks
      self.prev_time_sec = now_sec
      return

    dt = now_sec - self.prev_time_sec
    if dt <= 0.0:
      return

    delta_left = left_ticks - self.prev_left_ticks
    delta_right = right_ticks - self.prev_right_ticks

    self.prev_left_ticks = left_ticks
    self.prev_right_ticks = right_ticks
    self.prev_time_sec = now_sec

    r = float(self.get_parameter("wheel_radius").value)
    wheel_sep = float(self.get_parameter("wheel_separation").value)
    tpr_l = float(self.get_parameter("left_ticks_per_rev").value)
    tpr_r = float(self.get_parameter("right_ticks_per_rev").value)

    # Wheel linear displacements
    ds_left = (2.0 * math.pi * r) * (delta_left / tpr_l)
    ds_right = (2.0 * math.pi * r) * (delta_right / tpr_r)

    # Robot center displacement and heading delta
    ds_center = 0.5 * (ds_right + ds_left)
    dtheta = (ds_right - ds_left) / wheel_sep

    # Velocities
    vx = ds_center / dt
    wz = dtheta / dt

   
    theta_mid = self.theta + 0.5 * dtheta
    self.x += ds_center * math.cos(theta_mid)
    self.y += ds_center * math.sin(theta_mid)
    self.theta = self._normalize_angle(self.theta + dtheta)

   
    qz = math.sin(0.5 * self.theta)
    qw = math.cos(0.5 * self.theta)

    msg = Odometry()
    msg.header.stamp = now.to_msg()
    msg.header.frame_id = str(self.get_parameter("frame_id").value)
    msg.child_frame_id = str(self.get_parameter("child_frame_id").value)

    msg.pose.pose.position.x = float(self.x)
    msg.pose.pose.position.y = float(self.y)
    msg.pose.pose.position.z = 0.0

    msg.pose.pose.orientation.x = 0.0
    msg.pose.pose.orientation.y = 0.0
    msg.pose.pose.orientation.z = float(qz)
    msg.pose.pose.orientation.w = float(qw)

    msg.twist.linear.x = float(vx)
    msg.twist.linear.y = 0.0
    msg.twist.linear.z = 0.0

    msg.twist.angular.x = 0.0
    msg.twist.angular.y = 0.0
    msg.twist.angular.z = float(wz)

    self.odom_pub.publish(msg)

  def destroy_node(self):
    if hasattr(self, "ser") and self.ser.is_open:
      self.ser.close()
    super().destroy_node()


def main(args=None):
  rclpy.init(args=args)
  node = DiffDriveEncoderOdometry()
  try:
    rclpy.spin(node)
  except KeyboardInterrupt:
    pass
  finally:
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
  main()