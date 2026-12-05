import math
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from scipy.integrate import cumulative_trapezoid
from sensor_msgs.msg import Imu


class ImuOdometryNode(Node):

  def __init__(self):
    super().__init__("imu_odometry_node")
    self.sub = self.create_subscription(Imu, "imu", self.call_back, 10)
    self.pub = self.create_publisher(Odometry, "odometry", 10)

    self.times = []
    self.acc_x = []
    self.acc_y = []
    self.acc_z = []

    self.vel_x = []
    self.vel_y = []
    self.vel_z = []

    self.pos_x = 0.0
    self.pos_y = 0.0
    self.pos_z = 0.0

  def call_back(self, msg: Imu):
    sec = msg.header.stamp.sec
    nanosec = msg.header.stamp.nanosec
    t = float(sec) + float(nanosec) * 1e-9

    
    if self.times and t <= self.times[-1]:
      return

    frame_id = msg.header.frame_id

    orx = msg.orientation.x
    ory = msg.orientation.y
    orz = msg.orientation.z
    orw = msg.orientation.w

    ang_vel_x = msg.angular_velocity.x
    ang_vel_y = msg.angular_velocity.y
    ang_vel_z = msg.angular_velocity.z

    lin_acc_x = msg.linear_acceleration.x
    lin_acc_y = msg.linear_acceleration.y
    lin_acc_z = msg.linear_acceleration.z

    self.times.append(t)
    self.acc_x.append(lin_acc_x)
    self.acc_y.append(lin_acc_y)
    self.acc_z.append(lin_acc_z)

    vx, vy, vz = self.process_vel()
    self.vel_x.append(vx)
    self.vel_y.append(vy)
    self.vel_z.append(vz)

    px, py, pz = self.process_pos()
    self.pos_x = px
    self.pos_y = py
    self.pos_z = pz

    self.publish_odom(
        sec=sec,
        nanosec=nanosec,
        frame_id=frame_id,
        orx=orx,
        ory=ory,
        orw=orw,
        orz=orz,
        vx=vx,
        vy=vy,
        vz=vz,
        px=px,
        py=py,
        pz=pz,
        ang_vel_x=ang_vel_x,
        ang_vel_y=ang_vel_y,
        ang_vel_z=ang_vel_z,
    )

  def _integrate_last_step(self, y_hist, t_hist):
    """Integrate the newest interval [t[-2], t[-1]] using trapezoidal rule."""
    if len(t_hist) < 2:
      return 0.0
    y_arr = np.asarray(y_hist[-2:], dtype=float)
    t_arr = np.asarray(t_hist[-2:], dtype=float)
    # cumulative_trapezoid returns shape (1,) for 2 points with initial=0.0
    return float(cumulative_trapezoid(y_arr, x=t_arr, initial=0.0)[-1])

  def process_vel(self):
    prev_vx = self.vel_x[-1] if self.vel_x else 0.0
    prev_vy = self.vel_y[-1] if self.vel_y else 0.0
    prev_vz = self.vel_z[-1] if self.vel_z else 0.0

    vx = prev_vx + self._integrate_last_step(self.acc_x, self.times)
    vy = prev_vy + self._integrate_last_step(self.acc_y, self.times)
    vz = prev_vz + self._integrate_last_step(self.acc_z, self.times)
    return vx, vy, vz

  def process_pos(self):
    px = self.pos_x + self._integrate_last_step(self.vel_x, self.times)
    py = self.pos_y + self._integrate_last_step(self.vel_y, self.times)
    pz = self.pos_z + self._integrate_last_step(self.vel_z, self.times)
    return px, py, pz

  def publish_odom(
      self,
      sec,
      nanosec,
      frame_id,
      orx,
      ory,
      orw,
      orz,
      vx,
      vy,
      vz,
      px,
      py,
      pz,
      ang_vel_x,
      ang_vel_y,
      ang_vel_z,
  ):
    msg = Odometry()
    msg.header.stamp.sec = sec
    msg.header.stamp.nanosec = nanosec
    msg.header.frame_id = frame_id if frame_id else "odom"
    msg.child_frame_id = "base_link"

    msg.pose.position.x = float(px)
    msg.pose.position.y = float(py)
    msg.pose.position.z = float(pz)

    msg.pose.orientation.x = float(orx)
    msg.pose.orientation.y = float(ory)
    msg.pose.orientation.z = float(orz)
    msg.pose.orientation.w = float(orw)

    msg.twist.linear.x = float(vx)
    msg.twist.linear.y = float(vy)
    msg.twist.linear.z = float(vz)

    msg.twist.angular.x = float(ang_vel_x)
    msg.twist.angular.y = float(ang_vel_y)
    msg.twist.angular.z = float(ang_vel_z)

    self.pub.publish(msg)


def main(args=None):
  rclpy.init(args=args)
  node = ImuOdometryNode()
  try:
    rclpy.spin(node)
  except KeyboardInterrupt:
    pass
  finally:
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
  main()