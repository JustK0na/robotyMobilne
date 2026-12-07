#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
import numpy as np
import math
import matplotlib.pyplot as plt
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import TransformStamped, PoseStamped
from tf2_ros import TransformBroadcaster


class OdomEncoders(Node):    
    def __init__(self):
        super().__init__('poseEncoders')
        self.robot_name ="pioneer4"
        self.wheel_dist = 325 # mm

        self.lastTime = None
        self.nowTime = None
        
        self.token = True

        self.firstX = np.array([0.0, 0.0, 0.0]) # [mm, mm, rad]
        self.X_imp = np.array([0.0, 0.0, 0.0]) # [mm, mm, rad]
        self.dX_imp = np.array([0.0, 0.0, 0.0])
        self.X_vel = np.array([0.0, 0.0, 0.0]) # [mm, mm, rad]
        self.dX_vel = np.array([0.0, 0.0, 0.0])


        self.lastDL = None
        self.lastDR = None

        self.A = None
        
        self.js_sub = self.create_subscription(JointState,self.robot_name+'/joint_states', self.joints_callback,10)
        self.odom_sub = self.create_subscription(Odometry,self.robot_name+'/odom', self.odom_callback,10)

        self.imp_pub = self.create_publisher(Odometry, "/robot/odom_imp", 10)
        self.vel_pub = self.create_publisher(Odometry, "/robot/odom_vel", 10)

        self.path_imp_pub = self.create_publisher(Path, "/robot/path_imp", 10)
        self.path_vel_pub = self.create_publisher(Path, "/robot/path_vel", 10)

        self.path_imp = Path()
        self.path_imp.header.frame_id = self.robot_name+'/odom'

        self.path_vel = Path()
        self.path_vel.header.frame_id = self.robot_name+'/odom'

        self.max_path_len = None

        self.timer = self.create_timer(0.02, self.state_pub)

        self.tf_broadcaster = TransformBroadcaster(self)


    def odom_callback(self, msg):        
        if self.token:
            self.token = False
            firstX = 1000 * float(msg.pose.pose.position.x)
            firstY = 1000 * float(msg.pose.pose.position.y)
            q = msg.pose.pose.orientation
            siny2 = 2 * (q.w * q.z + q.x * q.y)
            cos2 = 1 - 2 * (q.y * q.y + q.z * q.z)
            firstTh = np.arctan2(siny2, cos2)


            self.firstX = np.array([firstX, firstY, firstTh], dtype=float)
            self.A = np.array([[np.cos(firstTh), -np.sin(firstTh), 0],
                                  [np.sin(firstTh), np.cos(firstTh), 0],
                                  [0, 0, 1]])
            self.X_imp = self.firstX.copy()
            self.X_vel = self.firstX.copy()

            self.path_imp.poses.clear()
            self.path_vel.poses.clear()
        
        
    def joints_callback(self, msg):
        self.lastTime = self.nowTime
        self.nowTime = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

            
        if self.lastTime is None or self.nowTime is  None:
            return
        
        if self.A is None:
            return
        
        VL = msg.velocity[0]
        VR = msg.velocity[1]

        DL = msg.position[0]
        DR = msg.position[1]

        if self.lastDL is not None and self.lastDR is not None:
            self.update_state_imp(DL, DR)
            self.update_state_vel(VL, VR)

        self.lastDL = DL
        self.lastDR = DR

    def update_state_imp(self, DL, DR):
        dDL = OdomEncoders.compute_delta(DL, self.lastDL)
        dDR = OdomEncoders.compute_delta(DR, self.lastDR)
        dt = self.nowTime - self.lastTime
        if dt<= 0.0:
            return


        ds = (dDL+dDR)/(2*128)

        dsl = dDL/128
        dsr = dDR/128

        dTheta = (dsr-dsl)/self.wheel_dist
        dx = ds*np.cos(self.X_imp[2]+dTheta/2)
        dy = ds*np.sin(self.X_imp[2]+dTheta/2)

        dX = np.array([dx, dy, dTheta])

        X_imp_new = self.X_imp + dX

        self.dX_imp = (X_imp_new - self.X_imp)/dt
        self.X_imp = X_imp_new



    def update_state_vel(self, VL, VR):
        dt = self.nowTime - self.lastTime
        if dt<= 0.0:
            return

        v = (VL+VR)/2
        w = (VR -VL)/self.wheel_dist

        vx = v*np.cos(self.X_vel[2])
        vy = v*np.sin(self.X_vel[2])

        V = np.array([vx, vy, w])

        self.X_vel = self.X_vel + dt * V
        self.dX_vel = V

    def state_pub(self):
        self.imp_pub_callback()
        self.vel_pub_callback()

    def imp_pub_callback(self):
        now = self.get_clock().now().to_msg()
        qx, qy, qz, qw = OdomEncoders.yaw_to_q(self.X_imp[2])

        msg = Odometry()
        msg.header.stamp = now
        msg.header.frame_id = self.robot_name+'odom'
        msg.child_frame_id = 'base_link_imp'

        msg.pose.pose.position.x = float(self.X_imp[0]*1e-3)
        msg.pose.pose.position.y = float(self.X_imp[1]*1e-3)
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw

        msg.twist.twist.linear.x = float(self.dX_imp[0]*1e-3)
        msg.twist.twist.linear.y = float(self.dX_imp[1]*1e-3)
        msg.twist.twist.angular.z = float(self.dX_imp[2])



        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = self.robot_name+'/odom'
        t.child_frame_id = 'base_link_imp'
        t.transform.translation.x = float(self.X_imp[0]*1e-3)
        t.transform.translation.y = float(self.X_imp[1]*1e-3)
        t.transform.translation.z = 0.0
        t.transform.rotation.x = qx
        t.transform.rotation.y = qy
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw

        self.imp_pub.publish(msg)
        self.tf_broadcaster.sendTransform(t)

        pose = self._make_pose_stamped(now, 'odom', self.X_imp[0]*1e-3, self.X_imp[1]*1e-3, qx, qy, qz, qw)
        self.path_imp.header.stamp = now
        self.path_imp.header.frame_id = 'odom'
        self.path_imp.poses.append(pose)
        if self.max_path_len is not None and len(self.path_imp.poses) > self.max_path_len:
            self.path_imp.poses.pop(0)
        self.path_imp_pub.publish(self.path_imp)

    def vel_pub_callback(self):
        now = self.get_clock().now().to_msg()
        qx, qy, qz, qw = OdomEncoders.yaw_to_q(self.X_vel[2])

        msg = Odometry()
        msg.header.stamp = now
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link_vel'

        msg.pose.pose.position.x = float(self.X_vel[0]*1e-3)
        msg.pose.pose.position.y = float(self.X_vel[1]*1e-3)
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw

        msg.twist.twist.linear.x = float(self.dX_vel[0]*1e-3)
        msg.twist.twist.linear.y = float(self.dX_vel[1]*1e-3)
        msg.twist.twist.angular.z = float(self.dX_vel[2])

        self.vel_pub.publish(msg)

        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link_vel'
        t.transform.translation.x = float(self.X_vel[0]*1e-3)
        t.transform.translation.y = float(self.X_vel[1]*1e-3)
        t.transform.translation.z = 0.0
        t.transform.rotation.x = qx
        t.transform.rotation.y = qy
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw

        self.tf_broadcaster.sendTransform(t)

        pose = self._make_pose_stamped(now, 'odom', self.X_vel[0]*1e-3, self.X_vel[1]*1e-3, qx, qy, qz, qw)
        self.path_vel.header.stamp = now
        self.path_vel.header.frame_id = 'odom'
        self.path_vel.poses.append(pose)
        if self.max_path_len is not None and len(self.path_vel.poses) > self.max_path_len:
            self.path_vel.poses.pop(0)
        self.path_vel_pub.publish(self.path_vel)


    @staticmethod
    def compute_delta(current: int, previous: int, bits: int = 16) -> int:
        modulo = 2 ** bits          # 65536 dla 16 bitów, 4294967296 dla 32 bitów
        half = modulo // 2          # 32768 dla 16 bitów

        diff = (current - previous) % modulo
        if diff >= half:
            diff -= modulo
        return diff
    
    @staticmethod
    def yaw_to_q(yaw: float):
        """Zamienia kąt orientacji yaw (w radianach) na kwaternion (x, y, z, w)."""
        half_yaw = yaw * 0.5
        return (
            0.0,
            0.0,
            np.sin(half_yaw),
            np.cos(half_yaw),
        )
    
    @staticmethod
    def _make_pose_stamped(stamp, frame_id: str, x: float, y: float, qx: float, qy: float, qz: float, qw: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = frame_id
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        return pose
        
        
        

def main(args=None):
    rclpy.init(args=args)
    odom_encoders = OdomEncoders()
    try:
        rclpy.spin(odom_encoders)
    except KeyboardInterrupt:
        pass
    finally:
        odom_encoders.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    

if __name__ == '__main__':
    main()