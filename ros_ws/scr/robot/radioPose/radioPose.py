from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
import numpy as np
from numpy.linalg import norm
import rclpy
from rclpy.node import Node
from scipy.optimize import least_squares
from decawave_msgs.msg import Tag, AnchorArray

class DecawaveReader(Node):
    def __init__(self):
        super().__init__('decawave_reader')

        self.robot_name = "pioneer5"

        self.create_subscription(AnchorArray, self.robot_name+"/tag_status", self.pose_cb, 10)
        self.path_pub = self.create_publisher(Path, 'odom/path_radio', 10)

        self.path_msg = Path()
        self.path_msg.header.frame_id = "odom"

        self.cord = None
        self.anchor = None

    def pose_cb(self, msg):
        if len(msg.anchors) < 4:
            return

        x_cor = [msg.anchors[i].x for i in range(4)]
        y_cor = [msg.anchors[i].y for i in range(4)]
        z_cor = [msg.anchors[i].z for i in range(4)]

        self.cord = np.vstack([x_cor, y_cor, z_cor])
        self.anchor = np.array([msg.anchors[i].distance for i in range(4)])

        nasze_cord = least_squares(self.residual, [4, 3, -1], method='trf').x
        self.publish_path(nasze_cord)

    def publish_path(self, cord):
        stamp = self.get_clock().now().to_msg()

        pose_stamped = PoseStamped()
        pose_stamped.header.stamp = stamp
        pose_stamped.header.frame_id = "odom"
        pose_stamped.pose.position.x = float(cord[0])
        pose_stamped.pose.position.y = float(cord[1])
        pose_stamped.pose.position.z = float(cord[2])
        pose_stamped.pose.orientation.w = 1.0

        self.path_msg.header.stamp = stamp
        self.path_msg.header.frame_id = "odom"
        self.path_msg.poses.append(pose_stamped)

        self.path_pub.publish(self.path_msg)

    def residual(self, pose):
        norms = [norm(self.cord[:, i] - pose) for i in range(4)]
        return np.array([norms - self.anchor]).reshape(-1)


def main(args=None):
    rclpy.init(args=args)
    node = DecawaveReader()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()