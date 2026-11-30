#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
from numpy.linalg import norm
from scipy.optimize import least_squares
from decawave_msgs.msg import Tag, AnchorArray


class DecawaveReader(Node):
    def __init__(self):
        super().__init__('decawave_reader')
        self.create_subscription(AnchorArray, '/pioneer4/tag_status', self.pose_cb, 10)
        self.create_subscription(Tag, '/pioneer4/tag_pose', self.get_pose, 10)
        self.true_cord = [0,0,0]

    def pose_cb(self, msg):
        self.get_logger().info(
            f'ANCHOR: {msg.anchors[0].x}'
        )

        x_cor = [msg.anchors[i].x for i in range(4)]
        y_cor = [msg.anchors[i].y for i in range(4)]
        z_cor = [msg.anchors[i].z for i in range(4)]
        qfs = [msg.anchors[i].dist_qf for i in range(4)]

        self.cord = np.vstack([x_cor, y_cor, z_cor])

        self.anchor = np.array([msg.anchors[i].distance for i in range(4)])

        print(self.cord)
        print(self.anchor)

        print(self.residual([0,0,0]))

        self.nasze_cord = least_squares(self.residual, [4,3,-1], method = "trf").x
        print(f'POSE: {self.nasze_cord}')

        self.error =  self.nasze_cord - self.true_cord
        print(f'\t\t\tERROR: {self.error}')
        
        

    def residual(self, pose: np.array):
        norms = []
        for i in range(4):
            norms.append(norm(self.cord[:,i]- pose))
        #predict_dist = norm(self.cord - pose)
 
        return np.array([norms - self.anchor]).reshape(-1)


    def get_pose(self, msg):
        self.true_x = msg.x
        self.true_y = msg.y
        self.true_z = msg.z
        self.true_cord = np.array([self.true_x, self.true_y, self.true_z])


        

def main(args=None):
    rclpy.init(args=args)
    node = DecawaveReader()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
