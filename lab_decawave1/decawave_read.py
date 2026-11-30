#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
from numpy.linalg import norm
from scipy.optimize import least_squares
from decawave_msgs.msg import Tag, AnchorArray
import matplotlib              
matplotlib.use('Agg')          
import matplotlib.pyplot as plt


class DecawaveReader(Node):
    def __init__(self):
        super().__init__('decawave_reader')
        self.create_subscription(AnchorArray, '/pioneer2/tag_status', self.pose_cb, 10)
        self.create_subscription(Tag, '/pioneer2/tag_pose', self.get_pose, 10)
        self.true_cord = [0,0,0]

        self.has_true_pose = False         
        self.start_time = None             
        self.anchors_xy = None             
        self.hist_time = []                
        self.hist_true_x = []              
        self.hist_true_y = []              
        self.hist_calc_x = []              
        self.hist_calc_y = []              
        self.hist_err_x = []               
        self.hist_err_y = []               

    def pose_cb(self, msg):
        if len(msg.anchors) < 4:
            return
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

        self.anchors_xy = (x_cor, y_cor)                            
        if self.has_true_pose:                                      
            now = self.get_clock().now().nanoseconds * 1e-9         
            if self.start_time is None:                             
                self.start_time = now
                
            self.hist_time.append(now - self.start_time)        
            self.hist_true_x.append(self.true_cord[0])          
            self.hist_true_y.append(self.true_cord[1])          
            self.hist_calc_x.append(self.nasze_cord[0])         
            self.hist_calc_y.append(self.nasze_cord[1])         
            self.hist_err_x.append(self.error[0])               
            self.hist_err_y.append(self.error[1])               
                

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
        self.has_true_pose = True

        

def main(args=None):
    rclpy.init(args=args)
    node = DecawaveReader()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if len(node.hist_time) > 0: 
            plt.figure(figsize=(8, 8))
            plt.plot(node.hist_true_x, node.hist_true_y, 'b--', label='Referencja (/tag_pose)') 
            plt.plot(node.hist_calc_x, node.hist_calc_y, 'r-', label='Wyliczone (least_squares)')
            if node.anchors_xy is not None:                                                      
                plt.scatter(node.anchors_xy[0], node.anchors_xy[1], c='k', marker='^', label='Kotwice')
                plt.title('Trajektoria robota UWB (XY)')                                               
                plt.xlabel('X [m]')                                                                    
                plt.ylabel('Y [m]')                                                                     
                plt.axis('equal')                                                                       
                plt.grid(True)                                                                          
                plt.legend()                                                                            
                plt.savefig('trajektoria.png', dpi=150)                                                 
                plt.close()                                                                             

            plt.figure(figsize=(10, 5))                                                             
            plt.plot(node.hist_time, node.hist_err_x, 'r-', label='Błąd X [m]')                     
            plt.plot(node.hist_time, node.hist_err_y, 'b-', label='Błąd Y [m]')                     
            plt.title('Błędy wyznaczania pozycji UWB w czasie')                                     
            plt.xlabel('Czas [s]')                                                                  
            plt.ylabel('Błąd położenia [m]')                                                        
            plt.grid(True)                                                                          
            plt.legend()                                                                            
            plt.tight_layout()                                                                      
            plt.savefig('blad.png', dpi=150)                                                        
            plt.close()                                                                             
            print(f"Zapisano trajektoria.png i blad.png (próbek: {len(node.hist_time)})")         

        
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
