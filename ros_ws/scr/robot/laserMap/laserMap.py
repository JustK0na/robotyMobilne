from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped, Pose
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
import math
from tf2_ros import Buffer, TransformException, TransformListener
from rclpy.time import Time
from rclpy.duration import Duration
import copy


class LaserMap(Node):
    def __init__(self):
        super().__init__('laserMap')

        self.robot_name = "pioneer4"
        self.frame_id = "pioneer4/base_link"
        self.map_frame = self.robot_name + "/odom"

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self.map_pub = self.create_publisher(OccupancyGrid, '/mapKM', map_qos)
        self.timer = self.create_timer(1.0, self.map_pub_cb)
        self.timer_przetworz = self.create_timer(0.1, self.przetworz)

        self.scan_sub = self.create_subscription(LaserScan, self.robot_name+"/scan", self.scan_sub_cb, 10)

        self.ob_prc:float = 0.8
        self.width:float = 10000 #mm
        self.height:float = 10000 #mm
        self.resolution:float = 50 #mm
        self.grid_w = math.ceil(self.width/self.resolution)
        self.grid_h = math.ceil(self.height/self.resolution)

        self.grid = np.zeros((self.grid_h, self.grid_w), dtype=float)

        self.global_w = 400
        self.global_h = 400
        self.global_origin_x_mm = -(self.global_w * self.resolution) / 2.0
        self.global_origin_y_mm = -(self.global_h * self.resolution) / 2.0
        self.global_grid = np.zeros((self.global_h, self.global_w), dtype=float)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.in_comming_msg = None
        self.in_comming_tf = None
        self.A = None
        self.T = None


        self.odom_sub = self.create_subscription(Odometry,self.robot_name+'/odom', self.odom_callback,1)

    def odom_callback(self, msg):
        firstX = 1000 * float(msg.pose.pose.position.x)+158
        firstY = 1000 * float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        siny2 = 2 * (q.w * q.z + q.x * q.y)
        cos2 = 1 - 2 * (q.y * q.y + q.z * q.z)
        firstTh = np.arctan2(siny2, cos2)

        self.A = np.array([[np.cos(firstTh), -np.sin(firstTh), 0],
                                [np.sin(firstTh), np.cos(firstTh), 0],
                                [0, 0, 1]])
        self.get_logger().warning(
                f"USTAWIAM T",
            )
        self.T = np.array([[firstX], [firstY], [firstTh]])

    @staticmethod
    def _quat_to_yaw(q) -> float:
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)


    def _world_mm_to_global_idx(self, gx_mm: float, gy_mm: float) -> tuple[int, int] | None:
        col = int(math.floor((gx_mm - self.global_origin_x_mm) / self.resolution))
        row = int(math.floor((gy_mm - self.global_origin_y_mm) / self.resolution))
        if 0 <= col < self.global_w and 0 <= row < self.global_h:
            return col, row
        return None


    def scan_sub_cb(self, msg: LaserScan):
        self.in_comming_msg = msg
        # scan_time = Time.from_msg(msg.header.stamp)
        # try:
        #     tf = self.tf_buffer.lookup_transform(
        #         self.map_frame,
        #         self.frame_id,
        #         scan_time,
        #         timeout=Duration(seconds=1.2),
        #     )
        # except TransformException as ex:
        #     self.get_logger().warning(
        #         f"TUTAJ Brak TF {self.map_frame} -> {self.frame_id}: {ex}",
        #         throttle_duration_sec=2.0,
        #     )
        #     return
        
        # self.in_comming_tf = tf


    def przetworz(self):
        self.get_logger().warning(
                f"wchodzE DO PRZETWORZ",
            )
        if self.in_comming_msg is None or self.T is None:
            return
        
        self.get_logger().warning(
                f"PO RETURN",
            )
        
        msg = copy.copy(self.in_comming_msg)
        # tf = copy.copy(self.in_comming_tf)

        # scan_time = Time.from_msg(msg.header.stamp)
        # try:
        #     tf = self.tf_buffer.lookup_transform(
        #         self.map_frame,
        #         self.frame_id,
        #         scan_time,
        #         timeout=Duration(seconds=0.2),
        #     )
        # except TransformException as ex:
        #     self.get_logger().warning(
        #         f"Brak TF {self.map_frame} -> {self.frame_id}: {ex}",
        #         throttle_duration_sec=2.0,
        #     )
        #     return

        tx_mm = self.T[0,0]
        ty_mm = self.T[1,0]
        yaw = self.T[2,0]

        # tx_mm = tf.transform.translation.x * 1000.0
        # ty_mm = tf.transform.translation.y * 1000.0
        # yaw = self._quat_to_yaw(tf.transform.rotation)
        cos_y = math.cos(yaw)
        sin_y = math.sin(yaw)


        

        # Środek lokalnej siatki odpowiada (0, 0) w układzie msg.header.frame_id
        local_cx = self.grid_w // 2
        local_cy = self.grid_h // 2

        l_free = LaserMap.l(1.0 - self.ob_prc)
        l_occ = LaserMap.l(self.ob_prc)

        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or math.isinf(r):
                continue
            if r < msg.range_min or r > msg.range_max:
                continue

            if i==0:
                print(f"{r=} {msg.range_min=} {msg.range_max=}")
            angle = msg.angle_min + i * msg.angle_increment
            cells = self.get_ray_cells(angle, r)
            if not cells:
                self.get_logger().warning(
                f"PO ceeeeels",
                )
                continue

            for idx, (lx, ly) in enumerate(cells):
                # Współrzędne środka komórki względem (0, 0) robota w [mm]
                rx_mm = (lx - local_cx) * self.resolution
                ry_mm = (ly - local_cy) * self.resolution

                # Obrót o yaw i przesunięcie do układu self.map_frame w [mm]
                gx_mm = tx_mm + (rx_mm * cos_y - ry_mm * sin_y)
                gy_mm = ty_mm + (rx_mm * sin_y + ry_mm * cos_y)

                g_idx = self._world_mm_to_global_idx(gx_mm, gy_mm)
                if g_idx is None:
                    continue

                g_col, g_row = g_idx
                is_hit = idx == len(cells) - 1
                self.global_grid[g_row, g_col] += l_occ if is_hit else l_free

        self.global_grid = np.clip(self.global_grid, -1.0, 1.0)
        self.get_logger().warning(
                f"WYCHODZE",
            )


    @staticmethod
    def l(prc):
        return math.log((prc)/(1-prc))
    
    @staticmethod
    def p(l):
        if l > 500.0:
            return 1.0
        if l < -500.0:
            return 0.0
        return 1.0 - 1.0 / (1.0 + math.exp(l))

    def get_ray_cells(self, theta: float, radius: float) -> list[tuple[int, int]]:
        if radius <= 0.0 or not math.isfinite(radius):
            return []

        res_mm = float(self.resolution)  # np. 10.0 mm
        max_dist_mm = float(radius) * 1000.0  # LaserScan radius jest w metrach -> mm

        dx = math.cos(theta)
        dy = math.sin(theta)

        # Start na środku siatki (odpowiada współrzędnym (0.0, 0.0) robota)
        cell_x = self.grid_w // 2
        cell_y = self.grid_h // 2

        cells: list[tuple[int, int]] = []
        if not (0 <= cell_x < self.grid_w and 0 <= cell_y < self.grid_h):
            return cells

        cells.append((cell_x, cell_y))

        step_x = 1 if dx >= 0.0 else -1
        step_y = 1 if dy >= 0.0 else -1

        # Odległość wzdłuż promienia (w mm) do przejścia przez całą komórkę w osi X i Y
        t_delta_x = res_mm / abs(dx) if abs(dx) > 1e-12 else float("inf")
        t_delta_y = res_mm / abs(dy) if abs(dy) > 1e-12 else float("inf")

        # Punkt (0, 0) robota leży na środku komórki startowej -> do krawędzi jest pół komórki
        half_cell_mm = 0.5 * res_mm
        t_max_x = (half_cell_mm / abs(dx)) if abs(dx) > 1e-12 else float("inf")
        t_max_y = (half_cell_mm / abs(dy)) if abs(dy) > 1e-12 else float("inf")

        while min(t_max_x, t_max_y) < max_dist_mm:
            if t_max_x < t_max_y:
                cell_x += step_x
                t_max_x += t_delta_x
            elif t_max_y < t_max_x:
                cell_y += step_y
                t_max_y += t_delta_y
            else:
                # Promień przechodzi dokładnie przez narożnik komórki
                cell_x += step_x
                cell_y += step_y
                t_max_x += t_delta_x
                t_max_y += t_delta_y

            if not (0 <= cell_x < self.grid_w and 0 <= cell_y < self.grid_h):
                break

            cells.append((cell_x, cell_y))

        return cells


    def map_pub_cb(self):
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame

        half_w_m = (math.ceil(self.width/self.resolution) * self.resolution) / 2.0
        half_h_m = (math.ceil(self.height/self.resolution) * self.resolution) / 2.0

        msg.info.resolution = float(self.resolution)*1e-3
        msg.info.width = self.global_w
        msg.info.height = self.global_h

        # Robot (0, 0) w środku mapy -> lewy dolny róg mapy jest w (-half_w_m, -half_h_m)
        origin = Pose()
        origin.position.x = self.global_origin_x_mm*1e-3
        origin.position.y = self.global_origin_y_mm*1e-3
        origin.position.z = 0.0
        origin.orientation.w = 1.0
        msg.info.origin = origin

        # Konwersja wartości [0.0..1.0] -> [0..100], a < 0 na -1 (nieznane)
        # occ = np.full(self.grid.shape, -1, dtype=np.int8)
        # known_mask = self.grid >= 0.0
        # occ[known_mask] = np.clip(
        #     np.round(self.grid[known_mask] * 100.0), 0, 100
        # ).astype(np.int8)
        occ = np.vectorize(LaserMap.p, otypes=[float])(self.global_grid)
        occ = occ*100
        occ = np.round(occ).astype(np.int8)

        # OccupancyGrid wymaga kolejności wierszowej (row-major: y od dołu, x od lewej)
        msg.data = occ.flatten(order="C").tolist()
        self.map_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = LaserMap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
