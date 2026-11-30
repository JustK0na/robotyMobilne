#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
import numpy
import math
import matplotlib.pyplot as plt

def compute_delta(current: int, previous: int, bits: int = 16) -> int:
    modulo = 1 << bits          # 65536 dla 16 bitów, 4294967296 dla 32 bitów
    half = modulo >> 1          # 32768 dla 16 bitów
    
    diff = (current - previous) % modulo
    if diff >= half:
        diff -= modulo
    return diff

class EncoderSubscriber(Node):

    
    def __init__(self):
        self.lastTime = None
        self.nowTime = None
        self.startTime = None
        self.angle = 0
        self.posX = 0
        self.posY = 0


        self.BotPosX = 0
        self.BotPosY = 0
        self.BotTh = 0.0
        
        self.firstX = 0
        self.firstY = 0
        self.token = True

        self.pos = [0,0,0]

        self.lastDL = 0
        self.lastDR = 0

        self.A = None
        
        super().__init__('encoder_subscriber_KM')
        self.subscription_js = self.create_subscription(JointState,'/pioneer5/joint_states', self.listener_callback,10)
        self.subscription_odo = self.create_subscription(Odometry,'/pioneer5/odom', self.listener_odom_callback,10)

        self.hist_calc_x = []
        self.hist_calc_y = []
        self.hist_odom_x = []
        self.hist_odom_y = []
        self.hist_time = []
        self.hist_error_th = []
        self.hist_error_x = []
        self.hist_error_y = []


    def listener_odom_callback(self, msg):
        q = msg.pose.pose.orientation
        siny2 = 2 * (q.w * q.z + q.x * q.y)
        cos2 = 1 - 2 * (q.y * q.y + q.z * q.z)
        current_yaw = math.atan2(siny2, cos2)
        
        if self.token:
            self.token = False
            self.firstX = 1000 * float(msg.pose.pose.position.x)
            self.firstY = 1000 * float(msg.pose.pose.position.y)
            self.firstTh = msg.pose.pose.orientation

            siny2 = 2 * (self.firstTh.w * self.firstTh.z + self.firstTh.x * self.firstTh.y)
            cos2 = 1 - 2 * (self.firstTh.y* self.firstTh.y + self.firstTh.z * self.firstTh.z)
            self.firstTh = math.atan2(siny2, cos2)

            self.A = numpy.array([[numpy.cos(self.firstTh), -numpy.sin(self.firstTh), 0],
                                  [numpy.sin(self.firstTh), numpy.cos(self.firstTh), 0],
                                  [0, 0, 1]])

        self.BotPosX = 1000 * float(msg.pose.pose.position.x) - self.firstX
        self.BotPosY = 1000 * float(msg.pose.pose.position.y) - self.firstY
        self.BotTh = current_yaw - self.firstTh
        print(f"{msg.pose.pose.position.y=}, {msg.pose.pose.position.x=}")

        self.hist_odom_x.append(self.BotPosX)
        self.hist_odom_y.append(self.BotPosY)
        
        
    def listener_callback(self, msg):
        #        self.get_logger().info(f'{msg.position}')
        #        self.get_logger().info(f'{msg.velocity}')

        self.lastTime = self.nowTime
        self.nowTime = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        
        dt = None
        if self.startTime is None:       
            self.startTime = self.nowTime
            
        if self.lastTime is not None and self.nowTime is not None:
            dt = self.nowTime - self.lastTime

        
        VL = msg.velocity[0]
        VR = msg.velocity[1]

        DL = msg.position[0]
        DR = msg.position[1]
        
        #print(msg.header.stamp.sec)
        #wheel_dist = 381
        #eksperymentalnie
        wheel_dist = 325
        count_per_rotation = 33500

        # mm_per_tick = (numpy.pi * 195) / count_per_rotation
        
        
        dDL = compute_delta(DL, self.lastDL)
        dDR = compute_delta(DR, self.lastDR)

        self.lastDL = DL
        self.lastDR = DR

        ds = (dDL+dDR)/(2*128)

        dsl = dDL/128
        dsr = dDR/128


        # dTheta = ((dDR-dDL)*numpy.pi)/(count_per_rotation)
        dTheta = (dsr-dsl)/wheel_dist
        # dTheta = ((dDR-dDL)*mm_per_tick)/(wheel_dist)
        

        dx = ds*numpy.cos(self.pos[2]+dTheta/2)
        dy = ds*numpy.sin(self.pos[2]+dTheta/2)
        dangle = dTheta

        przyrost = numpy.array([dx, dy, dangle])

        if self.A is not None:
            self.pos = self.pos + self.A@przyrost

            
        self.posX += dx
        self.posY += dy


        errorX = self.pos[0] - self.BotPosX
        errorY = self.pos[1] - self.BotPosY
        raw_diff_th = self.pos[2] - self.BotTh
        errorTh = math.atan2(math.sin(raw_diff_th), math.cos(raw_diff_th))

        self.hist_time.append(self.nowTime - self.startTime)
        self.hist_calc_x.append(self.pos[0])
        self.hist_calc_y.append(self.pos[1])
        self.hist_error_x.append(errorX)
        self.hist_error_y.append(errorY)
        self.hist_error_th.append(errorTh)
        
        print(f"{self.posX=}, {self.posY=}")
        print(f"{self.angle}")
        if dt is not None:
            if self.A is not None: 
                print(f'Pozycja stara Z MACIERZA: {numpy.array([self.posX, self.posY, self.angle])@self.A}')
        print(f"{errorX=}, {errorY=}")
        print(f'##################### Postion: {self.pos}')
        
        if self.BotPosX != 0.0 and self.BotPosY != 0.0:
            print(f"{(errorX/self.BotPosX):.2%}, {(errorY/self.BotPosY):.2%}")        


        
        
        

def main(args=None):
    rclpy.init(args=args)
    encoder_subscriber = EncoderSubscriber()
    try:
        rclpy.spin(encoder_subscriber)
    except KeyboardInterrupt:
        pass
    finally:
        plt.figure(figsize=(8, 8))
        plt.plot(encoder_subscriber.hist_odom_x, encoder_subscriber.hist_odom_y,
                 'b--', label='Odometria (/odom)', linewidth=2)
        plt.plot(encoder_subscriber.hist_calc_x, encoder_subscriber.hist_calc_y,
                 'r-', label='Enkodery (wyliczone)', linewidth=1.5)

        # Zaznaczenie punktu startowego
#        plt.scatter([0], [0], color='green', zorder=5, label='Start (0,0)')

        plt.title('Trajektoria robota [mm]')
        plt.xlabel('X [mm]')
        plt.ylabel('Y [mm]')
        plt.axis('equal')  # WAŻNE: równe proporcje osi, żeby kwadrat nie był prostokątem
        plt.grid(True)
        plt.legend()
        plt.savefig('trajektoria.png')
        plt.close()
        # --- WYKRES 2: BŁĘDY W CZASIE (DWIE OSIE Y) ---  # <--- DODANE
        fig, ax1 = plt.subplots(figsize=(10, 5))

        # Lewa oś Y: błędy położenia X i Y [mm]
        l1 = ax1.plot(encoder_subscriber.hist_time, encoder_subscriber.hist_error_x,
                      'r-', label='Błąd X [mm]', linewidth=1.5)
        l2 = ax1.plot(encoder_subscriber.hist_time, encoder_subscriber.hist_error_y,
                      'b-', label='Błąd Y [mm]', linewidth=1.5)
        ax1.set_xlabel('Czas [s]')
        ax1.set_ylabel('Błąd położenia [mm]')
        ax1.grid(True)

        # Prawa oś Y: błąd orientacji [rad]
        ax2 = ax1.twinx()
        l3 = ax2.plot(encoder_subscriber.hist_time, encoder_subscriber.hist_error_th,
                      'g--', label='Błąd orientacji [rad]', linewidth=1.5)
        ax2.set_ylabel('Błąd orientacji [rad]', color='g')
        ax2.tick_params(axis='y', labelcolor='g')

        # Wspólna legenda dla obu osi
        lines = l1 + l2 + l3
        labels = [l.get_label() for l in lines]
        ax1.legend(lines, labels, loc='best')

        plt.title('Błędy estymacji położenia i orientacji w czasie')
        plt.tight_layout()
        plt.savefig('blad.png', dpi=150)
        plt.close()


        print(f"{encoder_subscriber.firstX=}")
        print(f"{encoder_subscriber.firstY=}")

        encoder_subscriber.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    

if __name__ == '__main__':
    main()
