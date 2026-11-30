#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
import numpy
import math


class EncoderSubscriber(Node):

    
    def __init__(self):
        self.lastTime = None
        self.nowTime = None
        self.angle = 0
        self.posX = 0
        self.posY = 0


        self.BotPosX = 0
        self.BotPosY = 0

        self.firstX = 0
        self.firstY = 0
        self.token = True

        self.pos = [0,0,0]
        
        super().__init__('encoder_subscriber_KM')
        self.subscription_js = self.create_subscription(JointState,'/pioneer4/joint_states', self.listener_callback,10)
        self.subscription_odo = self.create_subscription(Odometry,'/pioneer4/odom', self.listener_odom_callback,10)


    def listener_odom_callback(self, msg):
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

        print(f"{msg.pose.pose.position.y=}, {msg.pose.pose.position.x=}")
        
        
    def listener_callback(self, msg):
        #        self.get_logger().info(f'{msg.position}')
        #        self.get_logger().info(f'{msg.velocity}')

        self.lastTime = self.nowTime
        self.nowTime = msg.header.stamp.sec
        dt = None
        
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
        
        
        LIN_V = (VL + VR)/2
        ANG_V = (VR - VL)/(wheel_dist)
        

        if dt is not None:
            dangle = ANG_V * dt
            self.angle += ANG_V * dt
            dx = LIN_V * numpy.cos(self.angle) * dt
            dy = LIN_V * numpy.sin(self.angle) * dt

            przyrost = numpy.array([dx, dy, dangle])

            if self.A is not None:
                self.pos = self.pos + self.A@przyrost
            
            self.posX += dx
            self.posY += dy


        errorX = self.posX - self.BotPosX
        errorY = self.posY - self.BotPosY

        print(f"{LIN_V=}, {ANG_V=}")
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
    rclpy.spin(encoder_subscriber)

if __name__ == '__main__':
    main()
