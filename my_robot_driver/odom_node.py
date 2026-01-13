import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, TransformStamped
from tf2_ros import TransformBroadcaster
from gpiozero import DigitalInputDevice
import math

class MyBotOdom(Node):
    def __init__(self):
        super().__init__('my_bot_odom')

        # PARAMETRES 
        self.wheel_radius = 0.08255
        self.wheel_base = 0.530
        self.revs_per_tick = 0.02218 
        self.meters_per_tick = self.revs_per_tick * 2 * math.pi * self.wheel_radius

        # GPIO 
        
        self.sensor_l = DigitalInputDevice(17, pull_up=False)
        self.sensor_r = DigitalInputDevice(27, pull_up=False)
        
        self.ticks_left = 0
        self.ticks_right = 0
        
        self.sensor_l.when_activated = self.on_tick_l
        self.sensor_r.when_activated = self.on_tick_r

        # LOGIQUE 
        # 1 (True) = Avance, 0 (False) = Recule
        # On met par défaut à 1 en attendant
        self.is_left_forward = True 
        self.is_right_forward = True

        # VARIABLES D'ETAT 
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0
        self.last_time = self.get_clock().now()

        # ROS 
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_callback, 10)
        self.create_timer(1.0/30.0, self.update_odom)

    def on_tick_l(self):
        self.ticks_left += 1

    def on_tick_r(self):
        self.ticks_right += 1

    def cmd_vel_callback(self, msg):
        
        linear = msg.linear.x
        angular = msg.angular.z
        
        # On regarde la vitesse théorique demandée pour chaque roue
        v_left_req = linear - (angular * self.wheel_base / 2.0)
        v_right_req = linear + (angular * self.wheel_base / 2.0)

        # ogique booléenne 
      
        self.is_left_forward = (v_left_req >= 0)
        self.is_right_forward = (v_right_req >= 0)

    def update_odom(self):
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9
        self.last_time = current_time
        
        # Récupération des ticks
        delta_ticks_l = self.ticks_left
        delta_ticks_r = self.ticks_right
        self.ticks_left = 0
        self.ticks_right = 0
        
        # Conversion Booléen -> Math
        # Si True -> +1, Si False -> -1
        dir_l = 1 if self.is_left_forward else -1
        dir_r = 1 if self.is_right_forward else -1
        
        # Calcul de distance
        d_left = delta_ticks_l * self.meters_per_tick * dir_l
        d_right = delta_ticks_r * self.meters_per_tick * dir_r
        
        # Cinématique & Publication
        d_center = (d_right + d_left) / 2.0
        d_theta = (d_right - d_left) / self.wheel_base
        
        if dt > 0:
            self.x += d_center * math.cos(self.th)
            self.y += d_center * math.sin(self.th)
            self.th += d_theta
            
            v_lin = d_center / dt
            v_ang = d_theta / dt
        else:
            v_lin = 0.0
            v_ang = 0.0

        qz = math.sin(self.th / 2.0)
        qw = math.cos(self.th / 2.0)

        # TF 
        t = TransformStamped()
        t.header.stamp = current_time.to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(t)

        # ODO 
        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = v_lin
        odom.twist.twist.angular.z = v_ang
        
        # Covariance minimale pour que le SLAM accepte
        odom.pose.covariance = [0.0] * 36
        odom.pose.covariance[0] = 0.01
        odom.pose.covariance[7] = 0.01
        odom.pose.covariance[35] = 0.03
        
        self.odom_pub.publish(odom)

def main(args=None):
    rclpy.init(args=args)
    node = MyBotOdom()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
