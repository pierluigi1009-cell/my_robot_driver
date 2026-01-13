import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
import csv
import os
import math
from datetime import datetime

class DataLogger(Node):
    def __init__(self):
        super().__init__('data_logger')
        
        # Création du nom de fichier avec la date
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.filename = f'odom_data_{timestamp}.csv'
        
        # On écrit dans le dossier home pour le retrouver facilement
        self.filepath = os.path.join(os.path.expanduser('~'), self.filename)
        
        # Ouverture du fichier et écriture de l'en-tête
        self.f = open(self.filepath, 'w', newline='')
        self.writer = csv.writer(self.f)
        self.writer.writerow(['time_sec', 'x', 'y', 'theta_deg', 'v_lin', 'v_ang'])
        
        self.subscription = self.create_subscription(
            Odometry,
            'odom',
            self.listener_callback,
            10)
            
        self.start_time = None
        self.get_logger().info(f"Enregistrement demarre dans : {self.filepath}")

    def listener_callback(self, msg):
        # Gestion du temps relatif (t=0 au lancement)
        current_time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.start_time is None:
            self.start_time = current_time
        
        rel_time = current_time - self.start_time

        # Position
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        
        # Conversion Quaternion -> Euler (Yaw) pour avoir l'angle en degrés
        q = msg.pose.pose.orientation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        yaw_rad = math.atan2(siny_cosp, cosy_cosp)
        theta_deg = math.degrees(yaw_rad)

        # Vitesses
        v_lin = msg.twist.twist.linear.x
        v_ang = msg.twist.twist.angular.z

        # Écriture dans le CSV
        self.writer.writerow([rel_time, x, y, theta_deg, v_lin, v_ang])

    def destroy_node(self):
        self.f.close()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = DataLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
