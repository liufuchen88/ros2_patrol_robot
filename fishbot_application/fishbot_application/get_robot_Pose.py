import rclpy
from rclpy.node import Node
from tf2_ros import TransformListener, Buffer
from tf_transformations import euler_from_quaternion
import math

class TFListener(Node): 
     def __init__(self):
         super().__init__('tf_broadcast')
         self.buffer_ = Buffer()
         self.tf_listener_ = TransformListener(self.buffer_, self)
         self.timers_ = self.create_timer(1.0, self.get_transform)
         
     def get_transform(self):
         try:
             result = self.buffer_.lookup_transform('map', 'base_footprint', rclpy.time.Time(seconds=0.0), rclpy.time.Duration(seconds=1.0))
             transform = result.transform
             self.get_logger().info(f'平移:{transform.translation}')
             self.get_logger().info(f'旋转{transform.rotation}')
             rotation_euler = euler_from_quaternion([
                 transform.rotation.x,
                 transform.rotation.y,
                 transform.rotation.z,
                 transform.rotation.w]
             )
             self.get_logger().info(f'旋转欧拉角RPY{rotation_euler}')
             
         except Exception as e:
             self.get_logger().warn(f'获取坐标变换失败原因:{str(e)}')    
         

def main():
    rclpy.init()
    node = TFListener()
    rclpy.spin(node)
    rclpy.shutdown()
