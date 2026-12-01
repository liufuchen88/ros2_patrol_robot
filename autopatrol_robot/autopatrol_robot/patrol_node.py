from geometry_msgs.msg import PoseStamped, Pose
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import rclpy
from rclpy.node import Node
import rclpy.time

from tf2_ros import TransformListener, Buffer
from tf_transformations import euler_from_quaternion, quaternion_from_euler
import math
from autopatrol_interfaces.srv import SpeechText
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2


class PatrolNode(BasicNavigator):
    def __init__(self, node_name='partrol_node'):
        super().__init__(node_name)
        # 声明参数
        self.declare_parameter('initial_point', [0.0, 0.0, 0.0])
        self.declare_parameter('target_points', [0.0, 0.0, 0.0, 1.0, 1.0, 1.57])
        self.declare_parameter('img_save_path', '')

        self.initial_point_ = self.get_parameter('initial_point').value
        self.target_points_ = self.get_parameter('target_points').value
        self.img_save_path_ = self.get_parameter('img_save_path').value

        self.cv_bridge_ = CvBridge()
        self.latest_img_ = None
        self.img_sub_ = self.create_subscription(
            Image, 'camera_sensor/image_raw', self.img_callback, 1)

        self.buffer_ = Buffer()
        self.listener_ = TransformListener(self.buffer_, self)
        self.speech_client_ = self.create_client(SpeechText, 'speech_text_service')

    def img_callback(self, img):
        self.latest_img_ = img

    def record_img(self):
        if self.latest_img_ is None:
            self.get_logger().warn('还没收到图像，跳过记录')
            return
        pose = self.get_current_pose()
        if pose is None:
            self.get_logger().warn('获取位姿失败，跳过记录')
            return
        cv_image = self.cv_bridge_.imgmsg_to_cv2(self.latest_img_)
        file_path = (
            f'{self.img_save_path_}img_'
            f'{pose.translation.x:3.2f}_{pose.translation.y:3.2f}.png'
        )
        cv2.imwrite(file_path, cv_image)
        self.get_logger().info(f'图像已保存:{file_path}')

    def get_pose_by_xyyaw(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y

        q = quaternion_from_euler(0.0, 0.0, yaw)   # 修正：x,y 是位置，不是欧拉角
        pose.pose.orientation.x = q[0]
        pose.pose.orientation.y = q[1]
        pose.pose.orientation.z = q[2]
        pose.pose.orientation.w = q[3]
        return pose

    def init_robot_pose(self):
        self.initial_point_ = self.get_parameter('initial_point').value
        init_pose = self.get_pose_by_xyyaw(
            self.initial_point_[0],
            self.initial_point_[1],
            self.initial_point_[2],
        )
        self.setInitialPose(init_pose)
        self.waitUntilNav2Active()

    def get_target_points(self):
        points = []
        self.target_points_ = self.get_parameter('target_points').value
        for index in range(int(len(self.target_points_) / 3)):
            x = self.target_points_[index * 3]
            y = self.target_points_[index * 3 + 1]
            yaw = self.target_points_[index * 3 + 2]
            points.append([x, y, yaw])
            self.get_logger().info(f'获取到目标点{index}->{x},{y},{yaw}')
        return points

    def nav_to_pose(self, target_point):
        self.goToPose(target_point)
        i = 0
        while not self.isTaskComplete():
            i += 1
            feedback = self.getFeedback()
            if feedback is not None and i % 10 == 0:   # 降频，避免刷屏
                self.get_logger().info(f'剩余距离:{feedback.distance_remaining}')
            rclpy.spin_once(self, timeout_sec=0.1)      # 关键：让回调有机会执行
        result = self.getResult()
        self.get_logger().info(f'导航结果:{result}')

    def get_current_pose(self):
        """查询一次当前位姿，返回 Transform；失败返回 None。"""
        try:
            result = self.buffer_.lookup_transform(
                'map', 'base_footprint',
                rclpy.time.Time(seconds=0.0),
                rclpy.time.Duration(seconds=1.0),
            )
            transform = result.transform          # 注意：不加 ()
            self.get_logger().info(f'平移:{transform.translation}')
            self.get_logger().info(f'旋转:{transform.rotation}')
            rotation_euler = euler_from_quaternion([
                transform.rotation.x,
                transform.rotation.y,
                transform.rotation.z,
                transform.rotation.w,
            ])
            self.get_logger().info(f'旋转RPY:{rotation_euler}')
            return transform
        except Exception as e:
            self.get_logger().warn(f'获取坐标变换失败，原因:{str(e)}')
            return None

    def speech_text(self, text):
        while not self.speech_client_.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('语音合成服务未上线，等待中.....')
        request = SpeechText.Request()
        request.text = text
        future = self.speech_client_.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None:
            response = future.result()
            if response.result is True:
                self.get_logger().info(f'语音合成成功{text}')
            else:
                self.get_logger().warn(f'语音合成失败{text}')
        else:
            self.get_logger().warn(f'语音合成响应失败{text}')


def main():
    rclpy.init()
    patrol = PatrolNode()
    try:
        patrol.speech_text("正在准备初始化位置")
        patrol.init_robot_pose()
        patrol.speech_text("位置初始化完成")

        while rclpy.ok():
            points = patrol.get_target_points()
            for point in points:
                x, y, yaw = point[0], point[1], point[2]
                target_pose = patrol.get_pose_by_xyyaw(x, y, yaw)
                patrol.speech_text(f'正在准备前往目标点位置{x},{y}')
                patrol.nav_to_pose(target_pose)
                patrol.speech_text(f'已经到达目标点位置{x},{y}，正在准备记录图像')
                patrol.record_img()
                patrol.speech_text('记录图像完成')
    except KeyboardInterrupt:
        pass
    finally:
        patrol.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()