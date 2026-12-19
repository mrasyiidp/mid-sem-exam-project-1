import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2


class CameraViewer(Node):
    def __init__(self):
        super().__init__('camera_viewer')
        self.bridge = CvBridge()

        self.subscription = self.create_subscription(
            Image,
            '/camera/annotated',
            self.image_callback,
            10
        )

        self.get_logger().info('Menunggu gambar kamera...')

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding='bgr8'
            )
            cv2.imshow('Kamera Robot - Gazebo', frame)
            cv2.waitKey(1)
        except Exception as e:
            self.get_logger().error(str(e))


def main():
    rclpy.init()
    node = CameraViewer()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
