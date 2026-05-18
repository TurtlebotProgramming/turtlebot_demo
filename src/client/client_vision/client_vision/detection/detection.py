import os
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
import cv2
from cv_bridge import CvBridge
from ultralytics import YOLO
from ament_index_python.packages import get_package_share_directory
from turtlebot_interfaces.msg import TurtlebotDetection

class ClientVision(Node):
    def __init__(self):
        super().__init__('client_vision_subscriber')

        model_path = os.path.join(
            get_package_share_directory('client_vision'), 'model', 'best.pt')
        self.model = YOLO(model_path)

        self.subscription = self.create_subscription(
            Image,
            '/vision/image_processed',
            self.image_callback,
            1)

        self.yolo_pub_ = self.create_publisher(TurtlebotDetection, 'detection', 1)

        self.br = CvBridge()

        cv2.namedWindow('YOLO Object Detection')

    def image_callback(self, data):
        try:
            current_frame = self.br.imgmsg_to_cv2(data, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f"Failed to convert image: {e}")
            return

        results = self.model(current_frame, verbose=False)

        annotated_frame = results[0].plot()

        if len(results[0].boxes) > 0:
            msg = TurtlebotDetection()

            for box in results[0].boxes:
                x1, y1, x2, y2 = box.xyxy[0].tolist()

                msg.class_ids.append(int(box.cls[0]))
                msg.score.append(float(box.conf[0]))
                msg.x1.append(int(x1))
                msg.y1.append(int(y1))
                msg.x2.append(int(x2))
                msg.y2.append(int(y2))

            self.yolo_pub_.publish(msg)

        cv2.imshow("YOLO Object Detection", annotated_frame)
        cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    client_vision = ClientVision()
    rclpy.spin(client_vision)
    client_vision.destroy_node()
    rclpy.shutdown()
    cv2.destroyAllWindows()

if __name__ == '__main__':
    main()
