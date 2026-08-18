import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
from ultralytics import YOLO
import csv
import os

class YoloVNode(Node):
    def __init__(self):
        super().__init__('yolov_node')
        self.subscription = self.create_subscription(
            Image,
            '/color_image',
            self.image_callback,
            10)
        self.bridge = CvBridge()
        self.model = YOLO('yolo12n.pt')
        self.get_logger().info("YOLO model loaded and node started.")

        # Save class names to CSV (only once)
        #self.save_class_names()

    # def save_class_names(self):
    #     csv_path = 'yolo_class_names.csv'
    #     if not os.path.exists(csv_path):
    #         with open(csv_path, mode='w', newline='') as file:
    #             writer = csv.writer(file)
    #             writer.writerow(['Class ID', 'Class Name'])
    #             for class_id, class_name in self.model.names.items():
    #                 writer.writerow([class_id, class_name])
    #         self.get_logger().info(f"Saved class names to {csv_path}")
    #     else:
    #         self.get_logger().info("Class name CSV already exists. Skipping write.")

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            results = self.model(frame, verbose=False)[0]

            for box in results.boxes:
                conf = float(box.conf[0])
                if conf < 0.3:
                    continue  # Skip low-confidence detections

                x1, y1, x2, y2 = map(int, box.xyxy[0])
                cls = int(box.cls[0])
                label = self.model.names[cls]
                label_text = f"{label} {conf:.2f}"

                # Draw bounding box
                cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)

                # Draw label at bottom-right corner
                text_size, _ = cv2.getTextSize(label_text, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 2)
                text_origin = (x2 - text_size[0], y2 + text_size[1] + 10)

                # Background rectangle for text
                cv2.rectangle(frame,
                              (text_origin[0] - 2, text_origin[1] - text_size[1] - 4),
                              (text_origin[0] + text_size[0] + 2, text_origin[1] + 2),
                              (0, 255, 0), -1)

                # Draw label text
                cv2.putText(frame, label_text, text_origin,
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)

            cv2.imshow('YOLO Detections', frame)
            cv2.waitKey(1)

        except Exception as e:
            self.get_logger().error(f"Error processing image: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = YoloVNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
    cv2.destroyAllWindows()
