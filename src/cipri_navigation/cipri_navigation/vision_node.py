"""Nó ROS 2 de visão computacional com OpenCV.

Subscreve:
    /camera/image_raw (sensor_msgs/Image)
Publica:
    /vision/obstacle_detected (std_msgs/Bool)    - True se um objeto vermelho estiver perto
    /vision/target_bearing    (std_msgs/Float32) - ângulo (rad) do maior objeto detetado
    /vision/debug_image       (sensor_msgs/Image) - imagem anotada (ver no RViz)

O filtro de segurança em C++ (obstacle_avoidance) usa /vision/obstacle_detected para abrandar.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32

from cipri_navigation.vision_core import (VisionParams, detect_red_objects, draw_detections,
                                          is_close, scale_for_resolution)


class VisionNode(Node):

    def __init__(self):
        super().__init__('vision_node')
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('min_area', 300.0)
        self.declare_parameter('close_area_ratio', 0.06)
        self.declare_parameter('horizontal_fov', 1.2)
        self.declare_parameter('publish_debug', True)
        self.declare_parameter('process_every_n', 1)

        self.process_every_n = max(1, int(self.get_parameter('process_every_n').value))
        self.frame_count = 0
        self.scaled_params = {}   # cache: (largura, altura) -> VisionParams ajustados

        self.params = VisionParams(
            min_area=float(self.get_parameter('min_area').value),
            close_area_ratio=float(self.get_parameter('close_area_ratio').value),
            horizontal_fov=float(self.get_parameter('horizontal_fov').value),
        )
        self.publish_debug = bool(self.get_parameter('publish_debug').value)
        topic = self.get_parameter('image_topic').value

        self.bridge = CvBridge()
        self.create_subscription(Image, topic, self.on_image, qos_profile_sensor_data)
        self.detected_pub = self.create_publisher(Bool, '/vision/obstacle_detected', 10)
        self.bearing_pub = self.create_publisher(Float32, '/vision/target_bearing', 10)
        self.debug_pub = self.create_publisher(Image, '/vision/debug_image', 5)

        self.last_close = False
        self.get_logger().info(f'Nó de visão OpenCV a processar {topic}')

    def on_image(self, msg: Image):
        self.frame_count += 1
        if (self.frame_count - 1) % self.process_every_n != 0:
            return   # modo leve: salta imagens

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as ex:
            self.get_logger().error(f'Erro na conversão da imagem: {ex}', throttle_duration_sec=5.0)
            return

        h, w = frame.shape[:2]
        params = self.scaled_params.get((w, h))
        if params is None:
            params = scale_for_resolution(self.params, w, h)
            self.scaled_params[(w, h)] = params
            self.get_logger().info(f'Resolução da câmara: {w}x{h} (área mínima {params.min_area:.0f} px²)')

        detections = detect_red_objects(frame, params)
        close = bool(detections) and is_close(detections[0], params)

        self.detected_pub.publish(Bool(data=close))
        if detections:
            self.bearing_pub.publish(Float32(data=float(detections[0].bearing)))

        if close != self.last_close:
            self.get_logger().info('Objeto vermelho PRÓXIMO detetado!' if close
                                   else 'Caminho visual livre.')
            self.last_close = close

        if self.publish_debug and self.debug_pub.get_subscription_count() > 0:
            annotated = draw_detections(frame, detections, params)
            out = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
            out.header = msg.header
            self.debug_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = VisionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass   # paragem normal (Ctrl+C ou ros2 launch a terminar)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
