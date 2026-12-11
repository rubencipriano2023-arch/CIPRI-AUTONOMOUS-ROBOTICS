"""Nó ROS 2 de missão: percorre uma lista de waypoints de forma autónoma.

Publica cada waypoint em /goal_pose (o planeador A* calcula a trajetória e o PID segue-a)
e aguarda /navigation/goal_reached antes de enviar o seguinte.

Parâmetros:
    waypoints   [x1, y1, x2, y2, ...] em metros, no frame do mapa
    loop        recomeçar do início quando terminar
    start_delay segundos de espera antes do primeiro objetivo (dar tempo ao SLAM)
    dwell_time  segundos de pausa em cada waypoint
    goal_timeout segundos até desistir de um waypoint e passar ao seguinte
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Bool


class MissionNode(Node):

    def __init__(self):
        super().__init__('mission_node')
        self.declare_parameter('waypoints', [3.5, -4.5, -4.0, 0.0, 3.5, 0.0, 3.5, 4.0, -4.5, 4.5])
        self.declare_parameter('loop', False)
        self.declare_parameter('start_delay', 8.0)
        self.declare_parameter('dwell_time', 1.0)
        self.declare_parameter('goal_timeout', 120.0)
        self.declare_parameter('global_frame', 'map')

        flat = list(self.get_parameter('waypoints').value)
        if len(flat) % 2 != 0:
            self.get_logger().error('O parâmetro "waypoints" deve ter um número par de valores.')
            flat = flat[:-1]
        self.waypoints = [(float(flat[i]), float(flat[i + 1])) for i in range(0, len(flat), 2)]
        self.loop = bool(self.get_parameter('loop').value)
        self.dwell = float(self.get_parameter('dwell_time').value)
        self.timeout = float(self.get_parameter('goal_timeout').value)
        self.frame = self.get_parameter('global_frame').value

        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.create_subscription(Bool, '/navigation/goal_reached', self.on_reached, 10)

        self.index = 0
        self.waiting = False
        self.start_delay = float(self.get_parameter('start_delay').value)
        self.next_send_time = None   # definido quando o relógio (/clock) estiver disponível
        self.goal_sent_time = 0.0
        self.finished = False
        self.create_timer(0.5, self.on_timer)

        self.get_logger().info(f'Missão com {len(self.waypoints)} waypoints carregada.')

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_timer(self):
        if self.finished or not self.waypoints:
            return
        now = self.now_s()
        if now <= 0.0:
            return   # com use_sim_time, o relógio fica a 0 até chegar a primeira mensagem /clock
        if self.next_send_time is None:
            self.next_send_time = now + self.start_delay
        if self.waiting:
            if now - self.goal_sent_time > self.timeout:
                self.get_logger().warn(f'Timeout no waypoint {self.index + 1}; a avançar.')
                self.advance(now)
            return
        if now >= self.next_send_time:
            self.send_current_goal(now)

    def send_current_goal(self, now: float):
        x, y = self.waypoints[self.index]
        # orientação: apontar para o waypoint seguinte (meramente informativa)
        nx, ny = self.waypoints[(self.index + 1) % len(self.waypoints)]
        yaw = math.atan2(ny - y, nx - x)
        goal = PoseStamped()
        goal.header.frame_id = self.frame
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = x
        goal.pose.position.y = y
        goal.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.orientation.w = math.cos(yaw / 2.0)
        self.goal_pub.publish(goal)
        self.waiting = True
        self.goal_sent_time = now
        self.get_logger().info(
            f'Waypoint {self.index + 1}/{len(self.waypoints)} enviado: ({x:.2f}, {y:.2f})')

    def on_reached(self, msg: Bool):
        if msg.data and self.waiting:
            self.get_logger().info(f'Waypoint {self.index + 1} atingido.')
            self.advance(self.now_s())

    def advance(self, now: float):
        self.waiting = False
        self.index += 1
        if self.index >= len(self.waypoints):
            if self.loop:
                self.index = 0
            else:
                self.finished = True
                self.get_logger().info('Missão concluída com sucesso!')
                return
        self.next_send_time = now + self.dwell


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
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
