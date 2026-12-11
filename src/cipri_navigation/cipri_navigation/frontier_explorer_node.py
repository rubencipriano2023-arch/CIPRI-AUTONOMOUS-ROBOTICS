"""Nó ROS 2 de exploração autónoma por fronteiras.

Subscreve:
    /map                      (nav_msgs/OccupancyGrid) - mapa do slam_toolbox
    /navigation/goal_reached  (std_msgs/Bool)          - publicado pelo pid_controller
Publica:
    /goal_pose                (geometry_msgs/PoseStamped) - próximo alvo para o astar_planner
    /exploration/frontiers    (visualization_msgs/MarkerArray) - fronteiras para o RViz
    /exploration/done         (std_msgs/Bool) - True quando não restam fronteiras
TF:
    map -> base_footprint

Ciclo: escolhe a melhor fronteira, envia-a como objetivo e espera até o robô lá chegar,
a fronteira desaparecer (já foi vista) ou o tempo esgotar. Objetivos que falham vão para uma
lista negra para não serem tentados de novo.
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from cipri_navigation.frontier_core import (FrontierParams, find_frontiers, is_still_frontier,
                                            select_frontier_goal)
from cipri_navigation.planner_core import GridInfo


class FrontierExplorerNode(Node):

    def __init__(self):
        super().__init__('frontier_explorer')
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('robot_frame', 'base_footprint')
        self.declare_parameter('free_threshold', 25)
        self.declare_parameter('min_frontier_size', 8)
        self.declare_parameter('size_weight', 0.02)
        self.declare_parameter('min_goal_distance', 0.5)
        self.declare_parameter('blacklist_radius', 0.6)
        self.declare_parameter('goal_timeout', 60.0)
        self.declare_parameter('progress_timeout', 20.0)
        self.declare_parameter('start_delay', 5.0)
        self.declare_parameter('update_period', 1.0)

        gp = self.get_parameter
        self.global_frame = gp('global_frame').value
        self.robot_frame = gp('robot_frame').value
        self.params = FrontierParams(
            free_threshold=int(gp('free_threshold').value),
            min_frontier_size=int(gp('min_frontier_size').value),
            size_weight=float(gp('size_weight').value),
            min_goal_distance=float(gp('min_goal_distance').value),
            blacklist_radius=float(gp('blacklist_radius').value),
        )
        self.goal_timeout = float(gp('goal_timeout').value)
        self.progress_timeout = float(gp('progress_timeout').value)
        self.start_delay = float(gp('start_delay').value)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.create_subscription(Bool, '/navigation/goal_reached', self.on_goal_reached, 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/exploration/frontiers', 1)
        self.done_pub = self.create_publisher(Bool, '/exploration/done', 1)

        self.data = None
        self.info = None
        self.goal = None
        self.goal_time = 0.0
        self.best_dist = math.inf
        self.last_progress_time = 0.0
        self.blacklist = []
        self.start_time = None
        self.done = False

        self.create_timer(max(0.2, float(gp('update_period').value)), self.on_timer)
        self.get_logger().info('Exploração por fronteiras ativa.')

    # ------------------------------------------------------------------ util
    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def robot_xy(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.global_frame, self.robot_frame, Time())
        except TransformException:
            return None
        return tf.transform.translation.x, tf.transform.translation.y

    # ------------------------------------------------------------------ callbacks
    def on_map(self, msg: OccupancyGrid):
        self.info = GridInfo(msg.info.resolution, msg.info.origin.position.x,
                             msg.info.origin.position.y, msg.info.width, msg.info.height)
        self.data = np.asarray(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)

    def on_goal_reached(self, msg: Bool):
        if msg.data and self.goal is not None:
            self.get_logger().info('Fronteira alcançada.')
            self.goal = None

    def on_timer(self):
        now = self.now_s()
        if now <= 0.0 or self.done:
            return   # à espera de /clock (use_sim_time) ou exploração terminada
        if self.start_time is None:
            self.start_time = now
        if now - self.start_time < self.start_delay or self.data is None:
            return
        robot = self.robot_xy()
        if robot is None:
            return

        if self.goal is not None:
            self.monitor_goal(now, robot)
        if self.goal is None:
            self.choose_goal(now, robot)

    # ------------------------------------------------------------------ lógica
    def monitor_goal(self, now, robot):
        dist = math.hypot(self.goal[0] - robot[0], self.goal[1] - robot[1])
        if dist < self.best_dist - 0.1:
            self.best_dist = dist
            self.last_progress_time = now

        if not is_still_frontier(self.data, self.info, self.goal, self.params):
            self.get_logger().info('A fronteira atual já foi explorada; a escolher outra.')
            self.goal = None
        elif now - self.goal_time > self.goal_timeout or \
                now - self.last_progress_time > self.progress_timeout:
            self.get_logger().warn(
                f'Sem progresso até ({self.goal[0]:.2f}, {self.goal[1]:.2f}); objetivo na lista negra.')
            self.blacklist.append(self.goal)
            self.goal = None

    def choose_goal(self, now, robot):
        frontiers = find_frontiers(self.data, self.params)
        self.publish_markers(frontiers)
        choice = select_frontier_goal(frontiers, self.info, robot, self.params, self.blacklist)
        if choice is None:
            self.get_logger().info('Não restam fronteiras acessíveis: exploração concluída! '
                                   'Grave o mapa com ./scripts/save_map.sh <nome>.')
            self.done = True
            self.done_pub.publish(Bool(data=True))
            return
        goal, frontier = choice
        self.goal = goal
        self.goal_time = now
        self.last_progress_time = now
        self.best_dist = math.hypot(goal[0] - robot[0], goal[1] - robot[1])

        msg = PoseStamped()
        msg.header.frame_id = self.global_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = float(goal[0])
        msg.pose.position.y = float(goal[1])
        msg.pose.orientation.w = 1.0
        self.goal_pub.publish(msg)
        self.get_logger().info(
            f'Nova fronteira ({frontier.size} células) em ({goal[0]:.2f}, {goal[1]:.2f}); '
            f'{len(frontiers)} fronteiras no mapa.')

    def publish_markers(self, frontiers):
        if self.marker_pub.get_subscription_count() == 0:
            return
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        for i, f in enumerate(frontiers):
            m = Marker()
            m.header.frame_id = self.global_frame
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = 'frontiers'
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            x, y = self.info.grid_to_world(*f.target)
            m.pose.position.x = float(x)
            m.pose.position.y = float(y)
            m.pose.orientation.w = 1.0
            s = min(0.5, 0.1 + 0.005 * f.size)
            m.scale.x = m.scale.y = m.scale.z = s
            m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.6, 1.0, 0.8
            arr.markers.append(m)
        self.marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = FrontierExplorerNode()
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
