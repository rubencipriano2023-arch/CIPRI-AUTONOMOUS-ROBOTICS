"""Nó ROS 2 de planeamento de trajetórias com A*.

Subscreve:
    /map        (nav_msgs/OccupancyGrid)   - mapa produzido pelo slam_toolbox
    /goal_pose  (geometry_msgs/PoseStamped) - objetivo (RViz "2D Goal Pose" ou nó de missão)
    /navigation/goal_reached (std_msgs/Bool)
Publica:
    /plan                  (nav_msgs/Path)          - trajetória para o seguidor PID (C++)
    /planner/inflated_map  (nav_msgs/OccupancyGrid) - mapa de custos para debug no RViz
TF:
    map -> base_footprint (posição atual do robô)

Enquanto existir um objetivo ativo, a trajetória é recalculada periodicamente
para acompanhar a evolução do mapa SLAM.
"""
import math
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

from cipri_navigation.planner_core import (GridInfo, PlannerParams, build_cost_grid,
                                           cost_grid_to_occupancy, path_length,
                                           plan_path_on_cost)


def yaw_to_quaternion(yaw: float):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class AStarPlannerNode(Node):

    def __init__(self):
        super().__init__('astar_planner')

        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('robot_frame', 'base_footprint')
        self.declare_parameter('inflation_radius', 0.35)
        self.declare_parameter('cost_band_radius', 0.70)
        self.declare_parameter('proximity_cost', 3.0)
        self.declare_parameter('occupied_threshold', 65)
        self.declare_parameter('allow_unknown', True)
        self.declare_parameter('unknown_cost', 2.5)
        self.declare_parameter('path_step', 0.10)
        self.declare_parameter('replan_period', 2.0)
        self.declare_parameter('publish_debug_map', True)

        self.global_frame = self.get_parameter('global_frame').value
        self.robot_frame = self.get_parameter('robot_frame').value
        self.params = PlannerParams(
            inflation_radius=float(self.get_parameter('inflation_radius').value),
            cost_band_radius=float(self.get_parameter('cost_band_radius').value),
            proximity_cost=float(self.get_parameter('proximity_cost').value),
            occupied_threshold=int(self.get_parameter('occupied_threshold').value),
            allow_unknown=bool(self.get_parameter('allow_unknown').value),
            unknown_cost=float(self.get_parameter('unknown_cost').value),
            path_step=float(self.get_parameter('path_step').value),
        )
        self.publish_debug = bool(self.get_parameter('publish_debug_map').value)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)
        self.create_subscription(Bool, '/navigation/goal_reached', self.on_goal_reached, 10)

        self.path_pub = self.create_publisher(Path, '/plan', 10)
        self.debug_pub = self.create_publisher(OccupancyGrid, '/planner/inflated_map', map_qos)

        self.info = None
        self.cost = None
        self.map_msg = None
        self.goal = None

        period = float(self.get_parameter('replan_period').value)
        self.create_timer(max(period, 0.2), self.on_replan_timer)
        self.get_logger().info('Planeador A* pronto. Defina um objetivo com "2D Goal Pose" no RViz.')

    # ------------------------------------------------------------------ callbacks
    def on_map(self, msg: OccupancyGrid):
        self.info = GridInfo(
            resolution=msg.info.resolution,
            origin_x=msg.info.origin.position.x,
            origin_y=msg.info.origin.position.y,
            width=msg.info.width,
            height=msg.info.height,
        )
        data = np.asarray(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        self.cost = build_cost_grid(data, self.info, self.params)
        self.map_msg = msg

        if self.publish_debug:
            debug = OccupancyGrid()
            debug.header = msg.header
            debug.info = msg.info
            debug.data = cost_grid_to_occupancy(self.cost, data < 0).flatten().tolist()
            self.debug_pub.publish(debug)

    def on_goal(self, msg: PoseStamped):
        if msg.header.frame_id and msg.header.frame_id != self.global_frame:
            self.get_logger().warn(
                f"Objetivo no frame '{msg.header.frame_id}', esperado '{self.global_frame}'.")
        self.goal = (msg.pose.position.x, msg.pose.position.y)
        self.get_logger().info(f'Novo objetivo recebido: ({self.goal[0]:.2f}, {self.goal[1]:.2f})')
        self.plan()

    def on_goal_reached(self, msg: Bool):
        if msg.data and self.goal is not None:
            self.get_logger().info('Objetivo atingido: planeamento terminado.')
            self.goal = None

    def on_replan_timer(self):
        if self.goal is not None:
            self.plan(quiet=True)

    # ------------------------------------------------------------------ planeamento
    def robot_position(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.global_frame, self.robot_frame, Time())
        except TransformException as ex:
            self.get_logger().warn(f'Sem TF {self.global_frame} -> {self.robot_frame}: {ex}',
                                   throttle_duration_sec=2.0)
            return None
        return tf.transform.translation.x, tf.transform.translation.y

    def plan(self, quiet: bool = False):
        if self.cost is None:
            self.get_logger().warn('Ainda não foi recebido nenhum mapa em /map.',
                                   throttle_duration_sec=2.0)
            return
        start = self.robot_position()
        if start is None or self.goal is None:
            return

        t0 = time.perf_counter()
        points = plan_path_on_cost(self.cost, self.info, start, self.goal, self.params)
        elapsed = (time.perf_counter() - t0) * 1000.0

        if points is None:
            self.get_logger().warn('A* não encontrou trajetória para o objetivo.',
                                   throttle_duration_sec=2.0)
            return

        self.path_pub.publish(self.to_path_msg(points))
        if not quiet:
            self.get_logger().info(
                f'Trajetória com {len(points)} pontos, {path_length(points):.2f} m '
                f'(calculada em {elapsed:.0f} ms).')

    def to_path_msg(self, points):
        path = Path()
        path.header.frame_id = self.global_frame
        path.header.stamp = self.get_clock().now().to_msg()
        for i, (x, y) in enumerate(points):
            if i + 1 < len(points):
                nx, ny = points[i + 1]
                yaw = math.atan2(ny - y, nx - x)
            elif i > 0:
                px, py = points[i - 1]
                yaw = math.atan2(y - py, x - px)
            else:
                yaw = 0.0
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            qx, qy, qz, qw = yaw_to_quaternion(yaw)
            pose.pose.orientation.x = qx
            pose.pose.orientation.y = qy
            pose.pose.orientation.z = qz
            pose.pose.orientation.w = qw
            path.poses.append(pose)
        return path


def main(args=None):
    rclpy.init(args=args)
    node = AStarPlannerNode()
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
