"""Núcleo do planeador de trajetórias A* (sem dependências de ROS).

Pipeline:
    OccupancyGrid  ->  build_cost_grid()  ->  astar()  ->  prune_path()  ->  densify()
    (0..100, -1)       (custo por célula,      (células)    (linha de vista)   (pontos a cada
                        inf = intransitável)                                    ~10 cm)

Convenções:
    * Uma célula é (linha, coluna) = (iy, ix).
    * A grelha segue o formato nav_msgs/OccupancyGrid: linha 0 = y mínimo.
"""
from __future__ import annotations

import heapq
import math
from collections import deque
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np

Cell = Tuple[int, int]
Point = Tuple[float, float]

SQRT2 = math.sqrt(2.0)


@dataclass
class GridInfo:
    """Metadados geométricos da grelha (equivalente a nav_msgs/MapMetaData)."""

    resolution: float
    origin_x: float
    origin_y: float
    width: int
    height: int

    def world_to_grid(self, x: float, y: float) -> Cell:
        col = int(math.floor((x - self.origin_x) / self.resolution))
        row = int(math.floor((y - self.origin_y) / self.resolution))
        return row, col

    def grid_to_world(self, row: int, col: int) -> Point:
        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (row + 0.5) * self.resolution
        return x, y

    def in_bounds(self, cell: Cell) -> bool:
        return 0 <= cell[0] < self.height and 0 <= cell[1] < self.width


@dataclass
class PlannerParams:
    inflation_radius: float = 0.35   # m - raio do robô + margem (células intransitáveis)
    cost_band_radius: float = 0.70   # m - zona com custo extra junto aos obstáculos
    proximity_cost: float = 3.0      # custo extra na zona de proximidade
    occupied_threshold: int = 65     # valor >= threshold => ocupado
    allow_unknown: bool = True       # permite planear através de células desconhecidas
    unknown_cost: float = 2.5        # custo das células desconhecidas
    allow_diagonal: bool = True
    path_step: float = 0.10          # m - distância entre pontos da trajetória final
    max_snap_distance: float = 1.0   # m - distância máxima para "encaixar" início/fim em célula livre


# --------------------------------------------------------------------------------------
# Mapa de custos
# --------------------------------------------------------------------------------------
def dilate(mask: np.ndarray, radius: int) -> np.ndarray:
    """Dilatação binária com um disco de raio `radius` células (apenas numpy)."""
    if radius <= 0:
        return mask.copy()
    h, w = mask.shape
    padded = np.pad(mask, radius, mode='constant', constant_values=False)
    out = np.zeros_like(mask, dtype=bool)
    r2 = radius * radius
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            if dx * dx + dy * dy <= r2:
                out |= padded[radius + dy:radius + dy + h, radius + dx:radius + dx + w]
    return out


def build_cost_grid(data: np.ndarray, info: GridInfo, params: PlannerParams) -> np.ndarray:
    """Converte uma grelha de ocupação (int, -1..100) num mapa de custos (float, inf = bloqueado)."""
    data = np.asarray(data).reshape(info.height, info.width)
    occupied = data >= params.occupied_threshold
    unknown = data < 0

    inflate_cells = int(math.ceil(params.inflation_radius / info.resolution))
    band_cells = int(math.ceil(params.cost_band_radius / info.resolution))

    inflated = dilate(occupied, inflate_cells)
    band = dilate(occupied, band_cells) & ~inflated

    cost = np.ones(data.shape, dtype=np.float64)
    if params.allow_unknown:
        cost[unknown] = params.unknown_cost
    else:
        cost[unknown] = np.inf
    cost[band] += params.proximity_cost
    cost[inflated] = np.inf
    return cost


def cost_grid_to_occupancy(cost: np.ndarray, unknown_mask: Optional[np.ndarray] = None) -> np.ndarray:
    """Representação 0..100 do mapa de custos (para visualizar no RViz)."""
    occ = np.zeros(cost.shape, dtype=np.int8)
    finite = np.isfinite(cost)
    occ[~finite] = 100
    band = finite & (cost > 1.0)
    occ[band] = 50
    if unknown_mask is not None:
        occ[unknown_mask & finite & (cost <= 1.0)] = -1
    return occ


# --------------------------------------------------------------------------------------
# Pesquisa
# --------------------------------------------------------------------------------------
def is_traversable(cost: np.ndarray, cell: Cell) -> bool:
    r, c = cell
    return 0 <= r < cost.shape[0] and 0 <= c < cost.shape[1] and bool(np.isfinite(cost[r, c]))


def nearest_free(cost: np.ndarray, cell: Cell, max_radius: int) -> Optional[Cell]:
    """BFS a partir de `cell` até encontrar a célula transitável mais próxima."""
    if is_traversable(cost, cell):
        return cell
    h, w = cost.shape
    visited = {cell}
    queue = deque([cell])
    while queue:
        r, c = queue.popleft()
        if abs(r - cell[0]) > max_radius or abs(c - cell[1]) > max_radius:
            continue
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            n = (r + dr, c + dc)
            if n in visited or not (0 <= n[0] < h and 0 <= n[1] < w):
                continue
            if is_traversable(cost, n):
                return n
            visited.add(n)
            queue.append(n)
    return None


def _octile(a: Cell, b: Cell) -> float:
    dr = abs(a[0] - b[0])
    dc = abs(a[1] - b[1])
    return (dr + dc) + (SQRT2 - 2.0) * min(dr, dc)


def astar(cost: np.ndarray, start: Cell, goal: Cell, allow_diagonal: bool = True) -> Optional[List[Cell]]:
    """A* clássico sobre uma grelha de custos.

    O custo de entrar numa célula é `passo * cost[célula]` (passo = 1 ou sqrt(2)).
    A heurística octile é admissível porque o custo mínimo por célula é 1.
    Movimentos diagonais não podem "cortar cantos" de obstáculos.
    """
    if not is_traversable(cost, start) or not is_traversable(cost, goal):
        return None
    if start == goal:
        return [start]

    h, w = cost.shape
    moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0)]
    if allow_diagonal:
        moves += [(1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2)]

    g = np.full((h, w), np.inf)
    g[start] = 0.0
    parent = {}
    closed = np.zeros((h, w), dtype=bool)
    counter = 0
    open_heap = [(_octile(start, goal), counter, start)]

    while open_heap:
        _, _, cur = heapq.heappop(open_heap)
        if closed[cur]:
            continue
        if cur == goal:
            path = [cur]
            while cur in parent:
                cur = parent[cur]
                path.append(cur)
            path.reverse()
            return path
        closed[cur] = True
        cr, cc = cur
        g_cur = g[cur]

        for dr, dc, step in moves:
            nr, nc = cr + dr, cc + dc
            if not (0 <= nr < h and 0 <= nc < w) or closed[nr, nc]:
                continue
            c_n = cost[nr, nc]
            if not np.isfinite(c_n):
                continue
            if dr != 0 and dc != 0:
                # impede cortar cantos
                if not np.isfinite(cost[cr + dr, cc]) or not np.isfinite(cost[cr, cc + dc]):
                    continue
            ng = g_cur + step * c_n
            if ng < g[nr, nc]:
                g[nr, nc] = ng
                parent[(nr, nc)] = cur
                counter += 1
                heapq.heappush(open_heap, (ng + _octile((nr, nc), goal), counter, (nr, nc)))
    return None


# --------------------------------------------------------------------------------------
# Pós-processamento
# --------------------------------------------------------------------------------------
def bresenham(a: Cell, b: Cell) -> List[Cell]:
    """Células atravessadas pelo segmento a->b (algoritmo de Bresenham)."""
    r0, c0 = a
    r1, c1 = b
    cells = []
    dr = abs(r1 - r0)
    dc = abs(c1 - c0)
    sr = 1 if r1 > r0 else -1
    sc = 1 if c1 > c0 else -1
    err = dc - dr
    r, c = r0, c0
    while True:
        cells.append((r, c))
        if r == r1 and c == c1:
            break
        e2 = 2 * err
        if e2 > -dr:
            err -= dr
            c += sc
        if e2 < dc:
            err += dc
            r += sr
    return cells


def supercover(a: Cell, b: Cell) -> List[Cell]:
    """Todas as células tocadas pelo segmento a->b (linha "supercover").

    Ao contrário de Bresenham, nunca salta na diagonal entre duas células: quando o segmento
    passa exatamente por um canto, inclui as duas células vizinhas desse canto. Assim a
    verificação de linha de vista é conservadora e não "corta cantos" de obstáculos.
    """
    r, c = a
    r1, c1 = b
    dr, dc = r1 - r, c1 - c
    nr, nc = abs(dr), abs(dc)
    sr = 1 if dr > 0 else -1
    sc = 1 if dc > 0 else -1
    cells = [(r, c)]
    ir = ic = 0
    while ir < nr or ic < nc:
        # Compara onde o segmento cruza a próxima fronteira vertical vs horizontal
        decision = (1 + 2 * ic) * nr - (1 + 2 * ir) * nc
        if decision == 0:
            # Passa exatamente no canto: inclui as duas células adjacentes
            cells.append((r, c + sc))
            cells.append((r + sr, c))
            r += sr
            c += sc
            ir += 1
            ic += 1
        elif decision < 0:
            c += sc
            ic += 1
        else:
            r += sr
            ir += 1
        cells.append((r, c))
    return cells


def line_of_sight(cost: np.ndarray, a: Cell, b: Cell, max_cost: float = 1.0) -> bool:
    """True se todas as células tocadas pelo segmento forem transitáveis e com custo <= max_cost."""
    for cell in supercover(a, b):
        v = cost[cell]
        if not np.isfinite(v) or v > max_cost:
            return False
    return True


def prune_path(cost: np.ndarray, path: Sequence[Cell], max_cost: float = 1.0) -> List[Cell]:
    """Remove pontos intermédios desnecessários mantendo linha de vista em zonas de custo baixo."""
    if len(path) < 3:
        return list(path)
    out = [path[0]]
    anchor = 0
    for i in range(2, len(path)):
        if not line_of_sight(cost, path[anchor], path[i], max_cost):
            out.append(path[i - 1])
            anchor = i - 1
    out.append(path[-1])
    return out


def densify(points: Sequence[Point], step: float) -> List[Point]:
    """Interpola pontos ao longo da polilinha a cada `step` metros."""
    if not points:
        return []
    out = [points[0]]
    for (x0, y0), (x1, y1) in zip(points[:-1], points[1:]):
        seg = math.hypot(x1 - x0, y1 - y0)
        n = max(1, int(math.ceil(seg / step)))
        for k in range(1, n + 1):
            t = k / n
            out.append((x0 + t * (x1 - x0), y0 + t * (y1 - y0)))
    return out


# --------------------------------------------------------------------------------------
# Interface de alto nível
# --------------------------------------------------------------------------------------
def plan_path_on_cost(cost: np.ndarray, info: GridInfo, start_xy: Point, goal_xy: Point,
                      params: PlannerParams) -> Optional[List[Point]]:
    """Planeia entre duas posições no mundo usando um mapa de custos já calculado."""
    snap = max(1, int(math.ceil(params.max_snap_distance / info.resolution)))

    start = info.world_to_grid(*start_xy)
    goal = info.world_to_grid(*goal_xy)
    if not info.in_bounds(start) or not info.in_bounds(goal):
        return None

    start = nearest_free(cost, start, snap)
    goal = nearest_free(cost, goal, snap)
    if start is None or goal is None:
        return None

    cells = astar(cost, start, goal, params.allow_diagonal)
    if cells is None:
        return None

    cells = prune_path(cost, cells)
    waypoints = [info.grid_to_world(r, c) for r, c in cells]
    # O primeiro ponto passa a ser a posição real do robô e o último o objetivo pedido
    waypoints[0] = start_xy
    if info.world_to_grid(*goal_xy) == goal:
        waypoints[-1] = goal_xy
    return densify(waypoints, params.path_step)


def plan_path(data: np.ndarray, info: GridInfo, start_xy: Point, goal_xy: Point,
              params: Optional[PlannerParams] = None) -> Optional[List[Point]]:
    """Planeia diretamente a partir de uma grelha de ocupação."""
    params = params or PlannerParams()
    cost = build_cost_grid(data, info, params)
    return plan_path_on_cost(cost, info, start_xy, goal_xy, params)


def path_length(points: Sequence[Point]) -> float:
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points[:-1], points[1:]))
