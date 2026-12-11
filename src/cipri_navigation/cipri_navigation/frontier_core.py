"""Exploração por fronteiras (frontier-based exploration), sem dependências de ROS.

Uma *fronteira* é uma célula livre do mapa que tem pelo menos uma vizinha desconhecida:
é o limite entre o que o robô já viu e o que ainda falta explorar.

Algoritmo (Yamauchi, 1997, simplificado):
    1. detetar células de fronteira no OccupancyGrid;
    2. agrupá-las em regiões conexas (8-vizinhança) e descartar as pequenas (ruído);
    3. para cada região, escolher como alvo a célula da região mais próxima do seu centróide
       (fica sempre numa célula livre e real da fronteira);
    4. pontuar cada região: custo = distância ao robô - peso × tamanho
       e ignorar alvos perto de objetivos que já falharam (lista negra);
    5. enviar o melhor alvo como objetivo ao planeador A*.
Quando não restam fronteiras válidas, a exploração está concluída.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Iterable, List, Optional, Sequence, Tuple

import numpy as np

from cipri_navigation.planner_core import Cell, GridInfo, Point


@dataclass
class Frontier:
    cells: List[Cell]
    centroid: Tuple[float, float]   # (linha, coluna) em células (pode não ser inteiro)
    target: Cell                    # célula da fronteira mais próxima do centróide

    @property
    def size(self) -> int:
        return len(self.cells)


@dataclass
class FrontierParams:
    free_threshold: int = 25        # 0 <= valor < free_threshold => livre
    min_frontier_size: int = 8      # células (a 5 cm => ~40 cm de fronteira)
    size_weight: float = 0.02       # m de "bónus" por célula de fronteira
    min_goal_distance: float = 0.5  # m - ignora fronteiras demasiado perto do robô
    blacklist_radius: float = 0.6   # m - ignora alvos perto de objetivos falhados


def frontier_mask(data: np.ndarray, free_threshold: int = 25) -> np.ndarray:
    """Máscara booleana das células de fronteira (livres com vizinha 4-conexa desconhecida)."""
    data = np.asarray(data)
    free = (data >= 0) & (data < free_threshold)
    unknown = data < 0
    padded = np.pad(unknown, 1, mode='constant', constant_values=False)
    h, w = data.shape
    near_unknown = (padded[0:h, 1:w + 1] | padded[2:h + 2, 1:w + 1] |
                    padded[1:h + 1, 0:w] | padded[1:h + 1, 2:w + 2])
    return free & near_unknown


def cluster_frontiers(mask: np.ndarray, min_size: int = 1) -> List[Frontier]:
    """Agrupa as células de fronteira em regiões 8-conexas."""
    h, w = mask.shape
    visited = np.zeros_like(mask, dtype=bool)
    frontiers: List[Frontier] = []
    rows, cols = np.nonzero(mask)
    for r0, c0 in zip(rows.tolist(), cols.tolist()):
        if visited[r0, c0]:
            continue
        queue = deque([(r0, c0)])
        visited[r0, c0] = True
        cells: List[Cell] = []
        while queue:
            r, c = queue.popleft()
            cells.append((r, c))
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    nr, nc = r + dr, c + dc
                    if (dr or dc) and 0 <= nr < h and 0 <= nc < w and mask[nr, nc] \
                            and not visited[nr, nc]:
                        visited[nr, nc] = True
                        queue.append((nr, nc))
        if len(cells) < min_size:
            continue
        arr = np.asarray(cells, dtype=float)
        cr, cc = float(arr[:, 0].mean()), float(arr[:, 1].mean())
        idx = int(np.argmin((arr[:, 0] - cr) ** 2 + (arr[:, 1] - cc) ** 2))
        frontiers.append(Frontier(cells=cells, centroid=(cr, cc), target=cells[idx]))
    return frontiers


def find_frontiers(data: np.ndarray, params: FrontierParams) -> List[Frontier]:
    return cluster_frontiers(frontier_mask(data, params.free_threshold), params.min_frontier_size)


def _near_any(point: Point, others: Iterable[Point], radius: float) -> bool:
    return any(math.hypot(point[0] - o[0], point[1] - o[1]) < radius for o in others)


def select_frontier_goal(frontiers: Sequence[Frontier], info: GridInfo, robot_xy: Point,
                         params: FrontierParams,
                         blacklist: Sequence[Point] = ()) -> Optional[Tuple[Point, Frontier]]:
    """Escolhe o melhor alvo (em coordenadas do mundo) ou None se não houver fronteiras válidas."""
    best = None
    best_score = math.inf
    for f in frontiers:
        goal = info.grid_to_world(*f.target)
        dist = math.hypot(goal[0] - robot_xy[0], goal[1] - robot_xy[1])
        if dist < params.min_goal_distance:
            continue
        if _near_any(goal, blacklist, params.blacklist_radius):
            continue
        score = dist - params.size_weight * f.size
        if score < best_score:
            best_score = score
            best = (goal, f)
    return best


def is_still_frontier(data: np.ndarray, info: GridInfo, goal_xy: Point,
                      params: FrontierParams, radius_cells: int = 3) -> bool:
    """True se ainda existir fronteira perto do alvo (o mapa pode tê-la entretanto revelado)."""
    r, c = info.world_to_grid(*goal_xy)
    h, w = np.asarray(data).shape
    r0, r1 = max(0, r - radius_cells), min(h, r + radius_cells + 1)
    c0, c1 = max(0, c - radius_cells), min(w, c + radius_cells + 1)
    if r0 >= r1 or c0 >= c1:
        return False
    # calcula a máscara numa janela com margem de 1 célula para ver os vizinhos
    pr0, pr1 = max(0, r0 - 1), min(h, r1 + 1)
    pc0, pc1 = max(0, c0 - 1), min(w, c1 + 1)
    window = frontier_mask(np.asarray(data)[pr0:pr1, pc0:pc1], params.free_threshold)
    return bool(window[r0 - pr0:r1 - pr0, c0 - pc0:c1 - pc0].any())
