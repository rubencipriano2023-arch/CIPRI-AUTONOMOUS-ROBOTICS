"""Testes unitários do planeador A* (correm com pytest ou `colcon test`)."""
import math

import numpy as np
import pytest

from cipri_navigation.planner_core import (GridInfo, PlannerParams, astar, bresenham,
                                           build_cost_grid, densify, dilate, line_of_sight,
                                           nearest_free, path_length, plan_path, prune_path)


def empty_grid(w=40, h=40, res=0.1):
    info = GridInfo(resolution=res, origin_x=0.0, origin_y=0.0, width=w, height=h)
    return np.zeros((h, w), dtype=np.int16), info


def no_inflation():
    return PlannerParams(inflation_radius=0.0, cost_band_radius=0.0)


def test_world_grid_roundtrip():
    info = GridInfo(0.05, -2.0, -3.0, 100, 100)
    r, c = info.world_to_grid(0.512, -1.0)
    x, y = info.grid_to_world(r, c)
    assert abs(x - 0.512) <= info.resolution
    assert abs(y + 1.0) <= info.resolution


def test_dilate_disk():
    mask = np.zeros((11, 11), dtype=bool)
    mask[5, 5] = True
    out = dilate(mask, 2)
    assert out[5, 7] and out[7, 5] and out[3, 5]
    assert not out[7, 7]     # fora do disco (distância 2.83 > 2)
    assert out.sum() == 13


def test_astar_straight_line():
    data, info = empty_grid()
    cost = build_cost_grid(data, info, no_inflation())
    path = astar(cost, (5, 5), (5, 30))
    assert path[0] == (5, 5) and path[-1] == (5, 30)
    assert len(path) == 26


def test_astar_diagonal_is_optimal():
    data, info = empty_grid()
    cost = build_cost_grid(data, info, no_inflation())
    path = astar(cost, (0, 0), (10, 10))
    assert len(path) == 11   # puramente diagonal


def test_astar_goes_through_gap():
    data, info = empty_grid()
    data[20, :] = 100           # parede horizontal
    data[20, 34:38] = 0         # abertura
    cost = build_cost_grid(data, info, no_inflation())
    path = astar(cost, (5, 5), (35, 5))
    assert path is not None
    assert all(data[r, c] < 65 for r, c in path)
    crossing = [c for r, c in path if r == 20]
    assert crossing and all(34 <= c < 38 for c in crossing)


def test_astar_no_path_when_blocked():
    data, info = empty_grid()
    data[20, :] = 100
    cost = build_cost_grid(data, info, no_inflation())
    assert astar(cost, (5, 5), (35, 5)) is None


def test_no_corner_cutting():
    cost = np.ones((3, 3))
    cost[0, 1] = np.inf
    cost[1, 0] = np.inf
    assert astar(cost, (0, 0), (1, 1)) is None


def test_inflation_blocks_cells_near_walls():
    data, info = empty_grid()
    data[20, :] = 100
    params = PlannerParams(inflation_radius=0.3, cost_band_radius=0.5)
    cost = build_cost_grid(data, info, params)
    assert np.isinf(cost[23, 10])   # 0.3 m da parede
    assert np.isfinite(cost[24, 10])
    assert cost[24, 10] > 1.0       # zona de proximidade
    assert cost[30, 10] == 1.0


def test_unknown_cells_policy():
    data, info = empty_grid()
    data[:, 20:] = -1
    allow = build_cost_grid(data, info, PlannerParams(allow_unknown=True, unknown_cost=2.0,
                                                      inflation_radius=0, cost_band_radius=0))
    deny = build_cost_grid(data, info, PlannerParams(allow_unknown=False,
                                                     inflation_radius=0, cost_band_radius=0))
    assert allow[5, 30] == 2.0
    assert np.isinf(deny[5, 30])


def test_nearest_free():
    cost = np.ones((10, 10))
    cost[4:7, 4:7] = np.inf
    cell = nearest_free(cost, (5, 5), 5)
    assert cell is not None and np.isfinite(cost[cell])
    assert abs(cell[0] - 5) + abs(cell[1] - 5) == 2


def test_bresenham_endpoints():
    cells = bresenham((0, 0), (3, 7))
    assert cells[0] == (0, 0) and cells[-1] == (3, 7)
    assert len(cells) == 8


def test_prune_path_removes_collinear_points():
    cost = np.ones((20, 20))
    path = [(0, c) for c in range(15)]
    assert prune_path(cost, path) == [(0, 0), (0, 14)]
    assert line_of_sight(cost, (0, 0), (10, 19))


def test_densify_spacing():
    pts = densify([(0.0, 0.0), (1.0, 0.0)], 0.1)
    assert len(pts) == 11
    assert pts[-1] == (1.0, 0.0)


def test_plan_path_end_to_end():
    data, info = empty_grid(60, 60, 0.1)
    data[30, :45] = 100
    params = PlannerParams(inflation_radius=0.2, cost_band_radius=0.4, path_step=0.1)
    pts = plan_path(data, info, (1.0, 1.0), (1.0, 5.0), params)
    assert pts is not None
    assert pts[0] == pytest.approx((1.0, 1.0))
    assert pts[-1] == pytest.approx((1.0, 5.0))
    # tem de contornar a parede pela direita (x > 4.5 m)
    assert max(p[0] for p in pts) > 4.5
    assert path_length(pts) > 4.0
    # espaçamento máximo entre pontos consecutivos
    gaps = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts[:-1], pts[1:])]
    assert max(gaps) <= 0.1 + 1e-9


def test_plan_path_outside_map_returns_none():
    data, info = empty_grid()
    assert plan_path(data, info, (1.0, 1.0), (50.0, 50.0), no_inflation()) is None


def test_supercover_includes_corner_neighbours():
    from cipri_navigation.planner_core import supercover
    cells = supercover((0, 0), (2, 2))
    # passa pelos cantos: inclui as células vizinhas, nunca salta na diagonal
    assert (0, 1) in cells and (1, 0) in cells
    assert cells[0] == (0, 0) and cells[-1] == (2, 2)
    for (r0, c0), (r1, c1) in zip(cells[:-1], cells[1:]):
        assert abs(r1 - r0) + abs(c1 - c0) <= 2


def test_supercover_never_skips_a_corner():
    from cipri_navigation.planner_core import supercover
    for b in [(3, 7), (7, 3), (-4, 9), (5, -2), (0, 6), (6, 0), (4, 4), (-3, -3)]:
        cells = supercover((0, 0), b)
        assert cells[0] == (0, 0) and cells[-1] == b
        covered = set(cells)
        # O caminho "real" (sem os vizinhos extra dos cantos) é 4-conexo ou faz uma
        # diagonal só quando passa num canto; nesse caso os dois vizinhos estão cobertos.
        for r in range(min(0, b[0]), max(0, b[0]) + 1):
            for c in range(min(0, b[1]), max(0, b[1]) + 1):
                if (r, c) in covered and (r + 1, c + 1) in covered and \
                        (r, c + 1) not in covered and (r + 1, c) not in covered:
                    raise AssertionError(f'diagonal sem vizinhos em {(r, c)} para {b}')


def test_line_of_sight_does_not_cut_obstacle_corners():
    # Dois obstáculos que se tocam apenas num canto: Bresenham passaria "entre" eles
    cost = np.ones((3, 3))
    cost[0, 1] = np.inf
    cost[1, 0] = np.inf
    assert not line_of_sight(cost, (0, 0), (1, 1))
    cost2 = np.ones((5, 5))
    cost2[1, 2] = np.inf
    cost2[2, 1] = np.inf
    assert not line_of_sight(cost2, (0, 0), (4, 4))


def test_pruned_path_never_crosses_obstacles():
    data, info = empty_grid(60, 60, 0.1)
    data[20:40, 30] = 100
    data[30, 10:30] = 100
    params = PlannerParams(inflation_radius=0.0, cost_band_radius=0.0)
    cost = build_cost_grid(data, info, params)
    path = astar(cost, (25, 5), (35, 50))
    assert path is not None
    pruned = prune_path(cost, path)
    from cipri_navigation.planner_core import supercover
    for a, b in zip(pruned[:-1], pruned[1:]):
        assert all(np.isfinite(cost[c]) for c in supercover(a, b))
