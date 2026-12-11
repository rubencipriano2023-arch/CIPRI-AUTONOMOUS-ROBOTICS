"""Testes unitários da exploração por fronteiras."""
import numpy as np

from cipri_navigation.frontier_core import (FrontierParams, cluster_frontiers, find_frontiers,
                                            frontier_mask, is_still_frontier,
                                            select_frontier_goal)
from cipri_navigation.planner_core import GridInfo


def make_map():
    """Mapa 40x40: metade esquerda conhecida e livre, metade direita desconhecida."""
    data = np.full((40, 40), -1, dtype=np.int16)
    data[:, :20] = 0
    return data, GridInfo(0.1, 0.0, 0.0, 40, 40)


def test_frontier_mask_marks_free_cells_next_to_unknown():
    data, _ = make_map()
    mask = frontier_mask(data)
    assert mask[:, 19].all()          # última coluna livre toca o desconhecido
    assert not mask[:, :19].any()
    assert not mask[:, 20:].any()     # células desconhecidas nunca são fronteira


def test_occupied_cells_are_not_frontiers():
    data, _ = make_map()
    data[:, 19] = 100                 # parede a separar o conhecido do desconhecido
    assert not frontier_mask(data).any()


def test_clustering_and_min_size():
    mask = np.zeros((20, 20), dtype=bool)
    mask[2, 2:12] = True              # fronteira grande (10 células)
    mask[15, 15] = True               # ruído (1 célula)
    clusters = cluster_frontiers(mask, min_size=3)
    assert len(clusters) == 1
    f = clusters[0]
    assert f.size == 10
    assert mask[f.target]             # o alvo é sempre uma célula da própria fronteira


def test_diagonal_cells_join_the_same_cluster():
    mask = np.zeros((10, 10), dtype=bool)
    for i in range(5):
        mask[i, i] = True
    assert len(cluster_frontiers(mask)) == 1


def test_select_prefers_closest_frontier_and_respects_blacklist():
    data = np.full((60, 60), -1, dtype=np.int16)
    data[20:40, 5:55] = 0             # corredor conhecido com desconhecido em cima e em baixo
    data[20:40, 5] = 100              # paredes nas pontas: duas fronteiras separadas
    data[20:40, 54] = 100
    info = GridInfo(0.1, 0.0, 0.0, 60, 60)
    params = FrontierParams(min_frontier_size=5, min_goal_distance=0.2)
    frontiers = find_frontiers(data, params)
    assert len(frontiers) >= 2
    robot = (1.0, 2.6)                # mais perto da fronteira de baixo (y = 2.0) do que da de cima (y = 4.0)
    goal, _ = select_frontier_goal(frontiers, info, robot, params)
    assert goal[1] < 3.0
    # com o alvo de baixo na lista negra, escolhe outra fronteira
    goal2, _ = select_frontier_goal(frontiers, info, robot, params, blacklist=[goal])
    assert abs(goal2[0] - goal[0]) + abs(goal2[1] - goal[1]) > params.blacklist_radius


def test_no_frontiers_means_exploration_done():
    data = np.zeros((30, 30), dtype=np.int16)
    data[0, :] = data[-1, :] = data[:, 0] = data[:, -1] = 100   # sala fechada e conhecida
    info = GridInfo(0.1, 0.0, 0.0, 30, 30)
    params = FrontierParams()
    assert find_frontiers(data, params) == []
    assert select_frontier_goal([], info, (1.5, 1.5), params) is None


def test_is_still_frontier_updates_with_map():
    data, info = make_map()
    goal = info.grid_to_world(20, 19)
    params = FrontierParams()
    assert is_still_frontier(data, info, goal, params)
    data[:, 20:] = 0                  # o robô viu a zona desconhecida
    assert not is_still_frontier(data, info, goal, params)
