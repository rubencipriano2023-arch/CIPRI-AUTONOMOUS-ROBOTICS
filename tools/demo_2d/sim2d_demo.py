#!/usr/bin/env python3
"""Demonstração 2D do CIPRI com o código real do projeto (gera docs/media/cipri_demo.gif).

O que é REAL (código do repositório):
    * planeador A*                -> src/cipri_navigation/cipri_navigation/planner_core.py
    * exploração por fronteiras   -> src/cipri_navigation/cipri_navigation/frontier_core.py
    * controlador PID             -> src/cipri_control/src/pid.cpp        (C++, via ctypes)
    * filtro de segurança LiDAR   -> src/cipri_control/src/avoidance.cpp  (C++, via ctypes)
    * mundo                       -> src/cipri_gazebo/worlds/cipri_world.sdf (lido do ficheiro)

O que é SIMPLIFICADO (em vez do Gazebo + slam_toolbox):
    * cinemática diferencial ideal (sem física), LiDAR 2D por ray-casting;
    * mapeamento por grelha de ocupação com pose conhecida (sem SLAM).

Uso:
    python3 tools/demo_2d/sim2d_demo.py            # gera docs/media/cipri_demo.gif e .png
Requisitos: numpy, matplotlib, pillow, g++.
"""
import argparse
import ctypes
import math
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Circle, Polygon  # noqa: E402
from PIL import Image  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'cipri_navigation'))

from cipri_navigation.frontier_core import (FrontierParams, find_frontiers,  # noqa: E402
                                            is_still_frontier, select_frontier_goal)
from cipri_navigation.planner_core import (GridInfo, PlannerParams, build_cost_grid,  # noqa: E402
                                           plan_path_on_cost)

# ----------------------------------------------------------------------------- configuração
RES = 0.05
ORIGIN = -6.5
N = 260
INFO = GridInfo(RES, ORIGIN, ORIGIN, N, N)
EXTENT = [ORIGIN, ORIGIN + N * RES, ORIGIN, ORIGIN + N * RES]

DT = 0.1                      # s (controlo a 10 Hz, como no modo leve)
ROBOT_RADIUS = 0.22           # m (colisão)
START = (-4.5, -4.5, 0.0)
LIDAR_BEAMS = 180
LIDAR_MAX = 10.0
LIDAR_MIN = 0.12
LIDAR_OFFSET = 0.10           # m à frente do centro (como no URDF)


# ----------------------------------------------------------------------------- C++ via ctypes
def load_cpp_core():
    src = os.path.join(ROOT, 'src', 'cipri_control')
    lib_path = os.path.join(HERE, 'libcipri_core.so')
    sources = [os.path.join(HERE, 'cipri_core_c.cpp'),
               os.path.join(src, 'src', 'pid.cpp'), os.path.join(src, 'src', 'avoidance.cpp')]
    if not os.path.exists(lib_path) or \
            any(os.path.getmtime(s) > os.path.getmtime(lib_path) for s in sources):
        subprocess.check_call(['g++', '-std=c++17', '-O2', '-shared', '-fPIC',
                               '-I' + os.path.join(src, 'include'), *sources, '-o', lib_path])
    lib = ctypes.CDLL(lib_path)
    d, vp = ctypes.c_double, ctypes.c_void_p
    lib.pid_new.restype = vp
    lib.pid_new.argtypes = [d] * 7
    lib.pid_compute.restype = d
    lib.pid_compute.argtypes = [vp, d, d]
    lib.pid_reset.argtypes = [vp]
    lib.avoid_new.restype = vp
    lib.avoid_new.argtypes = [d] * 4
    lib.avoid_filter.argtypes = [vp, ctypes.POINTER(ctypes.c_float), ctypes.c_int, d, d, d, d, d, d,
                                 ctypes.POINTER(d), ctypes.POINTER(d), ctypes.POINTER(ctypes.c_int)]
    return lib


# ----------------------------------------------------------------------------- mundo
def load_world(sdf_path):
    """Lê caixas e cilindros do ficheiro SDF do projeto."""
    shapes = []
    root = ET.parse(sdf_path).getroot()
    for model in root.iter('model'):
        pose = [float(v) for v in (model.findtext('pose') or '0 0 0 0 0 0').split()]
        geom = model.find('./link/collision/geometry')
        if geom is None:
            continue
        name = model.get('name')
        if geom.find('box') is not None:
            sx, sy, _ = [float(v) for v in geom.findtext('box/size').split()]
            shapes.append(('box', name, pose[0], pose[1], sx, sy, pose[5]))
        elif geom.find('cylinder') is not None:
            r = float(geom.findtext('cylinder/radius'))
            shapes.append(('cyl', name, pose[0], pose[1], r))
    return shapes


def rasterize(shapes):
    xs = ORIGIN + (np.arange(N) + 0.5) * RES
    X, Y = np.meshgrid(xs, xs)            # linha = y, coluna = x (como o OccupancyGrid)
    occ = np.zeros((N, N), dtype=bool)
    kind = np.zeros((N, N), dtype=np.uint8)   # 1 parede, 2 caixa, 3 alvo vermelho
    for s in shapes:
        if s[0] == 'box':
            _, name, cx, cy, sx, sy, yaw = s
            dx, dy = X - cx, Y - cy
            lx = math.cos(yaw) * dx + math.sin(yaw) * dy
            ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
            m = (np.abs(lx) <= sx / 2) & (np.abs(ly) <= sy / 2)
            kind[m] = 1 if 'wall' in name else 2
        else:
            _, name, cx, cy, r = s
            m = (X - cx) ** 2 + (Y - cy) ** 2 <= r ** 2
            kind[m] = 3
        occ |= m
    return occ, kind


# ----------------------------------------------------------------------------- sensores
def lidar_scan(occ, x, y, th):
    """Ray-casting: devolve distâncias (LIDAR_BEAMS) e pontos de impacto."""
    ox, oy = x + LIDAR_OFFSET * math.cos(th), y + LIDAR_OFFSET * math.sin(th)
    angles = -math.pi + np.arange(LIDAR_BEAMS) * (2 * math.pi / LIDAR_BEAMS)
    steps = np.arange(0.0, LIDAR_MAX, RES / 2)
    gx = ox + np.cos(th + angles)[:, None] * steps[None, :]
    gy = oy + np.sin(th + angles)[:, None] * steps[None, :]
    c = np.floor((gx - ORIGIN) / RES).astype(int)
    r = np.floor((gy - ORIGIN) / RES).astype(int)
    inside = (c >= 0) & (c < N) & (r >= 0) & (r < N)
    hit = np.zeros_like(inside)
    hit[inside] = occ[r[inside], c[inside]]
    has_hit = hit.any(axis=1)
    first = np.where(has_hit, hit.argmax(axis=1), len(steps) - 1)
    ranges = steps[first]
    ranges = np.where(has_hit, ranges, np.inf)
    ranges = np.where(ranges < LIDAR_MIN, np.nan, ranges)
    return (ox, oy), angles, ranges


class OccupancyMapper:
    """Grelha de ocupação log-odds com pose conhecida (substitui o slam_toolbox na demo)."""

    def __init__(self):
        self.logodds = np.zeros((N, N))

    def update(self, origin, th, angles, ranges):
        ox, oy = origin
        free_cells, occ_cells = [], []
        for a, d in zip(angles, ranges):
            if np.isnan(d):
                continue
            hit = np.isfinite(d)
            length = d if hit else LIDAR_MAX
            s = np.arange(0.0, max(0.0, length - RES), RES / 2)
            px = ox + math.cos(th + a) * s
            py = oy + math.sin(th + a) * s
            free_cells.append(np.stack([np.floor((py - ORIGIN) / RES), np.floor((px - ORIGIN) / RES)], 1))
            if hit:
                hx, hy = ox + math.cos(th + a) * d, oy + math.sin(th + a) * d
                occ_cells.append([math.floor((hy - ORIGIN) / RES), math.floor((hx - ORIGIN) / RES)])
        for cells, delta in ((free_cells, -0.4), (occ_cells, 0.9)):
            if not len(cells):
                continue
            arr = np.vstack(cells).astype(int) if delta < 0 else np.asarray(cells, dtype=int)
            arr = arr[(arr[:, 0] >= 0) & (arr[:, 0] < N) & (arr[:, 1] >= 0) & (arr[:, 1] < N)]
            arr = np.unique(arr, axis=0)
            self.logodds[arr[:, 0], arr[:, 1]] = np.clip(
                self.logodds[arr[:, 0], arr[:, 1]] + delta, -4.0, 4.0)

    def occupancy(self):
        grid = np.full((N, N), -1, dtype=np.int16)
        grid[self.logodds < -0.3] = 0
        grid[self.logodds > 0.6] = 100
        return grid


# ----------------------------------------------------------------------------- controlo
class PathFollower:
    """Mesma lógica do pid_controller_node (C++), com a classe PID real em C++."""

    def __init__(self, lib):
        self.lib = lib
        self.lin = lib.pid_new(0.8, 0.0, 0.05, 0.0, 0.35, 0.5, 0.0)
        self.ang = lib.pid_new(2.0, 0.05, 0.15, -1.2, 1.2, 0.5, 0.3)
        self.path, self.idx = [], 0

    def set_path(self, path, new_goal):
        self.path, self.idx = path, 0
        if new_goal:
            self.lib.pid_reset(self.lin)
            self.lib.pid_reset(self.ang)

    def command(self, x, y, th, goal):
        if not self.path:
            return 0.0, 0.0
        end = min(len(self.path), self.idx + 40)
        d = [math.hypot(px - x, py - y) for px, py in self.path[self.idx:end]]
        self.idx += int(np.argmin(d))
        t = self.idx
        while t + 1 < len(self.path) and math.hypot(self.path[t][0] - x, self.path[t][1] - y) < 0.45:
            t += 1
        tx, ty = self.path[t]
        err = math.atan2(math.sin(math.atan2(ty - y, tx - x) - th), math.cos(math.atan2(ty - y, tx - x) - th))
        w = self.lib.pid_compute(self.ang, err, DT)
        v = 0.0
        if abs(err) < 0.9:
            v = self.lib.pid_compute(self.lin, math.hypot(goal[0] - x, goal[1] - y), DT) * max(0.0, math.cos(err))
        return v, w


# ----------------------------------------------------------------------------- simulação
def simulate(max_time, frame_every):
    lib = load_cpp_core()
    shapes = load_world(os.path.join(ROOT, 'src', 'cipri_gazebo', 'worlds', 'cipri_world.sdf'))
    truth, kind = rasterize(shapes)
    mapper = OccupancyMapper()
    follower = PathFollower(lib)
    avoid = lib.avoid_new(0.40, 0.90, 0.35, 1.2)
    planner_params = PlannerParams()
    fparams = FrontierParams(min_goal_distance=0.6)

    x, y, th = START
    v_cur = w_cur = 0.0
    goal, goal_t, best_d, prog_t = None, 0.0, math.inf, 0.0
    blacklist, path, frontiers = [], [], []
    trail, frames = [], []
    state_names = {0: 'CLEAR', 1: 'SLOW', 2: 'BLOCKED'}
    state, collisions, done = 0, 0, False
    stats = {'goals': 0, 'replans': 0}

    steps = int(max_time / DT)
    for k in range(steps):
        t = k * DT
        origin, angles, ranges = lidar_scan(truth, x, y, th)
        mapper.update(origin, th, angles, ranges)
        grid = mapper.occupancy()

        # --- exploração por fronteiras (mesma lógica do frontier_explorer_node, 1 Hz)
        new_goal = False
        if k % 10 == 0 and not done:
            if goal is not None:
                dist = math.hypot(goal[0] - x, goal[1] - y)
                if dist < best_d - 0.1:
                    best_d, prog_t = dist, t
                if dist < 0.25 or not is_still_frontier(grid, INFO, goal, fparams):
                    goal = None
                elif t - goal_t > 60 or t - prog_t > 20:
                    blacklist.append(goal)
                    goal = None
            if goal is None:
                frontiers = find_frontiers(grid, fparams)
                choice = select_frontier_goal(frontiers, INFO, (x, y), fparams, blacklist)
                if choice is None:
                    done = True
                    path, frontiers = [], []
                    follower.set_path([], True)
                else:
                    goal = choice[0]
                    goal_t, prog_t = t, t
                    best_d = math.hypot(goal[0] - x, goal[1] - y)
                    new_goal = True
                    stats['goals'] += 1

        # --- planeamento A* (ao mudar de objetivo e a cada 2 s, como o astar_planner)
        if goal is not None and (new_goal or k % 20 == 0):
            cost = build_cost_grid(grid, INFO, planner_params)
            pts = plan_path_on_cost(cost, INFO, (x, y), goal, planner_params)
            stats['replans'] += 1
            if pts is None:
                blacklist.append(goal)
                goal, path = None, []
                follower.set_path([], True)
            else:
                path = pts
                follower.set_path(pts, new_goal)

        # --- controlo: PID (C++) -> filtro de segurança (C++)
        v_des, w_des = follower.command(x, y, th, goal) if goal is not None else (0.0, 0.0)
        if abs(v_des) > 1e-6 or abs(w_des) > 1e-6:
            rng = np.nan_to_num(ranges, nan=0.0, posinf=np.inf).astype(np.float32)
            ov, ow, st = ctypes.c_double(), ctypes.c_double(), ctypes.c_int()
            lib.avoid_filter(avoid, rng.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), LIDAR_BEAMS,
                             -math.pi, 2 * math.pi / LIDAR_BEAMS, LIDAR_MIN, LIDAR_MAX,
                             v_des, w_des, ctypes.byref(ov), ctypes.byref(ow), ctypes.byref(st))
            v_des, w_des, state = ov.value, ow.value, st.value
        else:
            state = 0

        # --- cinemática diferencial com limites de aceleração (como o plugin DiffDrive)
        v_cur += float(np.clip(v_des - v_cur, -1.0 * DT, 1.0 * DT))
        w_cur += float(np.clip(w_des - w_cur, -2.5 * DT, 2.5 * DT))
        nth = th + w_cur * DT
        nx, ny = x + v_cur * math.cos(nth) * DT, y + v_cur * math.sin(nth) * DT
        r0, c0 = INFO.world_to_grid(nx, ny)
        rr = int(math.ceil(ROBOT_RADIUS / RES))
        win = truth[max(0, r0 - rr):r0 + rr + 1, max(0, c0 - rr):c0 + rr + 1]
        ys_, xs_ = np.nonzero(win)
        if len(ys_) and np.min(np.hypot((ys_ + max(0, r0 - rr) + 0.5) * RES + ORIGIN - ny,
                                        (xs_ + max(0, c0 - rr) + 0.5) * RES + ORIGIN - nx)) < ROBOT_RADIUS:
            collisions += 1
            v_cur = 0.0
            th = nth
        else:
            x, y, th = nx, ny, nth
        trail.append((x, y))

        if k % frame_every == 0 or done:
            frames.append(dict(t=t, x=x, y=y, th=th, grid=grid.copy(), path=list(path),
                               goal=goal, frontiers=[INFO.grid_to_world(*f.target) for f in frontiers],
                               trail=list(trail), origin=origin, angles=angles, ranges=ranges.copy(),
                               state=state_names[state], v=v_cur, done=done))
        if done:
            break

    known = np.mean(mapper.occupancy()[~truth] >= 0)
    return dict(frames=frames, truth=truth, kind=kind, collisions=collisions, time=t,
                done=done, known=known, stats=stats)


# ----------------------------------------------------------------------------- desenho
def render(result, out_gif, out_png, fps, max_size):
    truth_rgb = np.ones((N, N, 3))
    truth_rgb[:] = (0.96, 0.96, 0.94)
    kind = result['kind']
    truth_rgb[kind == 1] = (0.35, 0.37, 0.40)
    truth_rgb[kind == 2] = (0.62, 0.43, 0.25)
    truth_rgb[kind == 3] = (0.86, 0.10, 0.10)

    fig, (axw, axm) = plt.subplots(1, 2, figsize=(10, 5.3), dpi=90)
    fig.patch.set_facecolor('white')
    for ax, title in ((axw, 'Mundo + LiDAR'), (axm, 'Mapa construído + planeamento A*')):
        ax.set_xlim(-6.3, 6.3)
        ax.set_ylim(-6.3, 6.3)
        ax.set_aspect('equal')
        ax.set_xticks([])
        ax.set_yticks([])
        ax.set_title(title, fontsize=11)
    axw.imshow(truth_rgb, origin='lower', extent=EXTENT, interpolation='nearest')
    map_img = axm.imshow(np.zeros((N, N, 3)), origin='lower', extent=EXTENT, interpolation='nearest')

    rays = axw.plot([], [], color=(1.0, 0.35, 0.35), lw=0.4, alpha=0.6)[0]
    hits = axw.plot([], [], '.', color=(0.9, 0.1, 0.1), ms=1.5)[0]
    trail_w = axw.plot([], [], color=(0.1, 0.4, 0.9), lw=1.0, alpha=0.6)[0]
    path_w = axw.plot([], [], color=(0.0, 0.75, 0.35), lw=1.6)[0]
    path_m = axm.plot([], [], color=(0.0, 0.75, 0.35), lw=2.0)[0]
    fr_m = axm.plot([], [], 'o', color=(0.1, 0.55, 1.0), ms=5, alpha=0.85)[0]
    goal_w = axw.plot([], [], '*', color=(1.0, 0.75, 0.0), ms=14, mec='k', mew=0.6)[0]
    goal_m = axm.plot([], [], '*', color=(1.0, 0.75, 0.0), ms=14, mec='k', mew=0.6)[0]
    bodies = []
    for ax in (axw, axm):
        body = Circle((0, 0), 0.24, fc=(0.05, 0.35, 0.75), ec='k', lw=0.8, zorder=5)
        nose = Polygon(np.zeros((3, 2)), closed=True, fc='white', ec='none', zorder=6)
        ax.add_patch(body)
        ax.add_patch(nose)
        bodies.append((body, nose))
    title = fig.suptitle('', fontsize=12, fontweight='bold')
    fig.text(0.5, 0.015, 'Simulação 2D gerada com o código do projeto (A*, fronteiras, PID e filtro de '
             'segurança em C++). Não é uma captura do Gazebo.', ha='center', fontsize=8, color='0.35')
    fig.subplots_adjust(left=0.01, right=0.99, top=0.88, bottom=0.06, wspace=0.03)

    images = []
    frames = result['frames']
    for i, f in enumerate(frames):
        g = f['grid']
        rgb = np.empty((N, N, 3))
        rgb[:] = (0.72, 0.74, 0.77)
        rgb[g == 0] = (1.0, 1.0, 1.0)
        rgb[g == 100] = (0.08, 0.08, 0.10)
        map_img.set_data(rgb)

        ox, oy = f['origin']
        sel = np.arange(0, len(f['angles']), 3)
        d = np.where(np.isfinite(f['ranges'][sel]), f['ranges'][sel], LIDAR_MAX)
        d = np.nan_to_num(d, nan=0.0)
        ex = ox + np.cos(f['th'] + f['angles'][sel]) * d
        ey = oy + np.sin(f['th'] + f['angles'][sel]) * d
        rx = np.column_stack([np.full_like(ex, ox), ex, np.full_like(ex, np.nan)]).ravel()
        ry = np.column_stack([np.full_like(ey, oy), ey, np.full_like(ey, np.nan)]).ravel()
        rays.set_data(rx, ry)
        finite = np.isfinite(f['ranges'][sel])
        hits.set_data(ex[finite], ey[finite])

        tr = np.asarray(f['trail'])
        trail_w.set_data(tr[:, 0], tr[:, 1])
        p = np.asarray(f['path']) if f['path'] else np.empty((0, 2))
        path_w.set_data(p[:, 0], p[:, 1])
        path_m.set_data(p[:, 0], p[:, 1])
        fr = np.asarray(f['frontiers']) if f['frontiers'] else np.empty((0, 2))
        fr_m.set_data(fr[:, 0], fr[:, 1])
        gx, gy = (f['goal'] if f['goal'] is not None else (np.nan, np.nan))
        goal_w.set_data([gx], [gy])
        goal_m.set_data([gx], [gy])
        for body, nose in bodies:
            body.center = (f['x'], f['y'])
            c, s = math.cos(f['th']), math.sin(f['th'])
            nose.set_xy([(f['x'] + 0.22 * c, f['y'] + 0.22 * s),
                         (f['x'] - 0.08 * c - 0.11 * s, f['y'] - 0.08 * s + 0.11 * c),
                         (f['x'] - 0.08 * c + 0.11 * s, f['y'] - 0.08 * s - 0.11 * c)])
        status = 'exploração concluída' if f['done'] else f"segurança: {f['state']}"
        title.set_text(f"CIPRI Autonomous Robotics  |  exploração por fronteiras  |  t = {f['t']:5.1f} s"
                       f"  |  v = {f['v']:.2f} m/s  |  {status}")

        fig.canvas.draw()
        img = Image.frombuffer('RGBA', fig.canvas.get_width_height(), fig.canvas.buffer_rgba()).convert('RGB')
        if max(img.size) > max_size:
            ratio = max_size / max(img.size)
            img = img.resize((int(img.size[0] * ratio), int(img.size[1] * ratio)), Image.LANCZOS)
        images.append(img.quantize(colors=96, method=Image.MEDIANCUT, dither=Image.NONE))
        if i == len(frames) - 1:
            img.save(out_png, optimize=True)

    hold = [images[-1]] * int(fps * 2.5)   # pausa no fim
    images[0].save(out_gif, save_all=True, append_images=images[1:] + hold,
                   duration=int(1000 / fps), loop=0, optimize=True, disposal=1)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--max-time', type=float, default=420.0, help='tempo máximo simulado (s)')
    ap.add_argument('--frame-every', type=int, default=8, help='passos de simulação por imagem')
    ap.add_argument('--fps', type=int, default=12)
    ap.add_argument('--max-size', type=int, default=900, help='largura máxima do GIF (px)')
    ap.add_argument('--out', default=os.path.join(ROOT, 'docs', 'media'))
    args = ap.parse_args()

    os.makedirs(args.out, exist_ok=True)
    res = simulate(args.max_time, args.frame_every)
    print(f"Simulado: {res['time']:.1f} s | exploração concluída: {res['done']} | "
          f"mapa conhecido: {100 * res['known']:.1f}% | objetivos: {res['stats']['goals']} | "
          f"colisões: {res['collisions']} | imagens: {len(res['frames'])}")
    gif = os.path.join(args.out, 'cipri_demo.gif')
    png = os.path.join(args.out, 'cipri_demo_final.png')
    render(res, gif, png, args.fps, args.max_size)
    print(f'GIF: {gif} ({os.path.getsize(gif) / 1e6:.1f} MB)')
    print(f'PNG: {png}')


if __name__ == '__main__':
    main()
