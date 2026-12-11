#!/usr/bin/env python3
"""Desenha o modelo 3D do robô CIPRI a partir do URDF real (gera docs/media/cipri_robot.png).

Lê src/cipri_description/urdf/cipri_robot.urdf.xacro (expandido com o xacro), percorre a árvore de
juntas e desenha as geometrias visuais (caixas, cilindros e esferas) com as cores dos materiais.

Uso:
    pip install xacro matplotlib numpy     # se necessário
    python3 tools/demo_2d/render_robot.py
"""
import math
import os
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Poly3DCollection  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
URDF_DIR = os.path.join(ROOT, 'src', 'cipri_description', 'urdf')
LIGHT = np.array([0.4, -0.5, 0.9]) / np.linalg.norm([0.4, -0.5, 0.9])


def expand_xacro():
    tmp = tempfile.mkdtemp()
    for f in os.listdir(URDF_DIR):
        shutil.copy(os.path.join(URDF_DIR, f), tmp)
    main = os.path.join(tmp, 'cipri_robot.urdf.xacro')
    with open(main, encoding='utf-8') as fh:
        text = fh.read().replace('$(find cipri_description)/urdf', tmp)
    with open(main, 'w', encoding='utf-8') as fh:
        fh.write(text)
    out = subprocess.check_output(['xacro', main])
    shutil.rmtree(tmp)
    return ET.fromstring(out)


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def origin_tf(elem):
    tf = np.eye(4)
    if elem is not None:
        xyz = [float(v) for v in elem.get('xyz', '0 0 0').split()]
        rpy = [float(v) for v in elem.get('rpy', '0 0 0').split()]
        tf[:3, :3] = rpy_matrix(*rpy)
        tf[:3, 3] = xyz
    return tf


def box_faces(sx, sy, sz):
    x, y, z = sx / 2, sy / 2, sz / 2
    v = np.array([[-x, -y, -z], [x, -y, -z], [x, y, -z], [-x, y, -z],
                  [-x, -y, z], [x, -y, z], [x, y, z], [-x, y, z]])
    idx = [[0, 1, 2, 3], [4, 5, 6, 7], [0, 1, 5, 4], [2, 3, 7, 6], [1, 2, 6, 5], [0, 3, 7, 4]]
    return [v[i] for i in idx]


def cylinder_faces(r, h, n=32):
    a = np.linspace(0, 2 * math.pi, n + 1)
    faces = []
    for i in range(n):
        p0 = [r * math.cos(a[i]), r * math.sin(a[i])]
        p1 = [r * math.cos(a[i + 1]), r * math.sin(a[i + 1])]
        faces.append(np.array([[*p0, -h / 2], [*p1, -h / 2], [*p1, h / 2], [*p0, h / 2]]))
    ring = np.array([[r * math.cos(t), r * math.sin(t)] for t in a[:-1]])
    faces.append(np.column_stack([ring, np.full(n, h / 2)]))
    faces.append(np.column_stack([ring[::-1], np.full(n, -h / 2)]))
    return faces


def sphere_faces(r, n=14):
    faces = []
    th = np.linspace(0, math.pi, n + 1)
    ph = np.linspace(0, 2 * math.pi, 2 * n + 1)
    for i in range(n):
        for j in range(2 * n):
            pts = []
            for t, p in ((th[i], ph[j]), (th[i + 1], ph[j]), (th[i + 1], ph[j + 1]), (th[i], ph[j + 1])):
                pts.append([r * math.sin(t) * math.cos(p), r * math.sin(t) * math.sin(p), r * math.cos(t)])
            faces.append(np.array(pts))
    return faces


def shade(color, face):
    n = np.cross(face[1] - face[0], face[2] - face[0])
    norm = np.linalg.norm(n)
    k = 0.55 + 0.45 * abs(float(np.dot(n / norm, LIGHT))) if norm > 1e-12 else 0.8
    return tuple(min(1.0, c * k) for c in color[:3]) + (1.0,)


def main():
    robot = expand_xacro()
    colors = {m.get('name'): [float(v) for v in m.find('color').get('rgba').split()]
              for m in robot.findall('material') if m.find('color') is not None}
    # transformações de cada link a partir de base_footprint
    world = {'base_footprint': np.eye(4)}
    joints = robot.findall('joint')
    changed = True
    while changed:
        changed = False
        for j in joints:
            parent, child = j.find('parent').get('link'), j.find('child').get('link')
            if parent in world and child not in world:
                world[child] = world[parent] @ origin_tf(j.find('origin'))
                changed = True

    polys, face_colors = [], []
    for link in robot.findall('link'):
        vis = link.find('visual')
        if vis is None or link.get('name') not in world:
            continue
        tf = world[link.get('name')] @ origin_tf(vis.find('origin'))
        geom = vis.find('geometry')
        mat = vis.find('material')
        color = colors.get(mat.get('name') if mat is not None else '', [0.7, 0.7, 0.7, 1])
        if geom.find('box') is not None:
            faces = box_faces(*[float(v) for v in geom.find('box').get('size').split()])
        elif geom.find('cylinder') is not None:
            c = geom.find('cylinder')
            faces = cylinder_faces(float(c.get('radius')), float(c.get('length')))
        elif geom.find('sphere') is not None:
            faces = sphere_faces(float(geom.find('sphere').get('radius')))
        else:
            continue
        for f in faces:
            pts = (tf[:3, :3] @ f.T).T + tf[:3, 3]
            polys.append(pts)
            face_colors.append(shade(color, pts))

    fig = plt.figure(figsize=(9, 6), dpi=110)
    ax = fig.add_subplot(111, projection='3d')
    ax.computed_zorder = False
    # sombra no chão
    t = np.linspace(0, 2 * math.pi, 60)
    ax.add_collection3d(Poly3DCollection([np.column_stack([0.27 * np.cos(t) - 0.02, 0.21 * np.sin(t),
                                                           np.zeros_like(t)])],
                                         facecolors=(0, 0, 0, 0.12), edgecolors='none', zorder=0))
    ax.add_collection3d(Poly3DCollection(polys, facecolors=face_colors, edgecolors=(0, 0, 0, 0.15),
                                         linewidths=0.2, zorder=1))
    ax.set_xlim(-0.24, 0.24)
    ax.set_ylim(-0.24, 0.24)
    ax.set_zlim(0.0, 0.24)
    ax.set_box_aspect((1, 1, 0.5), zoom=1.35)
    ax.view_init(elev=24, azim=-58)
    ax.set_axis_off()
    fig.canvas.draw()

    from mpl_toolkits.mplot3d import proj3d
    labels = [('LiDAR 360°', world['lidar_link'][:3, 3] + [0, 0, 0.02], (-70, 55)),
              ('Câmara RGB', world['camera_link'][:3, 3], (75, 40)),
              ('Roda motriz', world['right_wheel_link'][:3, 3] + [0, -0.02, 0], (-60, -55)),
              ('Chassis', world['base_link'][:3, 3] + [-0.12, 0.02, 0.09], (-85, 35))]
    for text, pos, offset in labels:
        x2, y2, _ = proj3d.proj_transform(*pos, ax.get_proj())
        ax.annotate(text, xy=(x2, y2), xytext=offset, textcoords='offset points', fontsize=11,
                    color='0.15', ha='center', zorder=10,
                    bbox=dict(boxstyle='round,pad=0.3', fc='white', ec='0.55'),
                    arrowprops=dict(arrowstyle='-|>', color='0.3', lw=1.0))
    fig.suptitle('Robô CIPRI: modelo URDF (tração diferencial, LiDAR 2D e câmara)',
                 fontsize=13, fontweight='bold', y=0.95)
    fig.text(0.5, 0.04, 'Imagem gerada a partir de cipri_robot.urdf.xacro  |  chassis 0,42 × 0,32 m  |  '
             'rodas Ø 0,14 m', ha='center', fontsize=9, color='0.4')
    out = os.path.join(ROOT, 'docs', 'media', 'cipri_robot.png')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    fig.savefig(out, bbox_inches='tight', pad_inches=0.1, facecolor='white')
    print(out)


if __name__ == '__main__':
    main()
