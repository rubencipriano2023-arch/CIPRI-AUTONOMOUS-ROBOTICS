# Demonstração 2D e imagem do robô

Scripts que geram as imagens do README a partir do código e dos ficheiros reais do projeto.

| Script | Gera | Usa |
|---|---|---|
| `sim2d_demo.py` | `docs/media/cipri_demo.gif` e `cipri_demo_final.png` | `planner_core.py` (A\*), `frontier_core.py` (fronteiras), `pid.cpp` e `avoidance.cpp` (C++, via ctypes), `cipri_world.sdf` |
| `render_robot.py` | `docs/media/cipri_robot.png` | `cipri_robot.urdf.xacro` |

```bash
pip install numpy matplotlib pillow xacro
python3 tools/demo_2d/sim2d_demo.py      # compila automaticamente libcipri_core.so com g++
python3 tools/demo_2d/render_robot.py
```

**Limitações da demonstração 2D** (diferenças em relação ao sistema completo em Gazebo):
- cinemática diferencial ideal, sem física;
- LiDAR 2D por ray-casting na grelha do mundo;
- mapeamento por grelha de ocupação com pose conhecida, em vez do slam_toolbox;
- a lógica do seguidor de trajetória replica a do `pid_controller_node`, usando a classe PID real em C++.
