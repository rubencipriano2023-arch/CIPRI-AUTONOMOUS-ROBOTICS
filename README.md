# CIPRI Autonomous Robotics

[![CI](https://github.com/rubencipriano2023-arch/cipri-robotics/actions/workflows/ci.yml/badge.svg)](https://github.com/rubencipriano2023-arch/cipri-robotics/actions/workflows/ci.yml)
![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E)
![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)
![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C)
![Python 3](https://img.shields.io/badge/Python-3-3776AB)
![Licença MIT](https://img.shields.io/badge/licen%C3%A7a-MIT-green)

![Demonstração: exploração por fronteiras](docs/media/cipri_demo.gif)

*Exploração autónoma do mundo `cipri_world`: à esquerda o mundo e o LiDAR; à direita o mapa a ser
construído, as fronteiras (azul) e a trajetória do A\* (verde). Simulação 2D gerada com o código do
projeto (A\*, fronteiras, PID e filtro de segurança em C++) pelo script
[`tools/demo_2d/sim2d_demo.py`](tools/demo_2d/sim2d_demo.py). Não é uma captura do Gazebo:
a física e o LiDAR são simplificados e o mapeamento usa a pose conhecida em vez do slam_toolbox.*

Robô móvel autónomo de tração diferencial, simulado em **Gazebo Harmonic** e controlado com **ROS 2 Jazzy**.
O sistema faz mapeamento e localização (SLAM), planeia trajetórias com A*, segue-as com controlo PID,
deteta e desvia-se de obstáculos com LiDAR, explora o ambiente por fronteiras e usa visão computacional
(OpenCV) para reconhecer objetos.

> **Nota sobre a arquitetura:** a navegação é uma **pilha própria**, escrita de raiz neste projeto
> (planeador A* em Python, seguidor de trajetória PID e filtro de segurança em C++, explorador de fronteiras).
> **Não usa o Nav2.** Do ecossistema ROS 2 são usados o `slam_toolbox` (SLAM e localização),
> o `ros_gz` (ligação ao Gazebo), o `robot_state_publisher` e o `map_saver` do `nav2_map_server`,
> este último só para gravar mapas em imagem. O objetivo é mostrar a implementação dos algoritmos;
> como as interfaces são tópicos ROS padrão (`/map`, `/goal_pose`, `/plan`, `/cmd_vel`), a pilha pode ser
> substituída pelo Nav2 sem alterar o robô nem a simulação.

| Funcionalidade | Implementação | Linguagem |
|---|---|---|
| Navegação autónoma (pilha própria, não Nav2) | `astar_planner` + `pid_controller` + `mission_node` | Python + C++ |
| Exploração autónoma | `frontier_explorer` (fronteiras, Yamauchi) ou exploração reativa no `obstacle_avoidance` | Python / C++ |
| Deteção e desvio de obstáculos | `obstacle_avoidance` (sectores LiDAR, estados CLEAR/SLOW/BLOCKED) | C++ |
| Simulação de sensores LiDAR | `gpu_lidar` 360°, 10 Hz, 12 m, com ruído gaussiano | URDF/SDF |
| Localização e mapeamento (SLAM) | `slam_toolbox`: mapeamento online e localização num mapa gravado | config |
| Controlo de movimento com PID | Biblioteca `cipri_control::PID` (anti-windup, filtro derivativo) | C++ |
| Planeamento de trajetórias | A* com inflação, custos de proximidade e suavização por linha de vista *supercover* | Python |
| Visão computacional | Segmentação HSV + contornos em OpenCV (`vision_node`) | Python |
| Integração C++ ↔ Python | Tópicos ROS 2 (`/plan`, `/cmd_vel_nav`, `/vision/*`) | — |

### Estado do projeto

- ✅ Os 5 pacotes compilam com ROS 2 Jazzy (`colcon build`), sem avisos do compilador.
- ✅ 52 testes unitários a passar: 18 em C++ (gtest) e 34 em Python (pytest). São corridos automaticamente pelo CI a cada envio.
- ✅ Integração verificada com os nós reais: planeamento A*, seguimento PID, travagem perante obstáculos e deteção visual.
- ✅ Launch files verificados nos modos normal, leve, exploração por fronteiras e localização.
- 🔜 Validação visual da simulação completa no Gazebo (capturas e GIF de demonstração).

---

## O robô

<p align="center"><img src="docs/media/cipri_robot.png" alt="Modelo URDF do robô CIPRI" width="560"></p>

Tração diferencial com duas rodas motrizes e uma roda livre, LiDAR 2D de 360° no topo e câmara RGB
frontal. A imagem é gerada diretamente a partir do URDF pelo script
[`tools/demo_2d/render_robot.py`](tools/demo_2d/render_robot.py).

## 1. Arquitetura

```mermaid
flowchart LR
    subgraph Gazebo["Gazebo Harmonic"]
        Robot["Robô CIPRI<br/>DiffDrive + LiDAR + Câmara"]
    end

    Bridge["ros_gz_bridge"]
    SLAM["slam_toolbox<br/>(SLAM)"]
    Planner["astar_planner<br/>(Python, A*)"]
    PID["pid_controller<br/>(C++, PID)"]
    Safety["obstacle_avoidance<br/>(C++, LiDAR)"]
    Vision["vision_node<br/>(Python, OpenCV)"]
    Mission["mission_node<br/>(Python)"]
    Frontier["frontier_explorer<br/>(Python)"]
    RViz["RViz2"]

    Robot <--> Bridge
    Bridge -- "/scan, /odom, /tf" --> SLAM
    SLAM -- "/map + TF map→odom" --> Planner
    RViz -- "/goal_pose" --> Planner
    Mission -- "/goal_pose" --> Planner
    SLAM -- "/map" --> Frontier
    Frontier -- "/goal_pose" --> Planner
    Planner -- "/plan" --> PID
    PID -- "/cmd_vel_nav" --> Safety
    PID -- "/navigation/goal_reached" --> Mission
    Bridge -- "/scan" --> Safety
    Bridge -- "/camera/image_raw" --> Vision
    Vision -- "/vision/obstacle_detected" --> Safety
    Safety -- "/cmd_vel" --> Bridge
```

Árvore de TF: `map → odom → base_footprint → base_link → {rodas, caster, lidar_link, camera_link}`

- `map → odom`: slam_toolbox
- `odom → base_footprint`: plugin DiffDrive do Gazebo (via bridge)
- restantes: `robot_state_publisher` a partir do URDF

Mais detalhes sobre os algoritmos em [`docs/ARQUITETURA.md`](docs/ARQUITETURA.md).

---

## 2. Estrutura do projeto

```
cipri_autonomous_robotics/            ← workspace colcon (abrir esta pasta no VS Code)
├── .vscode/                          tarefas, IntelliSense C++/Python, depuração
├── .devcontainer/                    ambiente Docker ROS 2 Jazzy + Gazebo (opcional)
├── .github/workflows/ci.yml          compilação e testes automáticos
├── docs/ARQUITETURA.md               explicação técnica dos algoritmos
├── maps/                             mapas gravados pelo SLAM
├── docs/media/                       GIF de demonstração e imagem do robô
├── tools/demo_2d/                    geradores da demonstração 2D e da imagem do robô
├── scripts/                          instalar, compilar, testar, gravar mapa, enviar objetivo
└── src/
    ├── cipri_description/            URDF/xacro do robô + configs RViz
    ├── cipri_gazebo/                 mundo .sdf, bridge ROS↔Gazebo, launch da simulação
    ├── cipri_control/        (C++)   PID, seguidor de trajetória, desvio de obstáculos, gtest
    ├── cipri_navigation/     (Python) A*, exploração por fronteiras, visão OpenCV, missões, pytest
    └── cipri_bringup/                launch files completos + parâmetros (nós, SLAM)
```

---

## 3. Requisitos

| | Versão |
|---|---|
| Sistema operativo | **Ubuntu 24.04** (nativo, WSL2 no Windows, ou devcontainer) |
| ROS 2 | **Jazzy Jalisco** |
| Simulador | **Gazebo Harmonic** (instalado com `ros-jazzy-ros-gz`) |
| Compilador | GCC com C++17, CMake ≥ 3.8 |
| Python | 3.12 + OpenCV + NumPy |

**No Windows:** instale o WSL2 com Ubuntu 24.04 (`wsl --install -d Ubuntu-24.04`). O WSLg mostra as janelas do
Gazebo e do RViz. No VS Code, use a extensão *WSL* e abra a pasta a partir do Ubuntu
(`code .` dentro do terminal do WSL).

**Alternativa com Docker:** abra a pasta no VS Code e escolha *"Reopen in Container"*
(extensão *Dev Containers*). Para ver as janelas gráficas num host Linux, execute antes `xhost +local:docker`.

---

## 4. Instalação e compilação

```bash
# 1) ROS 2 Jazzy (se ainda não estiver instalado): https://docs.ros.org/en/jazzy/Installation.html

# 2) Dependências do projeto
cd cipri_autonomous_robotics
chmod +x scripts/*.sh
./scripts/install_dependencies.sh

# 3) Compilar
./scripts/build.sh            # equivalente a: colcon build --symlink-install

# 4) Em cada terminal novo
source install/setup.bash
```

---

## 5. Execução

### Sistema completo (navegação com objetivos dados no RViz)

```bash
ros2 launch cipri_bringup cipri_full.launch.py
```

No RViz carregue em **"2D Goal Pose"** e clique num ponto do mapa. O A* calcula a trajetória (linha verde),
o PID segue-a e o filtro de segurança desvia o robô de obstáculos inesperados.

### Modo leve (VM, MacBook com 8 GB de RAM, computadores modestos)

```bash
ros2 launch cipri_bringup cipri_full.launch.py lite:=true headless:=true
```

| | Normal | Leve (`lite:=true`) |
|---|---|---|
| Câmara | 640×480 a 15 Hz | 320×240 a 10 Hz |
| LiDAR | 360 raios a 10 Hz | 180 raios a 5 Hz |
| Física do Gazebo | passo de 1 ms, com sombras | passo de 4 ms, sem sombras (`cipri_world_lite.sdf`) |
| SLAM | mapa atualizado a cada 2 s | a cada 5 s (`slam_toolbox_params_lite.yaml`) |
| Planeador A* | recalcula a cada 2 s | a cada 4 s, sem mapa de debug |
| Controlo (PID e segurança) | 20 Hz | 10 Hz |
| Visão OpenCV | todas as imagens | 1 em cada 2 |

Os valores do modo leve estão em `src/cipri_bringup/config/cipri_params_lite.yaml` e
`slam_toolbox_params_lite.yaml`. `headless:=true` desliga a janela 3D do Gazebo (o RViz continua
a mostrar o robô, o mapa, o LiDAR e a trajetória), o que poupa ainda mais memória.

### Mapeamento autónomo

```bash
# Exploração por fronteiras: o robô escolhe sozinho as zonas por explorar (recomendado)
ros2 launch cipri_bringup cipri_full.launch.py frontier:=true

# Alternativa: exploração reativa simples (anda e desvia-se, sem objetivos)
ros2 launch cipri_bringup cipri_full.launch.py explore:=true

# Quando o mapa estiver completo (o frontier_explorer avisa "exploração concluída"), noutro terminal:
./scripts/save_map.sh meu_mapa
```

O `save_map.sh` grava o mapa em dois formatos: `maps/meu_mapa.posegraph/.data` (formato do slam_toolbox,
usado na localização) e `maps/meu_mapa.pgm/.yaml` (imagem do mapa).

### Localização num mapa gravado

```bash
ros2 launch cipri_bringup cipri_full.launch.py slam_mode:=localization map:=$PWD/maps/meu_mapa
```

O slam_toolbox carrega o mapa e localiza o robô nele, sem o alterar. O robô começa na pose inicial
do mapeamento. Se for colocado noutro sítio, indica-se a posição com **"2D Pose Estimate"** no RViz.

### Missão autónoma por waypoints (percurso em S)

```bash
ros2 launch cipri_bringup cipri_full.launch.py mission:=true
```

Os waypoints estão em `src/cipri_bringup/config/cipri_params.yaml` (`mission_node.waypoints`).

### Outros comandos úteis

```bash
# Ver apenas o modelo do robô
ros2 launch cipri_description display.launch.py

# Só a simulação (sem GUI do Gazebo)
ros2 launch cipri_gazebo sim.launch.py headless:=true

# Enviar um objetivo pela linha de comandos
./scripts/send_goal.sh 3.5 4.0

# Teleoperação pelo teclado (passa pelo filtro de segurança!)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_nav

# Estado do filtro de segurança
ros2 topic echo /safety/state
```

### Argumentos de `cipri_full.launch.py`

| Argumento | Por omissão | Descrição |
|---|---|---|
| `lite` | `false` | Modo leve (sensores, física, SLAM e nós mais leves) |
| `headless` | `false` | Gazebo sem interface gráfica |
| `use_rviz` | `true` | Abrir o RViz |
| `use_slam` | `true` | Arrancar o slam_toolbox |
| `use_vision` | `true` | Arrancar o nó OpenCV |
| `frontier` | `false` | Exploração autónoma por fronteiras |
| `explore` | `false` | Exploração reativa quando não há objetivo |
| `slam_mode` | `mapping` | `mapping` (construir mapa) ou `localization` (usar mapa gravado) |
| `map` | — | Mapa gravado, sem extensão (obrigatório com `slam_mode:=localization`) |
| `mission` | `false` | Executar a missão de waypoints |
| `x`, `y`, `yaw` | `-4.5`, `-4.5`, `0.0` | Posição inicial do robô |
| `world` | automático | Mundo de simulação (`cipri_world.sdf` ou `cipri_world_lite.sdf`) |

---

## 6. Verificar no VS Code

1. **File → Open Folder…** e escolha a pasta `cipri_autonomous_robotics`.
2. Aceite a instalação das **extensões recomendadas** (C/C++, CMake, Python, XML, YAML).
3. **Ctrl+Shift+B** executa a tarefa *CIPRI: Compilar (colcon build)*.
4. **Terminal → Run Task…** mostra todas as tarefas: testes, lançar o sistema, missão, teleoperação, gravar mapa, etc.
5. Depois da primeira compilação, o IntelliSense de C++ usa `build/cipri_control/compile_commands.json`.
6. No separador **Testing** (ícone do frasco) aparecem os testes pytest do A* e da visão.
   Também pode correr a tarefa *CIPRI: Testes Python rápidos* — funciona sem ROS instalado (só precisa de `numpy`, `opencv-python` e `pytest`).
7. Em **Run and Debug** há configurações para depurar Python (testes do A*) e o nó C++ com GDB.

---

## 7. Tópicos ROS 2

| Tópico | Tipo | Publicado por | Subscrito por |
|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | Gazebo (bridge) | slam_toolbox, obstacle_avoidance |
| `/camera/image_raw` | `sensor_msgs/Image` | Gazebo (bridge) | vision_node |
| `/odom` | `nav_msgs/Odometry` | Gazebo (bridge) | — |
| `/map` | `nav_msgs/OccupancyGrid` | slam_toolbox | astar_planner, RViz |
| `/goal_pose` | `geometry_msgs/PoseStamped` | RViz / mission_node / frontier_explorer | astar_planner |
| `/plan` | `nav_msgs/Path` | astar_planner | pid_controller, RViz |
| `/planner/inflated_map` | `nav_msgs/OccupancyGrid` | astar_planner | RViz (debug) |
| `/cmd_vel_nav` | `geometry_msgs/Twist` | pid_controller / teleop | obstacle_avoidance |
| `/cmd_vel` | `geometry_msgs/Twist` | obstacle_avoidance | Gazebo (bridge) |
| `/navigation/goal_reached` | `std_msgs/Bool` | pid_controller | astar_planner, mission_node |
| `/vision/obstacle_detected` | `std_msgs/Bool` | vision_node | obstacle_avoidance |
| `/vision/target_bearing` | `std_msgs/Float32` | vision_node | — |
| `/vision/debug_image` | `sensor_msgs/Image` | vision_node | RViz |
| `/safety/state` | `std_msgs/String` | obstacle_avoidance | — |
| `/exploration/frontiers` | `visualization_msgs/MarkerArray` | frontier_explorer | RViz |
| `/exploration/done` | `std_msgs/Bool` | frontier_explorer | — |

---

## 8. Testes

```bash
./scripts/run_tests.sh        # colcon test: 18 testes gtest (C++) + 34 testes pytest (Python)
```

- `cipri_control/test/test_pid.cpp` — termos P/I/D, saturação, anti-windup, convergência numa planta de 1ª ordem
- `cipri_control/test/test_avoidance.cpp` — sectores LiDAR, NaN/inf, estados SLOW/BLOCKED, histerese
- `cipri_navigation/test/test_planner_core.py` — A*, diagonais sem cortar cantos, inflação, células desconhecidas, suavização com linha de vista *supercover*
- `cipri_navigation/test/test_frontier_core.py` — deteção e agrupamento de fronteiras, escolha do alvo, lista negra, fim da exploração
- `cipri_navigation/test/test_vision_core.py` — deteção de vermelho, filtragem por área, ângulo do alvo, ajuste à resolução

---

## 9. Afinação

Todos os parâmetros estão em `src/cipri_bringup/config/cipri_params.yaml` (com `--symlink-install`
basta reiniciar o launch). Os mais relevantes:

- **PID angular** (`pid_controller.angular.kp/ki/kd`): se o robô oscilar, baixe o `kp` ou suba o `kd`; se for lento a alinhar, suba o `kp`.
- **`lookahead_distance`**: maior = trajetória mais suave, mas corta mais as curvas.
- **`stop_distance` / `slow_distance`**: margens do filtro de segurança.
- **`inflation_radius`**: margem do A* em relação às paredes (≥ raio do robô ≈ 0,29 m).

---

## 10. Resolução de problemas

| Sintoma | Solução |
|---|---|
| `Package 'cipri_bringup' not found` | Faltou `source install/setup.bash` no terminal |
| O Gazebo abre mas o robô não aparece | Verifique `ros2 topic echo /robot_description --once`; reinstale `ros-jazzy-ros-gz` |
| O RViz diz *"No transform from map"* | O SLAM demora alguns segundos a publicar o primeiro mapa; mova o robô ou aguarde |
| O robô não se mexe | `ros2 topic echo /safety/state` — se for `NO_SCAN`, a bridge do LiDAR não está ativa |
| `A* não encontrou trajetória` | O objetivo está dentro de uma parede/zona inflacionada; escolha outro ponto |
| Gazebo muito lento (WSL/VM) | Use `lite:=true headless:=true`; se ainda falhar, `export LIBGL_ALWAYS_SOFTWARE=1` |
| Janelas não aparecem no Docker | `xhost +local:docker` no host e confirme a variável `DISPLAY` |

---

## Autor

**Ruben**: projeto de robótica autónoma desenvolvido em ROS 2.

## Licença

MIT — ver [`LICENSE`](LICENSE).
