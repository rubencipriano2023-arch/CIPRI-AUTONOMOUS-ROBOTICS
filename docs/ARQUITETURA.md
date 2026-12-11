# CIPRI — Arquitetura técnica

Este documento explica como cada módulo funciona e porque foi desenhado assim.

## 0. Visão geral: pilha de navegação própria (não Nav2)

| Camada | Neste projeto | Equivalente no Nav2 |
|---|---|---|
| SLAM / localização | `slam_toolbox` (pacote externo) | `slam_toolbox` / AMCL |
| Planeador global | `astar_planner`: A* próprio em Python | `planner_server` (NavFn, Smac) |
| Controlador local | `pid_controller`: pure-pursuit + 2 PID em C++ | `controller_server` (DWB, RPP, MPPI) |
| Segurança / desvio | `obstacle_avoidance`: filtro LiDAR em C++ | costmap local + collision monitor |
| Exploração | `frontier_explorer`: fronteiras em Python | (pacotes externos, ex. explore_lite) |
| Orquestração | tópicos simples (`/goal_pose`, `/plan`, `/navigation/goal_reached`) | Behavior Trees + ações |

A escolha de escrever os algoritmos de raiz é deliberada: o objetivo do projeto é demonstrar
planeamento, controlo e perceção, não a configuração do Nav2. Em contrapartida, esta pilha não tem
costmaps em camadas, recuperação por behavior trees nem controladores com modelo dinâmico. Como as
interfaces são tópicos ROS padrão, pode ser trocada pelo Nav2 sem alterar o robô nem a simulação.

## 1. Robô e sensores (`cipri_description`)

| Componente | Especificação |
|---|---|
| Chassis | 0,42 × 0,32 × 0,12 m, 5 kg |
| Rodas motrizes | raio 0,07 m, separação 0,36 m (tração diferencial) |
| Roda livre | esfera r = 0,035 m, atrito ≈ 0 |
| LiDAR | `gpu_lidar`, 360 amostras (1°), 0,12–12 m, 10 Hz, ruído σ = 1 cm |
| Câmara | 640 × 480, FOV horizontal 1,2 rad, 15 Hz |

O `base_link` fica no eixo das rodas, por isso o centro de rotação do robô coincide com a origem
do frame — simplifica a cinemática do PID.

## 2. Simulação (`cipri_gazebo`)

O mundo `cipri_world.sdf` é uma sala de 12 × 12 m com duas paredes interiores que formam um
**percurso em S** (obriga o planeador a encontrar passagens). Tem caixas como obstáculos e três
cilindros vermelhos que o nó de visão reconhece.

A ponte `ros_gz_bridge` liga apenas os tópicos necessários (ver `config/ros_gz_bridge.yaml`).

## 3. SLAM (`slam_toolbox`)

Modo *online async*: recebe `/scan` e a TF `odom → base_footprint`, faz scan-matching
(correlação) para corrigir a deriva da odometria e publica:

- `/map` — grelha de ocupação a 5 cm/célula, atualizada a cada 2 s;
- a TF `map → odom`, que completa a cadeia de localização.

O fecho de ciclos (*loop closure*) está ativo, o que corrige o mapa quando o robô volta a zonas
já visitadas.

**Localização num mapa gravado** (`slam_mode:=localization map:=<caminho>`):
1. `./scripts/save_map.sh <nome>` chama o serviço `/slam_toolbox/serialize_map` e grava o
   *pose graph* (`<nome>.posegraph` + `<nome>.data`). Grava também a imagem `<nome>.pgm/.yaml` com o
   `map_saver_cli`.
2. O `slam.launch.py` valida o ficheiro, gera em tempo de arranque uma cópia de
   `slam_toolbox_localization_params.yaml` com `map_file_name` preenchido e lança o
   `localization_launch.py` do slam_toolbox.
3. O robô começa na pose inicial do mapeamento (`map_start_at_dock: true`). A pose pode ser corrigida
   com "2D Pose Estimate" no RViz (`/initialpose`).

## 4. Planeamento de trajetórias — A* (`cipri_navigation/planner_core.py`)

1. **Mapa de custos**
   - células com ocupação ≥ 65 → obstáculo;
   - obstáculos **dilatados** por `inflation_radius` (disco) → intransitáveis (∞);
   - faixa adicional até `cost_band_radius` → custo extra (`proximity_cost`), para manter o robô
     afastado das paredes sempre que possível;
   - células desconhecidas → custo `unknown_cost` (permite planear durante a exploração).
2. **A\*** em grelha de 8 vizinhos, custo `passo × custo_da_célula`, heurística *octile*
   (admissível, pois o custo mínimo é 1). Os movimentos diagonais não podem "cortar cantos".
3. **Encaixe**: se o robô ou o objetivo estiverem dentro de uma zona inflacionada, uma BFS procura a
   célula livre mais próxima (até 1 m).
4. **Suavização por linha de vista *supercover***: remove pontos intermédios sempre que o segmento
   direto atravessa apenas células de custo mínimo. Ao contrário de Bresenham, a linha *supercover*
   inclui **todas** as células tocadas pelo segmento e, quando este passa exatamente num canto,
   as duas células vizinhas desse canto. Assim a suavização nunca corta cantos de obstáculos.
5. **Densificação**: pontos a cada 10 cm, para o seguidor PID ter uma referência contínua.

A trajetória é recalculada a cada 2 s enquanto existir objetivo, acompanhando o crescimento do mapa.
Num mapa de 260 × 260 células, um percurso em S de 16 m é calculado em ≈ 0,2 s.

## 5. Controlo PID (`cipri_control/pid.cpp`, `pid_controller_node.cpp`)

**Biblioteca PID** (independente do ROS, testada com gtest):

```
u = Kp·e + Ki·∫e dt + Kd·de/dt
```

- saturação da saída a `[output_min, output_max]`;
- limite absoluto do integral;
- **anti-windup por integração condicional**: o integral só é atualizado se a saída não estiver
  saturada, ou se o erro ajudar a sair da saturação;
- filtro passa-baixo de 1ª ordem no termo derivativo (reduz o ruído da TF).

**Seguidor de trajetória** (pure-pursuit + 2 PIDs):

1. obtém a pose `map → base_footprint`;
2. encontra o ponto mais próximo da trajetória (procura monotónica numa janela) e avança até um
   ponto a `lookahead_distance`;
3. `erro_angular = atan2(Δy, Δx) − yaw` → **PID angular** → ω;
4. `distância_ao_objetivo` → **PID linear** → v, multiplicado por `cos(erro_angular)`;
5. se `|erro_angular| > rotate_in_place_angle`, v = 0 (roda no lugar);
6. a menos de `goal_tolerance` do objetivo pára e publica `/navigation/goal_reached`.

## 6. Deteção e desvio de obstáculos (`cipri_control/avoidance.cpp`)

O varrimento é dividido em sectores (frente ±0,45 rad; laterais até ±1,5 rad). Com as distâncias
mínimas de cada sector:

| Estado | Condição | Ação |
|---|---|---|
| CLEAR | frente > `slow_distance` | comando desejado (limitado) |
| SLOW | `stop` < frente < `slow` | v × escala linear; ω += repulsão para o lado mais livre |
| BLOCKED | frente < `stop_distance` | v = 0 (ou recuo lento); roda para o lado mais livre |

- **Histerese**: só sai de BLOCKED quando a frente ultrapassa `1,25 × stop_distance`, e a direção de
  rotação fica memorizada — evita o robô "hesitar" entre esquerda e direita.
- **Correção lateral**: paredes muito próximas de lado acrescentam uma pequena rotação de afastamento.
- **Visão**: se `/vision/obstacle_detected` for verdadeiro, a velocidade linear é reduzida a metade.
- **Exploração reativa** (`explore:=true`): sem objetivo, o robô avança e roda para o lado com mais
  espaço. É simples e não garante cobertura total do mapa; para isso existe a exploração por
  fronteiras (secção 7).

Este nó funciona como **camada de segurança**: tudo o que chega a `/cmd_vel_nav` (PID ou teleop)
passa por ele antes de chegar aos motores.

## 7. Exploração por fronteiras (`cipri_navigation/frontier_core.py`)

Baseada no método de Yamauchi (1997):

1. **Fronteira** = célula livre (ocupação entre 0 e 25) com pelo menos uma vizinha desconhecida (-1).
2. As células de fronteira são agrupadas em regiões 8-conexas; regiões com menos de
   `min_frontier_size` células são ignoradas (ruído).
3. O **alvo** de cada região é a célula da própria região mais próxima do centróide, por isso fica
   sempre numa célula livre e real.
4. **Pontuação:** `distância ao robô − size_weight × tamanho`. Prefere fronteiras próximas e grandes;
   ignora alvos a menos de `min_goal_distance` e perto de objetivos falhados (lista negra).
5. O alvo é publicado em `/goal_pose`; o A* e o PID levam o robô até lá.
6. O objetivo termina quando o robô chega (`/navigation/goal_reached`), quando a fronteira deixa de
   existir (o robô já a viu) ou quando não há progresso (`progress_timeout`). Neste último caso o
   alvo vai para a lista negra.
7. Sem fronteiras válidas, a exploração está concluída e é publicado `/exploration/done`.

## 8. Visão computacional (`cipri_navigation/vision_core.py`)

1. BGR → HSV;
2. duas máscaras de vermelho (o matiz dá a volta em 0/180);
3. abertura + fecho morfológico (remove ruído e preenche buracos);
4. contornos externos, filtrados por área mínima;
5. para cada deteção: caixa, centróide, fracção da imagem e ângulo
   `bearing = −(cx − w/2)/(w/2) · FOV/2` (positivo = à esquerda, convenção ROS).

Se a maior deteção ocupar mais de `close_area_ratio` da imagem, o objeto é considerado próximo.

## 9. Integração C++ ↔ Python

As duas linguagens comunicam exclusivamente por tópicos ROS 2 com mensagens padrão, o que permite
substituir qualquer módulo (p. ex. trocar o A* pelo Nav2) sem alterar os restantes:

```
Python  astar_planner ── nav_msgs/Path ──►  C++ pid_controller
C++     pid_controller ── std_msgs/Bool ──►  Python mission_node / astar_planner
Python  vision_node ── std_msgs/Bool ──►  C++ obstacle_avoidance
Python  frontier_explorer ── geometry_msgs/PoseStamped ──►  Python astar_planner ──► C++ pid_controller
```

Os algoritmos estão separados dos nós ROS (`pid.cpp`, `avoidance.cpp`, `planner_core.py`,
`frontier_core.py`, `vision_core.py`), o que os torna testáveis sem simulação.
