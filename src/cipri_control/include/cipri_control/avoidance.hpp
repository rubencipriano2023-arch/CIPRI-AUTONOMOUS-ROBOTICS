// CIPRI Autonomous Robotics - Lógica de deteção e desvio de obstáculos (sem dependências ROS)
//
// O varrimento LiDAR é dividido em sectores (frente, frente-esquerda, frente-direita,
// esquerda, direita). A partir das distâncias mínimas de cada sector, o filtro:
//   * BLOCKED -> obstáculo dentro da distância de paragem: pára e roda para o lado mais livre
//   * SLOW    -> obstáculo dentro da distância de abrandamento: reduz a velocidade linear
//                proporcionalmente e acrescenta uma componente angular repulsiva
//   * CLEAR   -> deixa passar o comando desejado (limitado aos máximos)
//
// Usa histerese para evitar oscilações entre estados.

#ifndef CIPRI_CONTROL__AVOIDANCE_HPP_
#define CIPRI_CONTROL__AVOIDANCE_HPP_

#include <string>
#include <vector>

namespace cipri_control
{

struct ScanSectors
{
  double front{0.0};
  double front_left{0.0};
  double front_right{0.0};
  double left{0.0};
  double right{0.0};
};

struct AvoidanceParams
{
  double stop_distance{0.40};
  double slow_distance{0.90};
  double front_half_angle{0.45};   // rad
  double side_angle{1.50};         // rad
  double max_linear{0.35};         // m/s
  double max_angular{1.20};        // rad/s
  double avoid_gain{1.2};
  double release_factor{1.25};     // histerese para sair de BLOCKED
  double side_margin_factor{0.6};  // fracção de stop_distance para correção lateral
  double reverse_speed{0.05};      // m/s de recuo quando demasiado perto
};

struct Velocity
{
  double linear{0.0};
  double angular{0.0};
};

enum class SafetyState { CLEAR, SLOW, BLOCKED };

std::string toString(SafetyState state);

/// Calcula as distâncias mínimas por sector. Leituras inválidas (NaN, < range_min)
/// são ignoradas; +inf é tratado como range_max. Sectores sem leituras = range_max.
ScanSectors computeSectors(
  const std::vector<float> & ranges, double angle_min, double angle_increment,
  double range_min, double range_max, double front_half_angle, double side_angle);

class AvoidanceFilter
{
public:
  AvoidanceFilter() = default;
  explicit AvoidanceFilter(const AvoidanceParams & params);

  void setParams(const AvoidanceParams & params) {params_ = params;}
  const AvoidanceParams & params() const {return params_;}

  /// Aplica as regras de segurança ao comando desejado.
  Velocity filter(const Velocity & desired, const ScanSectors & sectors);

  /// Comportamento de exploração reativa ("seguir o espaço livre").
  Velocity explore(const ScanSectors & sectors, double speed) const;

  SafetyState state() const {return state_;}

private:
  AvoidanceParams params_{};
  SafetyState state_{SafetyState::CLEAR};
  bool blocked_{false};
  double turn_dir_{1.0};
};

}  // namespace cipri_control

#endif  // CIPRI_CONTROL__AVOIDANCE_HPP_
