// CIPRI Autonomous Robotics - Controlador PID genérico
//
// Características:
//   * Termos proporcional, integral e derivativo
//   * Saturação da saída (output_min / output_max)
//   * Limite do integral e anti-windup por integração condicional
//   * Filtro passa-baixo opcional no termo derivativo
//
// Esta biblioteca não depende do ROS, o que permite testá-la isoladamente (ver test/test_pid.cpp).

#ifndef CIPRI_CONTROL__PID_HPP_
#define CIPRI_CONTROL__PID_HPP_

#include <limits>

namespace cipri_control
{

struct PidGains
{
  double kp{0.0};
  double ki{0.0};
  double kd{0.0};
  double output_min{-std::numeric_limits<double>::infinity()};
  double output_max{std::numeric_limits<double>::infinity()};
  double integral_limit{std::numeric_limits<double>::infinity()};
  // 0.0 = sem filtro; valores próximos de 1.0 = filtragem forte
  double derivative_filter{0.0};
};

class PID
{
public:
  PID() = default;
  explicit PID(const PidGains & gains);

  void setGains(const PidGains & gains);
  const PidGains & gains() const;

  /// Calcula a saída do controlador para um dado erro e passo de tempo (segundos).
  double compute(double error, double dt);

  /// Limpa o estado interno (integral, erro anterior, derivada filtrada).
  void reset();

  double integral() const {return integral_;}
  double lastError() const {return prev_error_;}

private:
  PidGains gains_{};
  double integral_{0.0};
  double prev_error_{0.0};
  double prev_derivative_{0.0};
  bool has_prev_{false};
};

/// Normaliza um ângulo para o intervalo [-pi, pi].
double normalizeAngle(double angle);

}  // namespace cipri_control

#endif  // CIPRI_CONTROL__PID_HPP_
