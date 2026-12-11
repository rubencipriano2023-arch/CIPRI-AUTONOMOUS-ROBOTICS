// CIPRI Autonomous Robotics - Implementação do controlador PID

#include "cipri_control/pid.hpp"

#include <algorithm>
#include <cmath>

namespace cipri_control
{

PID::PID(const PidGains & gains)
: gains_(gains)
{
}

void PID::setGains(const PidGains & gains)
{
  gains_ = gains;
}

const PidGains & PID::gains() const
{
  return gains_;
}

void PID::reset()
{
  integral_ = 0.0;
  prev_error_ = 0.0;
  prev_derivative_ = 0.0;
  has_prev_ = false;
}

double PID::compute(double error, double dt)
{
  if (!std::isfinite(error)) {
    return 0.0;
  }

  // Sem passo de tempo válido só é possível aplicar o termo proporcional
  if (!std::isfinite(dt) || dt <= 0.0) {
    return std::clamp(gains_.kp * error, gains_.output_min, gains_.output_max);
  }

  // Termo derivativo (sobre o erro) com filtro passa-baixo de 1ª ordem
  double derivative = 0.0;
  if (has_prev_) {
    const double raw = (error - prev_error_) / dt;
    const double alpha = std::clamp(gains_.derivative_filter, 0.0, 0.99);
    derivative = alpha * prev_derivative_ + (1.0 - alpha) * raw;
  }

  // Integral candidato (limitado)
  const double candidate_integral = std::clamp(
    integral_ + error * dt, -gains_.integral_limit, gains_.integral_limit);

  const double unsaturated =
    gains_.kp * error + gains_.ki * candidate_integral + gains_.kd * derivative;
  const double output = std::clamp(unsaturated, gains_.output_min, gains_.output_max);

  // Anti-windup por integração condicional:
  // só aceita o novo integral se não houver saturação, ou se o erro
  // estiver a empurrar a saída para fora da zona saturada.
  const bool saturated_high = unsaturated > gains_.output_max;
  const bool saturated_low = unsaturated < gains_.output_min;
  if ((!saturated_high && !saturated_low) ||
    (saturated_high && error < 0.0) ||
    (saturated_low && error > 0.0))
  {
    integral_ = candidate_integral;
  }

  prev_error_ = error;
  prev_derivative_ = derivative;
  has_prev_ = true;
  return output;
}

double normalizeAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

}  // namespace cipri_control
