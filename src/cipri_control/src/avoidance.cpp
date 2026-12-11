// CIPRI Autonomous Robotics - Implementação da lógica de desvio de obstáculos

#include "cipri_control/avoidance.hpp"

#include <algorithm>
#include <cmath>

#include "cipri_control/pid.hpp"

namespace cipri_control
{

std::string toString(SafetyState state)
{
  switch (state) {
    case SafetyState::CLEAR: return "CLEAR";
    case SafetyState::SLOW: return "SLOW";
    case SafetyState::BLOCKED: return "BLOCKED";
  }
  return "UNKNOWN";
}

ScanSectors computeSectors(
  const std::vector<float> & ranges, double angle_min, double angle_increment,
  double range_min, double range_max, double front_half_angle, double side_angle)
{
  ScanSectors s;
  s.front = s.front_left = s.front_right = s.left = s.right = range_max;

  for (std::size_t i = 0; i < ranges.size(); ++i) {
    double r = static_cast<double>(ranges[i]);
    if (std::isnan(r)) {
      continue;
    }
    if (std::isinf(r)) {
      if (r < 0.0) {
        continue;
      }
      r = range_max;
    }
    if (r < range_min) {
      continue;
    }
    r = std::min(r, range_max);

    const double angle = normalizeAngle(angle_min + static_cast<double>(i) * angle_increment);
    const double a = std::abs(angle);

    if (a <= front_half_angle) {
      s.front = std::min(s.front, r);
      if (angle >= 0.0) {
        s.front_left = std::min(s.front_left, r);
      } else {
        s.front_right = std::min(s.front_right, r);
      }
    } else if (a <= side_angle) {
      if (angle > 0.0) {
        s.left = std::min(s.left, r);
      } else {
        s.right = std::min(s.right, r);
      }
    }
  }
  return s;
}

AvoidanceFilter::AvoidanceFilter(const AvoidanceParams & params)
: params_(params)
{
}

Velocity AvoidanceFilter::filter(const Velocity & desired, const ScanSectors & s)
{
  Velocity cmd = desired;
  const auto & p = params_;

  // Positivo => há mais espaço à esquerda
  const double free_side = (s.left + s.front_left) - (s.right + s.front_right);
  const double side_sign = free_side >= 0.0 ? 1.0 : -1.0;

  const double stop_threshold = blocked_ ? p.stop_distance * p.release_factor : p.stop_distance;

  if (s.front < stop_threshold) {
    // ---------- BLOQUEADO: parar e rodar para o lado mais livre ----------
    if (!blocked_) {
      turn_dir_ = side_sign;   // memoriza a direção para não oscilar
      blocked_ = true;
    }
    cmd.linear = (s.front < 0.6 * p.stop_distance) ? -p.reverse_speed : 0.0;
    cmd.angular = turn_dir_ * 0.8 * p.max_angular;
    state_ = SafetyState::BLOCKED;
  } else {
    blocked_ = false;
    state_ = SafetyState::CLEAR;

    if (s.front < p.slow_distance) {
      // ---------- ABRANDAR: escala linear + repulsão angular ----------
      const double scale = std::clamp(
        (s.front - p.stop_distance) / (p.slow_distance - p.stop_distance), 0.0, 1.0);
      if (cmd.linear > 0.0) {
        cmd.linear *= scale;
      }
      cmd.angular += p.avoid_gain * (1.0 - scale) * side_sign;
      state_ = SafetyState::SLOW;
    }

    // ---------- Correção lateral (paredes muito próximas) ----------
    const double side_margin = p.side_margin_factor * p.stop_distance;
    if (s.left < side_margin) {
      cmd.angular -= 0.3;
    }
    if (s.right < side_margin) {
      cmd.angular += 0.3;
    }
  }

  cmd.linear = std::clamp(cmd.linear, -p.max_linear, p.max_linear);
  cmd.angular = std::clamp(cmd.angular, -p.max_angular, p.max_angular);
  return cmd;
}

Velocity AvoidanceFilter::explore(const ScanSectors & s, double speed) const
{
  Velocity cmd;
  cmd.linear = std::min(speed, params_.max_linear);
  // Roda para o lado com mais espaço livre (diferença entre sectores laterais)
  const double balance = (s.left + 0.5 * s.front_left) - (s.right + 0.5 * s.front_right);
  cmd.angular = std::clamp(0.5 * balance, -0.6, 0.6);
  return cmd;
}

}  // namespace cipri_control
