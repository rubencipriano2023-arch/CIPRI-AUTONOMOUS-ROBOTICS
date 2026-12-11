// Interface C mínima para usar a biblioteca C++ do cipri_control (PID e filtro de segurança)
// a partir de Python (ctypes) no gerador da demonstração 2D. Não depende do ROS.
//
// Compilação (feita automaticamente pelo sim2d_demo.py):
//   g++ -std=c++17 -O2 -shared -fPIC -I../../src/cipri_control/include \
//       cipri_core_c.cpp ../../src/cipri_control/src/pid.cpp ../../src/cipri_control/src/avoidance.cpp \
//       -o libcipri_core.so

#include <vector>

#include "cipri_control/avoidance.hpp"
#include "cipri_control/pid.hpp"

using cipri_control::AvoidanceFilter;
using cipri_control::AvoidanceParams;
using cipri_control::PID;
using cipri_control::PidGains;

extern "C" {

void * pid_new(
  double kp, double ki, double kd, double out_min, double out_max,
  double integral_limit, double derivative_filter)
{
  PidGains g;
  g.kp = kp;
  g.ki = ki;
  g.kd = kd;
  g.output_min = out_min;
  g.output_max = out_max;
  g.integral_limit = integral_limit;
  g.derivative_filter = derivative_filter;
  return new PID(g);
}

double pid_compute(void * pid, double error, double dt)
{
  return static_cast<PID *>(pid)->compute(error, dt);
}

void pid_reset(void * pid)
{
  static_cast<PID *>(pid)->reset();
}

void pid_free(void * pid)
{
  delete static_cast<PID *>(pid);
}

void * avoid_new(double stop_distance, double slow_distance, double max_linear, double max_angular)
{
  AvoidanceParams p;
  p.stop_distance = stop_distance;
  p.slow_distance = slow_distance;
  p.max_linear = max_linear;
  p.max_angular = max_angular;
  return new AvoidanceFilter(p);
}

// state: 0 = CLEAR, 1 = SLOW, 2 = BLOCKED
void avoid_filter(
  void * filter, const float * ranges, int n, double angle_min, double angle_increment,
  double range_min, double range_max, double v, double w,
  double * out_v, double * out_w, int * state)
{
  auto * f = static_cast<AvoidanceFilter *>(filter);
  std::vector<float> r(ranges, ranges + n);
  const auto sectors = cipri_control::computeSectors(
    r, angle_min, angle_increment, range_min, range_max,
    f->params().front_half_angle, f->params().side_angle);
  const auto out = f->filter(cipri_control::Velocity{v, w}, sectors);
  *out_v = out.linear;
  *out_w = out.angular;
  *state = static_cast<int>(f->state());
}

void avoid_free(void * filter)
{
  delete static_cast<AvoidanceFilter *>(filter);
}

}  // extern "C"
