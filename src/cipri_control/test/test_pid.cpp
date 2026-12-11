// Testes unitários do controlador PID (gtest)

#include <gtest/gtest.h>

#include <cmath>

#include "cipri_control/pid.hpp"

using cipri_control::PID;
using cipri_control::PidGains;
using cipri_control::normalizeAngle;

TEST(PidTest, ProportionalOnly)
{
  PidGains g;
  g.kp = 2.0;
  PID pid(g);
  EXPECT_DOUBLE_EQ(pid.compute(1.5, 0.1), 3.0);
  EXPECT_DOUBLE_EQ(pid.compute(-0.5, 0.1), -1.0);
}

TEST(PidTest, IntegralAccumulates)
{
  PidGains g;
  g.ki = 1.0;
  PID pid(g);
  double out = 0.0;
  for (int i = 0; i < 10; ++i) {
    out = pid.compute(1.0, 0.1);
  }
  EXPECT_NEAR(out, 1.0, 1e-9);
  EXPECT_NEAR(pid.integral(), 1.0, 1e-9);
}

TEST(PidTest, DerivativeTerm)
{
  PidGains g;
  g.kd = 1.0;
  PID pid(g);
  EXPECT_DOUBLE_EQ(pid.compute(0.0, 0.5), 0.0);   // primeira amostra: derivada = 0
  EXPECT_DOUBLE_EQ(pid.compute(1.0, 0.5), 2.0);   // (1 - 0) / 0.5
}

TEST(PidTest, OutputSaturation)
{
  PidGains g;
  g.kp = 10.0;
  g.output_min = -1.0;
  g.output_max = 1.0;
  PID pid(g);
  EXPECT_DOUBLE_EQ(pid.compute(5.0, 0.1), 1.0);
  EXPECT_DOUBLE_EQ(pid.compute(-5.0, 0.1), -1.0);
}

TEST(PidTest, AntiWindupStopsIntegralGrowth)
{
  PidGains g;
  g.kp = 1.0;
  g.ki = 1.0;
  g.output_max = 1.0;
  g.output_min = -1.0;
  PID pid(g);
  for (int i = 0; i < 100; ++i) {
    pid.compute(5.0, 0.1);   // saturado durante 10 s
  }
  // Sem anti-windup o integral seria 50; com integração condicional fica pequeno
  EXPECT_LT(pid.integral(), 1.0);
}

TEST(PidTest, IntegralLimit)
{
  PidGains g;
  g.ki = 1.0;
  g.integral_limit = 0.3;
  PID pid(g);
  for (int i = 0; i < 100; ++i) {
    pid.compute(1.0, 0.1);
  }
  EXPECT_NEAR(pid.integral(), 0.3, 1e-9);
}

TEST(PidTest, ResetClearsState)
{
  PidGains g;
  g.ki = 1.0;
  g.kd = 1.0;
  PID pid(g);
  pid.compute(1.0, 0.1);
  pid.compute(2.0, 0.1);
  pid.reset();
  EXPECT_DOUBLE_EQ(pid.integral(), 0.0);
  EXPECT_DOUBLE_EQ(pid.lastError(), 0.0);
}

TEST(PidTest, InvalidDtUsesProportionalOnly)
{
  PidGains g;
  g.kp = 1.0;
  g.ki = 100.0;
  g.kd = 100.0;
  PID pid(g);
  EXPECT_DOUBLE_EQ(pid.compute(0.5, 0.0), 0.5);
  EXPECT_DOUBLE_EQ(pid.compute(0.5, -1.0), 0.5);
}

TEST(PidTest, NormalizeAngle)
{
  EXPECT_NEAR(normalizeAngle(3.0 * M_PI / 2.0), -M_PI / 2.0, 1e-9);
  EXPECT_NEAR(normalizeAngle(-3.0 * M_PI / 2.0), M_PI / 2.0, 1e-9);
  EXPECT_NEAR(normalizeAngle(0.3), 0.3, 1e-9);
}

TEST(PidTest, ConvergesOnFirstOrderPlant)
{
  // Simula um sistema de 1ª ordem (x' = u) e verifica que o PID leva x ao setpoint
  PidGains g;
  g.kp = 2.0;
  g.ki = 0.5;
  g.kd = 0.05;
  g.output_min = -1.0;
  g.output_max = 1.0;
  PID pid(g);
  double x = 0.0;
  const double setpoint = 1.0;
  const double dt = 0.01;
  for (int i = 0; i < 1000; ++i) {
    const double u = pid.compute(setpoint - x, dt);
    x += u * dt;
  }
  EXPECT_NEAR(x, setpoint, 0.02);
}
