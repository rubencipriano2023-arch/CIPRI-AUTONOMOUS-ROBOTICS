// Testes unitários da lógica de desvio de obstáculos (gtest)

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "cipri_control/avoidance.hpp"

using cipri_control::AvoidanceFilter;
using cipri_control::AvoidanceParams;
using cipri_control::SafetyState;
using cipri_control::ScanSectors;
using cipri_control::Velocity;
using cipri_control::computeSectors;

namespace
{
// Varrimento de 360 amostras (1 grau) com todas as leituras = value
std::vector<float> uniformScan(float value)
{
  return std::vector<float>(360, value);
}

constexpr double kAngleMin = -M_PI;
constexpr double kInc = 2.0 * M_PI / 360.0;

ScanSectors sectorsOf(const std::vector<float> & r)
{
  return computeSectors(r, kAngleMin, kInc, 0.12, 12.0, 0.45, 1.5);
}

// Índice do raio mais próximo de um dado ângulo
std::size_t indexOf(double angle)
{
  return static_cast<std::size_t>(std::lround((angle - kAngleMin) / kInc)) % 360;
}
}  // namespace

TEST(AvoidanceTest, InfinityIsTreatedAsMaxRange)
{
  auto r = uniformScan(std::numeric_limits<float>::infinity());
  const auto s = sectorsOf(r);
  EXPECT_DOUBLE_EQ(s.front, 12.0);
  EXPECT_DOUBLE_EQ(s.left, 12.0);
}

TEST(AvoidanceTest, NanAndTooCloseAreIgnored)
{
  auto r = uniformScan(5.0f);
  r[indexOf(0.0)] = std::numeric_limits<float>::quiet_NaN();
  r[indexOf(0.1)] = 0.05f;  // abaixo de range_min
  const auto s = sectorsOf(r);
  EXPECT_NEAR(s.front, 5.0, 1e-6);
}

TEST(AvoidanceTest, SectorsDetectCorrectSide)
{
  auto r = uniformScan(5.0f);
  r[indexOf(1.0)] = 0.7f;    // à esquerda
  r[indexOf(-0.2)] = 1.5f;   // frente-direita
  const auto s = sectorsOf(r);
  EXPECT_NEAR(s.left, 0.7, 1e-6);
  EXPECT_NEAR(s.right, 5.0, 1e-6);
  EXPECT_NEAR(s.front, 1.5, 1e-6);
  EXPECT_NEAR(s.front_right, 1.5, 1e-6);
  EXPECT_NEAR(s.front_left, 5.0, 1e-6);
}

TEST(AvoidanceTest, ClearPassesCommand)
{
  AvoidanceFilter f{AvoidanceParams{}};
  const auto out = f.filter(Velocity{0.3, 0.1}, sectorsOf(uniformScan(5.0f)));
  EXPECT_EQ(f.state(), SafetyState::CLEAR);
  EXPECT_DOUBLE_EQ(out.linear, 0.3);
  EXPECT_DOUBLE_EQ(out.angular, 0.1);
}

TEST(AvoidanceTest, SlowsDownNearObstacle)
{
  AvoidanceFilter f{AvoidanceParams{}};
  auto r = uniformScan(5.0f);
  r[indexOf(0.0)] = 0.65f;   // entre stop (0.40) e slow (0.90)
  const auto out = f.filter(Velocity{0.3, 0.0}, sectorsOf(r));
  EXPECT_EQ(f.state(), SafetyState::SLOW);
  EXPECT_GT(out.linear, 0.0);
  EXPECT_LT(out.linear, 0.3);
  EXPECT_NE(out.angular, 0.0);
}

TEST(AvoidanceTest, BlocksAndTurnsTowardFreeSide)
{
  AvoidanceFilter f{AvoidanceParams{}};
  auto r = uniformScan(5.0f);
  r[indexOf(0.0)] = 0.30f;    // obstáculo à frente
  for (double a = -1.5; a < -0.5; a += kInc) {
    r[indexOf(a)] = 0.8f;     // direita mais ocupada
  }
  r[indexOf(-0.3)] = 0.6f;    // frente-direita também ocupada
  const auto out = f.filter(Velocity{0.3, 0.0}, sectorsOf(r));
  EXPECT_EQ(f.state(), SafetyState::BLOCKED);
  EXPECT_LE(out.linear, 0.0);
  EXPECT_GT(out.angular, 0.0);   // roda para a esquerda (mais livre)
}

TEST(AvoidanceTest, HysteresisKeepsBlocked)
{
  AvoidanceFilter f{AvoidanceParams{}};
  auto r = uniformScan(5.0f);
  r[indexOf(0.0)] = 0.30f;
  f.filter(Velocity{0.3, 0.0}, sectorsOf(r));
  ASSERT_EQ(f.state(), SafetyState::BLOCKED);
  r[indexOf(0.0)] = 0.45f;   // > stop (0.40) mas < stop*1.25 (0.50)
  f.filter(Velocity{0.3, 0.0}, sectorsOf(r));
  EXPECT_EQ(f.state(), SafetyState::BLOCKED);
  r[indexOf(0.0)] = 0.60f;
  f.filter(Velocity{0.3, 0.0}, sectorsOf(r));
  EXPECT_NE(f.state(), SafetyState::BLOCKED);
}

TEST(AvoidanceTest, OutputIsClamped)
{
  AvoidanceFilter f{AvoidanceParams{}};
  const auto out = f.filter(Velocity{5.0, -9.0}, sectorsOf(uniformScan(5.0f)));
  EXPECT_DOUBLE_EQ(out.linear, 0.35);
  EXPECT_DOUBLE_EQ(out.angular, -1.2);
}
