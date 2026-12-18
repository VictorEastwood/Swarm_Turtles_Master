#pragma once

#include <Eigen/Core>

#include <optional>
#include <vector>

namespace online_localization::planar
{
struct Se2
{
  Eigen::Vector2d position{0.0, 0.0};
  double yaw{0.0};
};

struct RangeSample
{
  Eigen::Vector2d a, b;
  double distance;
};

struct PairFit
{
  Se2 b_to_a;
  double rmse_m;
  double observability_ratio;
  bool ambiguous{false};
};

enum class PairFitMethod {least_squares, robust_least_squares, huber, huber_fast};

std::optional<PairFit> fit_pair(const std::vector<RangeSample> & samples, PairFitMethod method);
}  // namespace online_localization::planar
