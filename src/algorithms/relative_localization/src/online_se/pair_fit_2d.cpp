#include "pair_fit_2d.hpp"
#include "online_se.hpp"

#include <Eigen/Geometry>
#include <Eigen/SVD>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>

namespace online_localization::planar
{
namespace
{
namespace basic_least_squares
{
inline constexpr int min_samples = 20;

struct Point
{
  double x, y;
};

struct Sample
{
  Point a, b;
  double distance;
};

struct Fit
{
  double yaw;
  Point translation;
  double rmse_m;
};

inline Point rotate(const Point & p, double c, double s)
{
  return {c * p.x - s * p.y, s * p.x + c * p.y};
}

inline std::optional<Point> solve_translation(
  const std::vector<Sample> & samples, double c, double s)
{
  const auto & first = samples.front();
  const auto first_b = rotate(first.b, c, s);
  const Point base{first.a.x - first_b.x, first.a.y - first_b.y};
  double xx = 0.0, xy = 0.0, yy = 0.0, xb = 0.0, yb = 0.0;
  for (std::size_t i = 1; i < samples.size(); ++i) {
    const auto & sample = samples[i];
    const auto b = rotate(sample.b, c, s);
    const Point current{sample.a.x - b.x, sample.a.y - b.y};
    const Point row{current.x - base.x, current.y - base.y};
    const double target = 0.5 * (
      (current.x * current.x + current.y * current.y) - (base.x * base.x + base.y * base.y) -
      (sample.distance * sample.distance - first.distance * first.distance));
    xx += row.x * row.x;
    xy += row.x * row.y;
    yy += row.y * row.y;
    xb += row.x * target;
    yb += row.y * target;
  }
  const double determinant = xx * yy - xy * xy;
  if (std::abs(determinant) < 1e-8) {return std::nullopt;}
  const Point translation{(yy * xb - xy * yb) / determinant, (xx * yb - xy * xb) / determinant};
  if (!std::isfinite(translation.x) || !std::isfinite(translation.y)) {return std::nullopt;}
  return translation;
}

inline double pair_cost(
  const std::vector<Sample> & samples, const Point & translation, double c, double s,
  bool robust = false)
{
  double total = 0.0;
  for (const auto & sample : samples) {
    const auto b = rotate(sample.b, c, s);
    const double residual = std::hypot(
      sample.a.x - (b.x + translation.x), sample.a.y - (b.y + translation.y)) - sample.distance;
    const double squared = residual * residual;
    total += robust && squared > 0.25 ? std::abs(residual) - 0.25 : squared;
  }
  return total / samples.size();
}

inline std::optional<Fit> estimate(const std::vector<Sample> & samples, bool robust = false)
{
  if (samples.size() < min_samples) {return std::nullopt;}
  constexpr double pi = 3.14159265358979323846;
  const int grid = robust ? 720 : 360;
  double best_cost = std::numeric_limits<double>::infinity();
  Fit best{};
  const auto try_angle = [&](double angle) {
      const double c = std::cos(angle), s = std::sin(angle);
      const auto translation = solve_translation(samples, c, s);
      if (!translation) {return false;}
      const double cost = pair_cost(samples, *translation, c, s, robust);
      if (!(cost < best_cost)) {return false;}
      best_cost = cost;
      best.yaw = angle;
      best.translation = *translation;
      return true;
    };
  for (int step = 0; step < grid; ++step) {
    try_angle(-pi + 2.0 * pi * step / grid);
  }
  if (!std::isfinite(best_cost)) {return std::nullopt;}
  double step_size = 2.0 * pi / grid;
  for (int iteration = 0; iteration < 18; ++iteration) {
    bool improved = false;
    for (const double direction : {-1.0, 1.0}) {
      if (try_angle(best.yaw + direction * step_size)) {improved = true;}
    }
    if (!improved) {step_size *= 0.5;}
  }
  best.rmse_m = std::sqrt(
    pair_cost(
      samples, best.translation, std::cos(best.yaw), std::sin(best.yaw)));
  return best;
}
}  // namespace basic_least_squares

namespace huber_least_squares
{
// Adapted from Graudelate-Workspace's vio_joint_localization pair solver (d19f3bf).
using basic_least_squares::Fit;
using basic_least_squares::Point;
using basic_least_squares::Sample;
using basic_least_squares::min_samples;
using basic_least_squares::pair_cost;
using basic_least_squares::rotate;

struct Result
{
  Fit fit;
  bool ambiguous;
};

inline double robust_pair_rmse(
  const std::vector<Sample> & samples, const Point & translation, double c, double s,
  double delta = huber_delta_m)
{
  double total = 0.0;
  for (const auto & sample : samples) {
    const auto b = rotate(sample.b, c, s);
    const double residual = std::hypot(
      sample.a.x - (b.x + translation.x), sample.a.y - (b.y + translation.y)) - sample.distance;
    total += 2.0 * huber_loss(residual, delta);
  }
  const double mean = total / samples.size();
  return std::isfinite(mean) && mean >= 0.0 ? std::sqrt(mean) :
         std::numeric_limits<double>::infinity();
}

inline bool solve_spd_3x3(const double h[3][3], const double g[3], double step[3])
{
  // Cholesky L * D * L^T for 3x3 symmetric positive definite matrix.
  const double d0 = h[0][0];
  if (!(d0 > 1e-15)) {return false;}
  const double l10 = h[1][0] / d0;
  const double l20 = h[2][0] / d0;
  const double d1 = h[1][1] - l10 * l10 * d0;
  if (!(d1 > 1e-15)) {return false;}
  const double l21 = (h[2][1] - l20 * l10 * d0) / d1;
  const double d2 = h[2][2] - l20 * l20 * d0 - l21 * l21 * d1;
  if (!(d2 > 1e-15)) {return false;}

  const double y0 = -g[0];
  const double y1 = -g[1] - l10 * y0;
  const double y2 = -g[2] - l20 * y0 - l21 * y1;

  step[2] = y2 / d2;
  step[1] = y1 / d1 - l21 * step[2];
  step[0] = y0 / d0 - l10 * step[1] - l20 * step[2];
  return std::isfinite(step[0]) && std::isfinite(step[1]) && std::isfinite(step[2]);
}

inline std::optional<Point> solve_centered_translation(
  const std::vector<Sample> & samples, double c, double s)
{
  Point mean{0.0, 0.0};
  for (const auto & sample : samples) {
    const auto b = rotate(sample.b, c, s);
    mean.x += sample.a.x - b.x;
    mean.y += sample.a.y - b.y;
  }
  mean.x /= samples.size();
  mean.y /= samples.size();

  // Center the squared-range equations to eliminate the common offset.
  // A single distance measurement no longer anchors every row.
  double xx = 0.0, xy = 0.0, yy = 0.0, xb = 0.0, yb = 0.0;
  for (const auto & sample : samples) {
    const auto b = rotate(sample.b, c, s);
    const Point row{sample.a.x - b.x - mean.x, sample.a.y - b.y - mean.y};
    const double target = 0.5 * (row.x * row.x + row.y * row.y -
      sample.distance * sample.distance);
    xx += row.x * row.x;
    xy += row.x * row.y;
    yy += row.y * row.y;
    xb += row.x * target;
    yb += row.y * target;
  }
  const double determinant = xx * yy - xy * xy;
  if (std::abs(determinant) < 1e-8) {return std::nullopt;}
  const Point translation{
    mean.x + (yy * xb - xy * yb) / determinant,
    mean.y + (xx * yb - xy * xb) / determinant};
  if (!std::isfinite(translation.x) || !std::isfinite(translation.y)) {return std::nullopt;}
  return translation;
}

namespace detail
{
// Centered rows and squared-range targets are linear in (1, cos(yaw), sin(yaw)).
// Their products in the translation normal equations are quadratic in that basis.
class TranslationMoments
{
public:
  explicit TranslationMoments(const std::vector<Sample> & samples)
  {
    for (const auto & sample : samples) {
      mean_a_.x += sample.a.x;
      mean_a_.y += sample.a.y;
      mean_b_.x += sample.b.x;
      mean_b_.y += sample.b.y;
    }
    const double count = static_cast<double>(samples.size());
    mean_a_.x /= count;
    mean_a_.y /= count;
    mean_b_.x /= count;
    mean_b_.y /= count;
    for (const auto & sample : samples) {
      const double ax = sample.a.x - mean_a_.x;
      const double ay = sample.a.y - mean_a_.y;
      const double bx = sample.b.x - mean_b_.x;
      const double by = sample.b.y - mean_b_.y;
      const Linear x{ax, -bx, by};
      const Linear y{ay, -by, -bx};
      const Linear target{
        0.5 * (ax * ax + ay * ay + bx * bx + by * by -
        sample.distance * sample.distance),
        -ax * bx - ay * by,
        ax * by - ay * bx
      };
      add_product(xx_, x, x);
      add_product(xy_, x, y);
      add_product(yy_, y, y);
      add_product(xb_, x, target);
      add_product(yb_, y, target);
    }
  }

  std::optional<Point> solve(double c, double s) const
  {
    const Quadratic basis{1., c, s, c * c, c * s, s * s};
    const double xx = dot(xx_, basis);
    const double xy = dot(xy_, basis);
    const double yy = dot(yy_, basis);
    const double xb = dot(xb_, basis);
    const double yb = dot(yb_, basis);
    const double determinant = xx * yy - xy * xy;
    const double trace = xx + yy;
    const double uncancelled_trace = xx_[0] + yy_[0] + xx_[3] + yy_[3];
    // Recompute from samples when the tracks nearly cancel or the normal matrix is ill-conditioned.
    if (!(trace > 1e-5 * uncancelled_trace) ||
      !(determinant > std::max(1e-6, trace * trace * 1e-6)))
    {
      return std::nullopt;
    }
    const auto mean_b = rotate(mean_b_, c, s);
    const Point translation{
      mean_a_.x - mean_b.x + (yy * xb - xy * yb) / determinant,
      mean_a_.y - mean_b.y + (xx * yb - xy * xb) / determinant
    };
    if (!std::isfinite(translation.x) || !std::isfinite(translation.y)) {
      return std::nullopt;
    }
    return translation;
  }

private:
  using Linear = std::array<double, 3>;
  using Quadratic = std::array<double, 6>;

  static void add_product(Quadratic & result, const Linear & x, const Linear & y)
  {
    // Coefficient order is 1, cos, sin, cos², cos·sin, sin².
    result[0] += x[0] * y[0];
    result[1] += x[0] * y[1] + x[1] * y[0];
    result[2] += x[0] * y[2] + x[2] * y[0];
    result[3] += x[1] * y[1];
    result[4] += x[1] * y[2] + x[2] * y[1];
    result[5] += x[2] * y[2];
  }

  static double dot(const Quadratic & coefficients, const Quadratic & basis)
  {
    return coefficients[0] + coefficients[1] * basis[1] + coefficients[2] * basis[2] +
           coefficients[3] * basis[3] + coefficients[4] * basis[4] + coefficients[5] * basis[5];
  }

  Point mean_a_{};
  Point mean_b_{};
  Quadratic xx_{}, xy_{}, yy_{}, xb_{}, yb_{};
};

inline double coarse_distance(double x, double y)
{
  const double square = x * x + y * y;
  return square > 1e-200 && square < 1e200 ? std::sqrt(square) : std::hypot(x, y);
}

inline Fit evaluate_coarse_grid(
  const std::vector<Sample> & samples, const TranslationMoments & moments, double angle)
{
  const double c = std::cos(angle), s = std::sin(angle);
  auto translation = moments.solve(c, s);
  if (!translation) {translation = solve_centered_translation(samples, c, s);}
  if (!translation) {return {angle, {}, std::numeric_limits<double>::infinity()};}
  double total = 0.0;
  for (const auto & sample : samples) {
    const auto b = rotate(sample.b, c, s);
    const double residual = coarse_distance(
      sample.a.x - (b.x + translation->x), sample.a.y - (b.y + translation->y)) - sample.distance;
    total += residual * residual;
  }
  const double cost = total / samples.size();
  return {angle, *translation,
    std::isfinite(cost) ? std::sqrt(cost) : std::numeric_limits<double>::infinity()};
}

template<bool FastCoarse>
inline std::optional<Result> estimate_impl(const std::vector<Sample> & samples)
{
  if (samples.size() < min_samples) {return std::nullopt;}
  constexpr double pi = 3.14159265358979323846;
  constexpr std::size_t grid = 360;
  constexpr double grid_step = 2.0 * pi / grid;
  constexpr double min_distinct_yaw = 5.0 * pi / 180.0;
  constexpr double min_distinct_position_m = 0.10;
  constexpr double equivalent_rmse_m = 0.001;
  const auto evaluate = [&](double angle) -> Fit {
      const double c = std::cos(angle), s = std::sin(angle);
      const auto translation = solve_centered_translation(samples, c, s);
      if (!translation) {
        return {angle, {}, std::numeric_limits<double>::infinity()};
      }
      const double cost = pair_cost(samples, *translation, c, s);
      return {angle, *translation,
      std::isfinite(cost) ? std::sqrt(cost) : std::numeric_limits<double>::infinity()};
    };
  const auto refine = [&](Fit fit) {
      double step = grid_step;
      for (int iteration = 0; iteration < 18; ++iteration) {
        bool improved = false;
        for (const double direction : {-1.0, 1.0}) {
          const auto candidate = evaluate(fit.yaw + direction * step);
          if (candidate.rmse_m < fit.rmse_m) {
            fit = candidate;
            improved = true;
          }
        }
        if (!improved) {step *= 0.5;}
      }
      // Refine (tx, ty, yaw) jointly against geometric range residuals with a Huber loss.
      double tx = fit.translation.x;
      double ty = fit.translation.y;
      double yaw = fit.yaw;
      double current_robust = robust_pair_rmse(samples, {tx, ty}, std::cos(yaw), std::sin(yaw));
      double lambda = 1e-3;
      for (int iteration = 0; iteration < 15; ++iteration) {
        const double c = std::cos(yaw), s = std::sin(yaw);
        double h[3][3] = {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
        double g[3] = {0.0, 0.0, 0.0};
        for (const auto & sample : samples) {
          const auto b = rotate(sample.b, c, s);
          const double dx = sample.a.x - b.x - tx;
          const double dy = sample.a.y - b.y - ty;
          const double dist = std::hypot(dx, dy);
          if (dist < 1e-9) {continue;}
          const double residual = dist - sample.distance;
          const double w = huber_weight(residual);
          const double j[3] = {
            -dx / dist,
            -dy / dist,
            (dx * b.y - dy * b.x) / dist
          };
          for (int r = 0; r < 3; ++r) {
            g[r] += w * j[r] * residual;
            for (int col = 0; col < 3; ++col) {
              h[r][col] += w * j[r] * j[col];
            }
          }
        }
        double h_damped[3][3];
        for (int r = 0; r < 3; ++r) {
          for (int col = 0; col < 3; ++col) {
            h_damped[r][col] = h[r][col];
          }
          h_damped[r][r] += lambda * std::max(h[r][r], 1.0);
        }
        double delta[3] = {0.0, 0.0, 0.0};
        if (!solve_spd_3x3(h_damped, g, delta)) {
          lambda = std::min(lambda * 5.0, 1e6);
          continue;
        }
        const double next_tx = tx + delta[0];
        const double next_ty = ty + delta[1];
        const double next_yaw = yaw + delta[2];
        const double next_robust = robust_pair_rmse(
          samples, {next_tx, next_ty}, std::cos(next_yaw), std::sin(next_yaw));
        if (next_robust < current_robust) {
          tx = next_tx;
          ty = next_ty;
          yaw = next_yaw;
          current_robust = next_robust;
          lambda = std::max(lambda / 3.0, 1e-7);
          if (std::hypot(delta[0], delta[1]) < 1e-7 && std::abs(delta[2]) < 1e-7) {break;}
        } else {
          lambda = std::min(lambda * 5.0, 1e6);
        }
      }
      const double c = std::cos(yaw), s = std::sin(yaw);
      const double geom_cost = pair_cost(samples, {tx, ty}, c, s);
      const double geom_rmse = std::isfinite(geom_cost) ?
        std::sqrt(geom_cost) : std::numeric_limits<double>::infinity();
      return std::pair<Fit, double>{{yaw, {tx, ty}, geom_rmse}, current_robust};
    };
  std::array<Fit, grid> candidates{};
  std::optional<TranslationMoments> moments;
  if constexpr (FastCoarse) {moments.emplace(samples);}
  for (std::size_t i = 0; i < grid; ++i) {
    const double angle = -pi + grid_step * i;
    if constexpr (FastCoarse) {
      candidates[i] = evaluate_coarse_grid(samples, *moments, angle);
    } else {
      candidates[i] = evaluate(angle);
    }
  }
  std::vector<std::pair<Fit, double>> minima;
  // A local Jacobian can be full rank on both branches of a mirror solution.
  for (std::size_t i = 0; i < grid; ++i) {
    auto candidate = candidates[i];
    const auto & left = candidates[(i + grid - 1) % grid];
    const auto & right = candidates[(i + 1) % grid];
    double before = left.rmse_m;
    double after = right.rmse_m;
    if constexpr (FastCoarse) {
      // Recheck near ties before deciding which grid points are local minima.
      const double threshold = 2e-10 * std::max(1., candidate.rmse_m);
      if (std::isfinite(candidate.rmse_m) &&
        (std::abs(candidate.rmse_m - before) <= threshold ||
        std::abs(candidate.rmse_m - after) <= threshold))
      {
        candidate = evaluate(candidate.yaw);
        before = evaluate(left.yaw).rmse_m;
        after = evaluate(right.yaw).rmse_m;
      }
    }
    if (std::isfinite(candidate.rmse_m) && candidate.rmse_m <= before &&
      candidate.rmse_m <= after)
    {
      if constexpr (FastCoarse) {
        // Rebuild the seed exactly so every refinement step uses the original arithmetic.
        candidate = evaluate(candidate.yaw);
        if (!std::isfinite(candidate.rmse_m)) {continue;}
      }
      minima.push_back(refine(candidate));
    }
  }
  if (minima.empty()) {return std::nullopt;}
  const auto & best_entry = *std::min_element(
    minima.begin(), minima.end(),
    [](const auto & a, const auto & b) {return a.second < b.second;});
  const auto & best = best_entry.first;
  const double best_robust = best_entry.second;
  const double best_c = std::cos(best.yaw), best_s = std::sin(best.yaw);
  const bool ambiguous = std::any_of(
    minima.begin(), minima.end(), [&](const auto & entry) {
      const auto & alternative = entry.first;
      if (entry.second > best_robust + equivalent_rmse_m) {return false;}
      const double separation = std::abs(std::remainder(alternative.yaw - best.yaw, 2.0 * pi));
      if (separation >= min_distinct_yaw) {return true;}
      const double c = std::cos(alternative.yaw), s = std::sin(alternative.yaw);
      // A small yaw separation can still place the observed path on opposite sides.
      return std::any_of(
        samples.begin(), samples.end(), [&](const Sample & sample) {
          const auto a = rotate(sample.b, best_c, best_s);
          const auto b = rotate(sample.b, c, s);
          return std::hypot(
            a.x + best.translation.x - b.x - alternative.translation.x,
            a.y + best.translation.y - b.y - alternative.translation.y) >= min_distinct_position_m;
        });
    });
  return Result{best, ambiguous};
}
}  // namespace detail

inline std::optional<Result> estimate(const std::vector<Sample> & samples)
{
  return detail::estimate_impl<false>(samples);
}

inline std::optional<Result> estimate_fast(const std::vector<Sample> & samples)
{
  constexpr double fast_extent_m = 1e4;
  const bool outside_fast_extent = std::any_of(
    samples.begin(), samples.end(),
    [](const Sample & sample) {
      return std::max(
        {std::abs(sample.a.x), std::abs(sample.a.y),
          std::abs(sample.b.x), std::abs(sample.b.y), sample.distance}) > fast_extent_m;
    });
  // Large odometry origins can lose precision when subtracting separately accumulated means.
  if (outside_fast_extent) {return huber_least_squares::estimate(samples);}
  return detail::estimate_impl<true>(samples);
}
}  // namespace huber_least_squares

double observability_ratio(const std::vector<RangeSample> & samples, const Se2 & fit)
{
  const Eigen::Rotation2Dd rotation(fit.yaw);
  Eigen::MatrixXd jacobian = Eigen::MatrixXd::Zero(samples.size(), 3);
  for (std::size_t i = 0; i < samples.size(); ++i) {
    const Eigen::Vector2d rotated = rotation * samples[i].b;
    const Eigen::Vector2d delta = samples[i].a - rotated - fit.position;
    const double distance = delta.norm();
    if (distance > 1e-12) {
      jacobian(i, 0) = -delta.x() / distance;
      jacobian(i, 1) = -delta.y() / distance;
      jacobian(i, 2) = (delta.x() * rotated.y() - delta.y() * rotated.x()) / distance;
    }
  }
  if (!jacobian.allFinite()) {return 0.0;}
  const Eigen::VectorXd singular = jacobian.jacobiSvd().singularValues();
  return singular[0] > 0 ? singular[2] / singular[0] : 0.0;
}
}  // namespace

std::optional<PairFit> fit_pair(const std::vector<RangeSample> & samples, PairFitMethod method)
{
  std::vector<basic_least_squares::Sample> input;
  input.reserve(samples.size());
  for (const auto & sample : samples) {
    if (!sample.a.allFinite() || !sample.b.allFinite() ||
      !std::isfinite(sample.distance) || sample.distance <= 0.0)
    {
      return std::nullopt;
    }
    input.push_back({{sample.a.x(), sample.a.y()}, {sample.b.x(), sample.b.y()}, sample.distance});
  }
  std::optional<basic_least_squares::Fit> fit;
  bool ambiguous = false;
  if (method == PairFitMethod::huber || method == PairFitMethod::huber_fast) {
    const auto result = method == PairFitMethod::huber_fast ?
      huber_least_squares::estimate_fast(input) : huber_least_squares::estimate(input);
    if (result) {
      fit = result->fit;
      ambiguous = result->ambiguous;
    }
  } else {
    fit = basic_least_squares::estimate(input, method == PairFitMethod::robust_least_squares);
  }
  if (!fit) {return std::nullopt;}
  const Se2 pose{{fit->translation.x, fit->translation.y}, wrap_angle(fit->yaw)};
  return PairFit{pose, fit->rmse_m, observability_ratio(samples, pose), ambiguous};
}
}  // namespace online_localization::planar
