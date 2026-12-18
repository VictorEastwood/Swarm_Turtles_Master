#include "online_se.hpp"
#include "pair_fit_2d.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <set>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace online_localization
{
namespace
{
using planar::PairFitMethod;
using planar::Se2;
using PlanarSample = planar::RangeSample;

struct PlanarPairSamples
{
  Pair robots;
  std::size_t available;
  std::vector<PlanarSample> samples;
};

struct PairEdge
{
  int a, b;
  planar::PairFit fit;
};

Pose to_pose(const Se2 & pose)
{
  return {{pose.position.x(), pose.position.y(), 0.0}, yaw_rotation(pose.yaw)};
}

Se2 compose(const Se2 & a_from_b, const Se2 & b_from_c)
{
  return {a_from_b.position + Eigen::Rotation2Dd(a_from_b.yaw) * b_from_c.position,
    wrap_angle(a_from_b.yaw + b_from_c.yaw)};
}

Se2 inverse(const Se2 & pose)
{
  return {Eigen::Rotation2Dd(-pose.yaw) * -pose.position, wrap_angle(-pose.yaw)};
}

std::map<int, Se2> reference_transforms(int reference, std::vector<PairEdge> edges)
{
  std::sort(
    edges.begin(), edges.end(), [](const auto & left, const auto & right) {
      return std::tie(left.fit.rmse_m, left.a, left.b) < std::tie(
        right.fit.rmse_m, right.a,
        right.b);
    });
  std::map<int, Se2> transforms{{reference, {}}};
  // Grow one consistent tree rooted in the receiver odom frame.
  for (;; ) {
    const auto next = std::find_if(
      edges.begin(), edges.end(), [&](const auto & edge) {
        return (transforms.count(edge.a) > 0) != (transforms.count(edge.b) > 0);
      });
    if (next == edges.end()) {break;}
    if (transforms.count(next->a)) {
      transforms.emplace(next->b, compose(transforms.at(next->a), next->fit.b_to_a));
    } else {
      transforms.emplace(next->a, compose(transforms.at(next->b), inverse(next->fit.b_to_a)));
    }
  }
  transforms.erase(reference);
  return transforms;
}

void refine_graph(
  std::map<int, Se2> & states, const std::vector<PairEdge> & edges, int reference, int iterations)
{
  states.emplace(reference, Se2{});
  for (int iteration = 0; iteration < iterations; ++iteration) {
    const double progress = static_cast<double>(iteration) / std::max(iterations - 1, 1);
    const double scale = 5.0 * std::pow(0.08, progress) + 0.15;
    auto updated = states;
    for (const auto & [robot, state] : states) {
      if (robot == reference) {continue;}
      double weight_sum = 0.15;
      Eigen::Vector2d translation = state.position * weight_sum;
      double sine = std::sin(state.yaw) * weight_sum;
      double cosine = std::cos(state.yaw) * weight_sum;
      for (const auto & edge : edges) {
        Se2 candidate;
        if (edge.b == robot && states.count(edge.a)) {
          candidate = compose(states.at(edge.a), edge.fit.b_to_a);
        } else if (edge.a == robot && states.count(edge.b)) {
          candidate = compose(states.at(edge.b), inverse(edge.fit.b_to_a));
        } else {
          continue;
        }
        const double position_error = (candidate.position - state.position).norm();
        const double yaw_error = std::abs(wrap_angle(candidate.yaw - state.yaw));
        const double residual = (position_error + 2.0 * yaw_error + edge.fit.rmse_m) / scale;
        const double weight = 1.0 / (1.0 + residual * residual);
        translation += weight * candidate.position;
        sine += weight * std::sin(candidate.yaw);
        cosine += weight * std::cos(candidate.yaw);
        weight_sum += weight;
      }
      updated[robot] = {translation / weight_sum, std::atan2(sine, cosine)};
    }
    states = std::move(updated);
  }
  states.erase(reference);
}

namespace link_bias_detail
{
inline constexpr int samples_per_link = 160;
inline constexpr double translation_limit_m = 1.5;
inline constexpr double yaw_limit_rad = 0.20943951023931953;
inline constexpr double bias_limit_m = 0.375;
inline constexpr double translation_prior = 3.0 * 0.20 / 0.40;
inline constexpr double yaw_prior = 3.0 * 0.20 / (yaw_limit_rad / 3.0);
inline constexpr double bias_prior = 0.20 / 0.15;

struct Robot
{
  Robot(int id, const Se2 & seed)
  : id(id), seed(seed) {}

  int id;
  Se2 seed;
  Eigen::Vector2d pivot{Eigen::Vector2d::Zero()};
  Eigen::Vector2d centered_seed{Eigen::Vector2d::Zero()};
  std::array<std::vector<double>, 2> coordinates;
};

struct Link
{
  std::size_t a, b;
  std::vector<PlanarSample> samples;
};

inline double median(std::vector<double> & values)
{
  const auto middle = values.begin() + values.size() / 2;
  std::nth_element(values.begin(), middle, values.end());
  if (values.size() % 2 != 0) {return *middle;}
  return 0.5 * *std::max_element(values.begin(), middle) + 0.5 * *middle;
}

struct NormalEquations
{
  Eigen::MatrixXd hessian;
  Eigen::VectorXd gradient;
};

inline double objective(
  const std::vector<Robot> & robots, const std::vector<Link> & links,
  const Eigen::VectorXd & correction, const Eigen::VectorXd & prior_weights,
  NormalEquations * normal = nullptr)
{
  const Eigen::Index pose_dimension = 3 * (robots.size() - 1);
  std::vector<Eigen::Rotation2Dd> rotations{Eigen::Rotation2Dd(0.0)};
  std::vector<Eigen::Vector2d> positions{Eigen::Vector2d::Zero()};
  rotations.reserve(robots.size());
  positions.reserve(robots.size());
  for (std::size_t i = 1; i < robots.size(); ++i) {
    const Eigen::Index offset = 3 * (i - 1);
    rotations.emplace_back(robots[i].seed.yaw + correction[offset + 2]);
    positions.push_back(robots[i].centered_seed + correction.segment<2>(offset));
  }
  double cost = 0.5 * (correction.array().square() * prior_weights.array()).sum();
  if (normal) {
    normal->gradient = correction.cwiseProduct(prior_weights);
    normal->hessian = prior_weights.asDiagonal();
  }

  for (std::size_t i = 0; i < links.size(); ++i) {
    const auto & link = links[i];
    const Eigen::Index bias = pose_dimension + i;
    const Eigen::Vector2d baseline = positions[link.a] - positions[link.b];
    for (const auto & sample : link.samples) {
      const Eigen::Vector2d a = rotations[link.a] * sample.a;
      const Eigen::Vector2d b = rotations[link.b] * sample.b;
      const Eigen::Vector2d difference = a - b + baseline;
      const double distance = difference.stableNorm();
      const double residual = distance + correction[bias] - sample.distance;
      cost += huber_loss(residual);
      if (!normal) {continue;}

      // Each row has at most two pose blocks and one bias entry.
      std::array<Eigen::Index, 7> columns{};
      std::array<double, 7> values{};
      std::size_t used = 0;
      if (distance > 1e-12) {
        const Eigen::Vector2d unit = difference / distance;
        const auto add_pose = [&](std::size_t robot, const Eigen::Vector2d & point, double sign) {
            if (robot == 0) {return;}
            const Eigen::Index base = 3 * (robot - 1);
            columns[used] = base;
            values[used++] = sign * unit.x();
            columns[used] = base + 1;
            values[used++] = sign * unit.y();
            columns[used] = base + 2;
            values[used++] = sign * (unit.y() * point.x() - unit.x() * point.y());
          };
        add_pose(link.a, a, 1.0);
        add_pose(link.b, b, -1.0);
      }
      columns[used] = bias;
      values[used++] = 1.0;

      const double weight = huber_weight(residual);
      for (std::size_t row = 0; row < used; ++row) {
        const Eigen::Index r = columns[row];
        const double weighted = weight * values[row];
        normal->gradient[r] += weighted * residual;
        for (std::size_t col = 0; col < used; ++col) {
          normal->hessian(r, columns[col]) += weighted * values[col];
        }
      }
    }
  }
  return cost;
}
}  // namespace link_bias_detail

// Refine the V2 transforms in the fixed reference frame. Commit only a finite,
// lower-cost proposal and keep the range biases local to this solve.
bool refine_link_bias(
  int reference, const std::vector<PlanarPairSamples> & pairs, std::map<int, Se2> & states)
{
  using namespace link_bias_detail;
  std::map<int, std::size_t> indices{{reference, 0}};
  std::vector<Robot> robots;
  robots.reserve(states.size() + 1);
  robots.emplace_back(reference, Se2{});
  for (const auto & [id, state] : states) {
    if (id == reference) {continue;}
    if (!state.position.allFinite() || !std::isfinite(state.yaw)) {return false;}
    indices.emplace(id, robots.size());
    robots.emplace_back(id, state);
  }
  if (robots.size() < 2) {return false;}

  std::set<Pair> seen_links;
  std::vector<Link> links;
  for (const auto & pair : pairs) {
    const auto a = indices.find(pair.robots.first);
    const auto b = indices.find(pair.robots.second);
    if (pair.samples.empty() || a == indices.end() || b == indices.end() || a == b) {continue;}
    const auto key = std::minmax(a->first, b->first);
    if (!seen_links.emplace(key.first, key.second).second) {return false;}
    Link link{a->second, b->second, {}};
    const auto ordinals = uniform_ordinals(0, pair.samples.size() - 1, samples_per_link);
    link.samples.reserve(ordinals.size());
    for (const auto i : ordinals) {
      const auto & sample = pair.samples[i];
      if (!sample.a.allFinite() || !sample.b.allFinite() ||
        !std::isfinite(sample.distance) || sample.distance <= 0.0)
      {
        return false;
      }
      link.samples.push_back(sample);
      for (int axis = 0; axis < 2; ++axis) {
        if (link.a != 0) {robots[link.a].coordinates[axis].push_back(sample.a[axis]);}
        if (link.b != 0) {robots[link.b].coordinates[axis].push_back(sample.b[axis]);}
      }
    }
    links.push_back(std::move(link));
  }
  if (links.empty()) {return false;}

  const Eigen::Index pose_dimension = 3 * (robots.size() - 1);
  const Eigen::Index dimension = pose_dimension + links.size();
  Eigen::VectorXd limit = Eigen::VectorXd::Constant(dimension, bias_limit_m);
  Eigen::VectorXd prior = Eigen::VectorXd::Constant(dimension, bias_prior);
  for (std::size_t i = 1; i < robots.size(); ++i) {
    auto & robot = robots[i];
    if (!robot.coordinates[0].empty()) {
      robot.pivot = {median(robot.coordinates[0]), median(robot.coordinates[1])};
    }
    robot.centered_seed = robot.seed.position + Eigen::Rotation2Dd(robot.seed.yaw) * robot.pivot;
    const Eigen::Index offset = 3 * (i - 1);
    limit.segment<3>(offset) << translation_limit_m, translation_limit_m, yaw_limit_rad;
    prior.segment<3>(offset) << translation_prior, translation_prior, yaw_prior;
  }
  for (auto & link : links) {
    for (auto & sample : link.samples) {
      // The reference is already expressed in the frame that is held fixed.
      if (link.a != 0) {sample.a -= robots[link.a].pivot;}
      if (link.b != 0) {sample.b -= robots[link.b].pivot;}
    }
  }
  const Eigen::VectorXd prior_weights = prior.array().square();
  Eigen::VectorXd correction = Eigen::VectorXd::Zero(dimension);
  const double initial_cost = objective(robots, links, correction, prior_weights);
  if (!std::isfinite(initial_cost)) {return false;}
  double cost = initial_cost;

  for (int iteration = 0; iteration < 75; ++iteration) {
    NormalEquations normal;
    if (!std::isfinite(objective(robots, links, correction, prior_weights, &normal)) ||
      !normal.gradient.allFinite() || !normal.hessian.allFinite())
    {
      return false;
    }
    // Freeze a component at its bound when the objective pushes it further out.
    for (Eigen::Index i = 0; i < dimension; ++i) {
      if ((correction[i] <= -limit[i] && normal.gradient[i] > 0.0) ||
        (correction[i] >= limit[i] && normal.gradient[i] < 0.0))
      {
        normal.gradient[i] = 0.0;
        normal.hessian.row(i).setZero();
        normal.hessian.col(i).setZero();
        normal.hessian(i, i) = 1.0;
      }
    }
    if (normal.gradient.lpNorm<Eigen::Infinity>() < 1e-8) {break;}
    const Eigen::LDLT<Eigen::MatrixXd> solver(normal.hessian);
    if (solver.info() != Eigen::Success || !solver.isPositive()) {return false;}
    const Eigen::VectorXd step = solver.solve(-normal.gradient);
    if (solver.info() != Eigen::Success || !step.allFinite()) {return false;}

    const auto search = [&](const Eigen::VectorXd & direction) {
        for (double scale = 1.0; scale >= 1e-6; scale *= 0.5) {
          const Eigen::VectorXd trial = (correction + scale * direction).cwiseMin(limit)
            .cwiseMax(-limit);
          const double slope = normal.gradient.dot(trial - correction);
          if (slope >= 0.0) {continue;}
          const double trial_cost = objective(robots, links, trial, prior_weights);
          if (trial_cost < cost && trial_cost <= cost + 1e-4 * slope) {
            correction = trial;
            cost = trial_cost;
            return true;
          }
        }
        return false;
      };
    const double previous_cost = cost;
    if (!search(step) && !search(-normal.gradient.cwiseQuotient(normal.hessian.diagonal()))) {
      break;
    }
    if (previous_cost - cost <= 1e-10 * std::max(1.0, previous_cost)) {break;}
  }
  if (!(initial_cost - cost > 1e-10 * std::max(1.0, initial_cost)) ||
    correction.head(pose_dimension).lpNorm<Eigen::Infinity>() < 1e-9)
  {
    return false;
  }

  auto proposal = states;
  for (std::size_t i = 1; i < robots.size(); ++i) {
    const auto & robot = robots[i];
    if (robot.coordinates[0].empty()) {continue;}
    const Eigen::Index offset = 3 * (i - 1);
    const double yaw = wrap_angle(robot.seed.yaw + correction[offset + 2]);
    const Eigen::Vector2d position = robot.centered_seed + correction.segment<2>(offset) -
      Eigen::Rotation2Dd(yaw) * robot.pivot;
    if (!position.allFinite() || !std::isfinite(yaw)) {return false;}
    proposal.at(robot.id) = {position, yaw};
  }
  states.swap(proposal);
  return true;
}

class PairwiseEstimator : public Estimator
{
public:
  PairwiseEstimator(PairFitMethod method, const Config & config)
  : method_(method), iterations_(config.gnc_iterations), min_ratio_(config.min_observability) {}

  void reset(const std::string &, int reference) override
  {
    reference_ = reference;
    stability_anchor_.clear();
    previous_tails_.clear();
  }

  Estimate estimate(int64_t cutoff, const std::vector<PairSamples> & pairs) override
  {
    Estimate result;
    std::vector<PlanarPairSamples> planar_pairs;
    std::vector<PairEdge> edges;
    planar_pairs.reserve(pairs.size());
    result.pairs.reserve(pairs.size());
    for (const auto & input : pairs) {
      PlanarPairSamples pair{input.robots, input.available, {}};
      pair.samples.reserve(input.samples.size());
      for (const auto & sample : input.samples) {
        pair.samples.push_back({sample.a.head<2>(), sample.b.head<2>(), sample.distance});
      }
      PairResult row{pair.robots, pair.available, pair.samples.size(), {}, "insufficient_samples"};
      if (!pair.samples.empty()) {
        const auto fit = fit_pair(pair.samples, method_);
        row.status = "nonfinite_fit";
        if (fit) {
          row.fit = PairFit{to_pose(fit->b_to_a), fit->rmse_m, fit->observability_ratio,
            fit->ambiguous};
          if (fit->ambiguous) {
            row.status = "ambiguous";
          } else if (fit->observability_ratio >= min_ratio_) {
            row.status = "valid";
            edges.push_back({pair.robots.first, pair.robots.second, *fit});
          } else {
            row.status = "unobservable";
          }
        }
      }
      result.pairs.push_back(std::move(row));
      planar_pairs.push_back(std::move(pair));
    }

    auto states = reference_transforms(reference_, edges);
    if (method_ == PairFitMethod::robust_least_squares) {
      refine_graph(states, edges, reference_, iterations_);
    }
    if (method_ == PairFitMethod::huber_fast &&
      stable_graph(cutoff, planar_pairs, result.pairs, states))
    {
      result.link_bias_refinement_applied = refine_link_bias(reference_, planar_pairs, states);
    }
    for (const auto & [id, state] : states) {
      result.transforms.emplace(id, to_pose(state));
    }
    result.status = states.empty() ? "no_observable_connection" : "accepted";
    return result;
  }

private:
  struct LinkTail
  {
    std::size_t available;
    PlanarSample sample;
  };

  bool stable_graph(
    int64_t cutoff, const std::vector<PlanarPairSamples> & pairs,
    const std::vector<PairResult> & pair_results, const std::map<int, Se2> & states)
  {
    constexpr double min_ratio = 1e-3;
    constexpr double max_rmse_m = 1.5;
    constexpr double translation_agreement_m = 1.0;
    constexpr double yaw_agreement_rad = 0.08726646259971647;  // 5 degrees
    constexpr int64_t stability_duration_ms = 30000;

    const auto in_component = [&](int id) {return id == reference_ || states.count(id) > 0;};
    std::map<int, std::vector<int>> neighbors{{reference_, {}}};
    for (const auto & peer : states) {neighbors.try_emplace(peer.first);}
    std::map<Pair, LinkTail> tails;
    for (std::size_t i = 0; i < pairs.size(); ++i) {
      const auto & pair = pairs[i];
      const auto & row = pair_results[i];
      const auto [a, b] = pair.robots;
      if (row.status != "valid" || row.fit->observability_ratio < min_ratio ||
        row.fit->rmse_m > max_rmse_m || !in_component(a) || !in_component(b))
      {
        continue;
      }
      const auto & sample = pair.samples.back();
      tails.emplace(pair.robots, LinkTail{pair.available, sample});
      const auto previous = previous_tails_.find(pair.robots);
      // An advancing local clock alone must not make cached range history stable.
      if (previous == previous_tails_.end() || previous->second.available != pair.available ||
        previous->second.sample.a != sample.a || previous->second.sample.b != sample.b ||
        previous->second.sample.distance != sample.distance)
      {
        neighbors.at(a).push_back(b);
        neighbors.at(b).push_back(a);
      }
    }
    previous_tails_ = std::move(tails);
    if (states.size() < 2 ||
      std::any_of(
        neighbors.begin(), neighbors.end(), [](const auto & row) {
          return row.second.size() < 2;
        }))
    {
      stability_anchor_.clear();
      return false;
    }
    std::set<int> reached{reference_};
    std::vector<int> queue{reference_};
    for (std::size_t i = 0; i < queue.size(); ++i) {
      for (const int peer : neighbors.at(queue[i])) {
        if (reached.insert(peer).second) {queue.push_back(peer);}
      }
    }
    if (reached.size() != neighbors.size()) {
      stability_anchor_.clear();
      return false;
    }

    // Compare the original tree estimates so corrections cannot confirm themselves.
    const bool agrees = stability_anchor_.size() == states.size() &&
      std::all_of(
      states.begin(), states.end(), [&](const auto & peer) {
        const auto anchor = stability_anchor_.find(peer.first);
        return anchor != stability_anchor_.end() &&
        (peer.second.position - anchor->second.position).norm() <= translation_agreement_m &&
        std::abs(wrap_angle(peer.second.yaw - anchor->second.yaw)) <= yaw_agreement_rad;
      });
    if (!agrees || cutoff <= stability_since_) {
      stability_anchor_ = states;
      stability_since_ = cutoff;
      return false;
    }
    return cutoff - stability_since_ >= stability_duration_ms;
  }

  PairFitMethod method_;
  int iterations_, reference_{-1};
  double min_ratio_;
  std::map<Pair, LinkTail> previous_tails_;
  std::map<int, Se2> stability_anchor_;
  int64_t stability_since_{0};
};
}  // namespace

std::unique_ptr<Estimator> make_estimator(
  const std::string & algorithm, const Config & config)
{
  if (algorithm == "basic_ls_v1") {
    return std::make_unique<PairwiseEstimator>(PairFitMethod::least_squares, config);
  }
  if (algorithm == "two_stage_gnc_v1") {
    return std::make_unique<PairwiseEstimator>(PairFitMethod::robust_least_squares, config);
  }
  if (algorithm == "huber_tree_v2") {
    return std::make_unique<PairwiseEstimator>(PairFitMethod::huber, config);
  }
  if (algorithm == "huber_bias_v3") {
    return std::make_unique<PairwiseEstimator>(PairFitMethod::huber_fast, config);
  }
  throw std::invalid_argument(
          "unknown algorithm '" + algorithm +
          "'; choose basic_ls_v1, two_stage_gnc_v1, huber_tree_v2 or huber_bias_v3");
}
}  // namespace online_localization
