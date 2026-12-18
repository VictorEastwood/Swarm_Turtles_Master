#pragma once

#include <Eigen/Geometry>

#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace online_localization
{
struct Pose
{
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
};

struct Distance
{
  int target;
  double meters, fp_rssi, rx_rssi;
};

struct Observation
{
  int source;
  uint32_t time;
  int64_t sequence, arrival_ns;
  Eigen::Vector3d position;
  Eigen::Vector4d orientation;  // XYZW, as received by the adapter
  std::vector<Distance> ranges;
};

using Pair = std::pair<int, int>;

struct RangeSample
{
  Eigen::Vector3d a, b;
  double distance;
  int64_t time{0};  // Aligned UWB time in milliseconds, after unwrapping.
};

struct PairSamples
{
  Pair robots;
  std::size_t available;
  std::vector<RangeSample> samples;
};

struct PairFit
{
  Pose b_to_a;
  double rmse_m;
  double observability_ratio;
  bool ambiguous{false};
};

struct PairResult
{
  Pair robots;
  std::size_t available, selected;
  std::optional<PairFit> fit;
  std::string status;
};

struct Estimate
{
  std::map<int, Pose> transforms;  // Peer odometry frame to reference odometry frame.
  std::vector<PairResult> pairs;
  bool link_bias_refinement_applied{false};
  std::string status;
};

struct Config
{
  int max_gap_ms{250}, wait_ms{250}, reset_ms{10000};
  int sample_count{500}, minimum_samples{20}, gnc_iterations{40};
  int64_t first_delay_ms{60000}, period_ms{120000}, history_ms{0};
  double min_observability{1e-6};
};

enum class PoseMode {planar, spatial};

class Estimator
{
public:
  virtual ~Estimator() = default;
  virtual void reset(const std::string & run_uuid, int reference) = 0;
  virtual Estimate estimate(int64_t cutoff, const std::vector<PairSamples> & pairs) = 0;
};

std::unique_ptr<Estimator> make_estimator(const std::string & algorithm, const Config & config);

double wrap_angle(double angle);
Eigen::Quaterniond yaw_rotation(double yaw);
double yaw_from_quaternion(const Eigen::Quaterniond & q);
std::vector<int64_t> uniform_ordinals(int64_t first, int64_t last, int budget);

inline constexpr double huber_delta_m = 0.30;

inline double huber_loss(double residual, double delta = huber_delta_m)
{
  const double magnitude = std::abs(residual);
  return magnitude <= delta ? 0.5 * residual * residual : delta * (magnitude - 0.5 * delta);
}

inline double huber_weight(double residual, double delta = huber_delta_m)
{
  const double magnitude = std::abs(residual);
  return magnitude <= delta ? 1.0 : delta / magnitude;
}
}  // namespace online_localization
