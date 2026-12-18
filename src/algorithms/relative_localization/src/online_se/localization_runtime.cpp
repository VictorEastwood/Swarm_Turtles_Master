#include "localization_runtime.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace online_localization
{
double wrap_angle(double angle)
{
  constexpr double pi = 3.14159265358979323846;
  double wrapped = std::fmod(angle + pi, 2.0 * pi);
  if (wrapped < 0) {wrapped += 2.0 * pi;}
  return wrapped - pi;
}

Eigen::Quaterniond yaw_rotation(double yaw)
{
  return {std::cos(yaw / 2.0), 0.0, 0.0, std::sin(yaw / 2.0)};
}

double yaw_from_quaternion(const Eigen::Quaterniond & q)
{
  return std::atan2(
    2.0 * (q.w() * q.z() + q.x() * q.y()),
    1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
}

std::vector<int64_t> uniform_ordinals(int64_t first, int64_t last, int budget)
{
  if (last < first || budget <= 0) {return {};}
  const int64_t count = std::min<int64_t>(budget, last - first + 1);
  if (count == 1) {return {first};}
  std::vector<int64_t> result;
  result.reserve(count);
  for (int64_t i = 0; i < count; ++i) {
    result.push_back(first + i * (last - first) / (count - 1));
  }
  return result;
}

namespace
{
using PositionTrack = std::map<int64_t, Eigen::Vector3d>;

int64_t unwrap_time(uint32_t raw, int64_t reference)
{
  constexpr int64_t period = int64_t{1} << 32;
  const uint32_t forward = raw - static_cast<uint32_t>(reference);
  const int64_t offset = forward < period / 2 ? int64_t{forward} : int64_t{forward} - period;
  return reference + offset;
}

std::optional<Eigen::Vector3d> bracket(const PositionTrack & track, int64_t time, int max_gap)
{
  const auto after = track.lower_bound(time);
  if (after == track.end()) {return std::nullopt;}
  if (after->first == time) {return after->second;}
  if (after == track.begin()) {return std::nullopt;}
  const auto before = std::prev(after);
  const auto gap = after->first - before->first;
  if (gap > max_gap) {return std::nullopt;}
  const double fraction = static_cast<double>(time - before->first) / gap;
  return before->second + fraction * (after->second - before->second);
}

std::optional<Pose> observation_pose(const Observation & observation, PoseMode mode)
{
  const auto & coefficients = observation.orientation;
  Eigen::Quaterniond q(coefficients.w(), coefficients.x(), coefficients.y(), coefficients.z());
  const auto & position = observation.position;
  if (!position.head<2>().allFinite() ||
    (mode == PoseMode::spatial && !std::isfinite(position.z())) ||
    !q.coeffs().allFinite() || q.squaredNorm() < 1e-12 || !std::isfinite(q.squaredNorm()))
  {
    return std::nullopt;
  }
  q.normalize();
  return Pose{{position.x(), position.y(), mode == PoseMode::spatial ? position.z() : 0.0}, q};
}

Pose pose_between(const Pose & a, const Pose & b, double fraction, PoseMode mode)
{
  const Eigen::Vector3d position = a.position + fraction * (b.position - a.position);
  if (mode == PoseMode::spatial) {
    return {position, a.orientation.slerp(fraction, b.orientation).normalized()};
  }
  const double before = yaw_from_quaternion(a.orientation);
  const double after = yaw_from_quaternion(b.orientation);
  return {position, yaw_rotation(wrap_angle(before + fraction * wrap_angle(after - before)))};
}

Pose relative_body_pose(const Pose & local, const Pose & fixed, const Pose & remote, PoseMode mode)
{
  if (mode == PoseMode::spatial) {
    const auto inverse = local.orientation.conjugate();
    return {inverse * (fixed.position + fixed.orientation * remote.position - local.position),
      (inverse * fixed.orientation * remote.orientation).normalized()};
  }
  const double inverse_yaw = wrap_angle(-yaw_from_quaternion(local.orientation));
  const double fixed_yaw = yaw_from_quaternion(fixed.orientation);
  const double aligned_yaw = wrap_angle(fixed_yaw + yaw_from_quaternion(remote.orientation));
  const Eigen::Vector2d aligned = fixed.position.head<2>() +
    Eigen::Rotation2Dd(fixed_yaw) * remote.position.head<2>();
  const Eigen::Rotation2Dd inverse(inverse_yaw);
  const Eigen::Vector2d relative = inverse * -local.position.head<2>() + inverse * aligned;
  return {{relative.x(), relative.y(), 0.0}, yaw_rotation(wrap_angle(inverse_yaw + aligned_yaw))};
}
}  // namespace

Runtime::Runtime(const std::string & algorithm, Config config)
: config_(config), algorithm_(algorithm), mode_(PoseMode::planar),
  estimator_(make_estimator(algorithm, config))
{
  if (config_.max_gap_ms <= 0 || config_.wait_ms < 0 || config_.reset_ms <= 0 ||
    config_.first_delay_ms < 0 || config_.period_ms <= 0 || config_.history_ms < 0 ||
    config_.minimum_samples < 20 || config_.sample_count < config_.minimum_samples ||
    config_.gnc_iterations <= 0 || !std::isfinite(config_.min_observability) ||
    config_.min_observability <= 0 || config_.min_observability > 1)
  {
    throw std::invalid_argument("invalid localization parameters");
  }
}

void Runtime::reset(const std::string & run_uuid, int reference)
{
  reference_ = reference;
  sequence_ = 0;
  cutoff_.reset();
  next_solve_ns_.reset();
  sources_.clear();
  tracks_.clear();
  pending_.clear();
  history_.clear();
  first_sample_.clear();
  clock_invalid_ = false;
  estimator_ = make_estimator(algorithm_, config_);
  estimator_->reset(run_uuid, reference);
}

bool Runtime::ingest(const Observation & observation)
{
  if (clock_invalid_) {return false;}
  if (reference_ < 0 || observation.sequence <= sequence_) {return true;}
  sequence_ = observation.sequence;
  const auto local = sources_.find(reference_);
  if (observation.source != reference_ && local == sources_.end()) {return true;}
  const auto source = sources_.find(observation.source);
  const int64_t anchor = source != sources_.end() ? source->second.time :
    (local != sources_.end() ? local->second.time : observation.time);
  const auto time = unwrap_time(observation.time, anchor);
  if (observation.source == reference_ && source != sources_.end() &&
    time < anchor - config_.reset_ms)
  {
    clock_invalid_ = true;
    return false;
  }
  sources_.insert_or_assign(observation.source, SourceProgress{sequence_, std::max(anchor, time)});
  if (const auto pose = observation_pose(observation, mode_)) {
    if (!cutoff_ || time >= *cutoff_ - config_.max_gap_ms) {
      tracks_[observation.source].emplace(time, pose->position);
    }
  }
  if (cutoff_ && time <= *cutoff_) {return true;}
  for (const auto & range : observation.ranges) {
    if (range.target == observation.source || !std::isfinite(range.meters) || range.meters <= 0) {
      continue;
    }
    const Pair pair = std::minmax(observation.source, range.target);
    pending_[{time, pair}].emplace(observation.source, range.meters);
  }
  return true;
}

void Runtime::align()
{
  const auto local = sources_.find(reference_);
  if (local == sources_.end()) {return;}
  const auto limit = local->second.time - config_.wait_ms;
  if (cutoff_ && limit <= *cutoff_) {return;}
  cutoff_ = limit;
  auto row = pending_.begin();
  while (row != pending_.end() && row->first.first <= limit) {
    const auto & [time, pair] = row->first;
    const auto a = tracks_.find(pair.first);
    const auto b = tracks_.find(pair.second);
    if (a != tracks_.end() && b != tracks_.end()) {
      const auto pa = bracket(a->second, time, config_.max_gap_ms);
      const auto pb = bracket(b->second, time, config_.max_gap_ms);
      if (pa && pb) {
        double meters = 0;
        for (const auto & range : row->second) {
          meters += range.second;
        }
        first_sample_.emplace(pair, time);
        history_[pair].emplace_back(
          time, RangeSample{
            *pa, *pb, meters / static_cast<double>(row->second.size()), time});
      }
    }
    row = pending_.erase(row);
  }
  for (auto & [id, track] : tracks_) {
    track.erase(track.begin(), track.lower_bound(limit - config_.max_gap_ms));
  }
  if (config_.history_ms > 0) {
    for (auto & [pair, history] : history_) {
      while (!history.empty() && history.front().first < limit - config_.history_ms) {
        history.pop_front();
      }
    }
  }
}

std::vector<PairSamples> Runtime::snapshot() const
{
  std::vector<PairSamples> snapshot;
  for (const auto & [pair, history] : history_) {
    if (history.empty()) {continue;}
    PairSamples data{pair, history.size(), {}};
    if (history.size() >= static_cast<std::size_t>(config_.minimum_samples)) {
      for (const auto index : uniform_ordinals(0, history.size() - 1, config_.sample_count)) {
        data.samples.push_back(history[index].second);
      }
    }
    snapshot.push_back(std::move(data));
  }
  return snapshot;
}

std::optional<SolveJob> Runtime::advance(int64_t arrival_ns, bool schedule)
{
  if (clock_invalid_) {return std::nullopt;}
  const auto previous = cutoff_;
  align();
  if (!schedule || !cutoff_ || cutoff_ == previous ||
    (next_solve_ns_ && arrival_ns < *next_solve_ns_))
  {
    return std::nullopt;
  }
  if (!next_solve_ns_ && !std::any_of(
      history_.begin(), history_.end(), [this](const auto & row) {
        const auto & [pair, history] = row;
        return (pair.first == reference_ || pair.second == reference_) && !history.empty() &&
        history.back().first - first_sample_.at(pair) >= config_.first_delay_ms;
      })) {return std::nullopt;}

  next_solve_ns_ = arrival_ns + config_.period_ms * 1000000;
  return SolveJob{Attempt{*cutoff_, sequence_, sources_, {}, 0.0}, estimator_, snapshot()};
}

Attempt SolveJob::solve()
{
  const auto start = std::chrono::steady_clock::now();
  attempt.estimate = estimator->estimate(attempt.cutoff, pairs);
  attempt.solve_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - start).count();
  return std::move(attempt);
}

PoseTracker::PoseTracker(
  int max_gap_ms, int64_t cache_ms, int64_t timeout_ms, int reset_ms, PoseMode mode)
: max_gap_ms_(max_gap_ms), reset_ms_(reset_ms), cache_ms_(cache_ms),
  timeout_ns_(timeout_ms * 1000000), mode_(mode)
{
  if (timeout_ms <= 0 || cache_ms < timeout_ms) {
    throw std::invalid_argument("invalid localization pose cache or timeout");
  }
}

void PoseTracker::reset(int reference)
{
  reference_ = reference;
  tracks_.clear();
  transforms_.clear();
  anchor_.reset();
  invalid_ = false;
}

void PoseTracker::ingest(const Observation & observation, int64_t receive_ns)
{
  if (invalid_ || (!anchor_ && observation.source != reference_)) {return;}
  const auto pose = observation_pose(observation, mode_);
  if (!pose) {return;}
  const auto time = unwrap_time(observation.time, anchor_.value_or(observation.time));
  if (observation.source == reference_ && anchor_ && time < *anchor_ - reset_ms_) {
    reset(reference_);
    invalid_ = true;
    return;
  }
  if (observation.source == reference_) {anchor_ = std::max(anchor_.value_or(time), time);}
  auto & track = tracks_[observation.source];
  if (!track.empty() && time < track.rbegin()->first - cache_ms_) {return;}
  track.emplace(time, TimedPose{*pose, receive_ns});
  track.erase(track.begin(), track.lower_bound(track.rbegin()->first - cache_ms_));
}

void PoseTracker::set_solution(std::map<int, Pose> transforms)
{
  if (!invalid_) {transforms_ = std::move(transforms);}
}

std::optional<Pose> PoseTracker::at(const Track & track, int64_t time, int64_t fresh_since) const
{
  const auto after = track.lower_bound(time);
  if (after == track.end() || after->second.arrival_ns < fresh_since) {return std::nullopt;}
  if (after->first == time) {
    Pose pose = after->second.pose;
    if (mode_ == PoseMode::planar) {
      pose.orientation = yaw_rotation(yaw_from_quaternion(pose.orientation));
    }
    return pose;
  }
  if (after == track.begin()) {return std::nullopt;}
  const auto before = std::prev(after);
  const auto gap = after->first - before->first;
  if (gap > max_gap_ms_ || before->second.arrival_ns < fresh_since) {return std::nullopt;}
  return pose_between(
    before->second.pose, after->second.pose, static_cast<double>(time - before->first) / gap,
    mode_);
}

std::vector<CurrentPose> PoseTracker::current(int64_t now_ns) const
{
  std::vector<CurrentPose> result;
  const auto local = tracks_.find(reference_);
  const auto fresh_since = now_ns - timeout_ns_;
  for (const auto & [robot, fixed] : transforms_) {
    CurrentPose output{robot, PoseStatus::waiting, 0, {}};
    const auto remote = tracks_.find(robot);
    if (local != tracks_.end() && remote != tracks_.end()) {
      const auto & a = local->second;
      const auto & b = remote->second;
      const auto limit = std::min(a.rbegin()->first, b.rbegin()->first);
      auto i = std::make_reverse_iterator(a.upper_bound(limit));
      auto j = std::make_reverse_iterator(b.upper_bound(limit));
      while (i != a.rend() || j != b.rend()) {
        const auto ta = i == a.rend() ? INT64_MIN : i->first;
        const auto tb = j == b.rend() ? INT64_MIN : j->first;
        const auto time = std::max(ta, tb);
        const auto pa = at(a, time, fresh_since);
        const auto pb = at(b, time, fresh_since);
        if (pa && pb) {
          output = {robot, PoseStatus::valid, time, relative_body_pose(*pa, fixed, *pb, mode_)};
          break;
        }
        if (ta == time) {++i;}
        if (tb == time) {++j;}
      }
      if (output.status != PoseStatus::valid &&
        (a.rbegin()->second.arrival_ns < fresh_since ||
        b.rbegin()->second.arrival_ns < fresh_since))
      {
        output.status = PoseStatus::stale;
      }
    }
    result.push_back(output);
  }
  return result;
}
}  // namespace online_localization
