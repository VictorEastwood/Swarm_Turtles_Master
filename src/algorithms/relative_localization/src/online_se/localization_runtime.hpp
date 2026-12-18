#pragma once

#include "online_se.hpp"

#include <deque>
#include <memory>
#include <string>

namespace online_localization
{
struct SourceProgress
{
  int64_t sequence, time;
};

struct Attempt
{
  int64_t cutoff, sequence;
  std::map<int, SourceProgress> sources;
  Estimate estimate;
  double solve_ms;
};

struct SolveJob
{
  Attempt attempt;
  std::shared_ptr<Estimator> estimator;
  std::vector<PairSamples> pairs;

  Attempt solve();
};

class Runtime
{
public:
  Runtime(const std::string & algorithm, Config config);
  void reset(const std::string & run_uuid, int reference);
  // Returns false if the reference clock has reset and this run must end.
  bool ingest(const Observation & observation);
  std::optional<SolveJob> advance(int64_t arrival_ns, bool schedule = true);

private:
  void align();
  std::vector<PairSamples> snapshot() const;

  Config config_;
  std::string algorithm_;
  PoseMode mode_;
  std::shared_ptr<Estimator> estimator_;
  int reference_{-1};
  int64_t sequence_{0};
  std::optional<int64_t> cutoff_, next_solve_ns_;
  std::map<int, SourceProgress> sources_;
  std::map<int, std::map<int64_t, Eigen::Vector3d>> tracks_;
  std::map<std::pair<int64_t, Pair>, std::map<int, double>> pending_;
  std::map<Pair, std::deque<std::pair<int64_t, RangeSample>>> history_;
  std::map<Pair, int64_t> first_sample_;
  bool clock_invalid_{false};
};

enum class PoseStatus {waiting, valid, stale};

struct CurrentPose
{
  int robot;
  PoseStatus status;
  int64_t time;
  Pose pose;
};

class PoseTracker
{
public:
  PoseTracker(
    int max_gap_ms, int64_t cache_ms, int64_t timeout_ms, int reset_ms,
    PoseMode mode = PoseMode::planar);
  void reset(int reference);
  void ingest(const Observation & observation, int64_t receive_ns);
  void set_solution(std::map<int, Pose> transforms);
  std::vector<CurrentPose> current(int64_t now_ns) const;
  bool invalid() const {return invalid_;}

private:
  struct TimedPose
  {
    Pose pose;
    int64_t arrival_ns;
  };
  using Track = std::map<int64_t, TimedPose>;

  std::optional<Pose> at(const Track & track, int64_t time, int64_t fresh_since) const;

  int max_gap_ms_, reset_ms_, reference_{-1};
  int64_t cache_ms_, timeout_ns_;
  PoseMode mode_;
  std::optional<int64_t> anchor_;
  std::map<int, Track> tracks_;
  std::map<int, Pose> transforms_;
  bool invalid_{false};
};
}  // namespace online_localization
