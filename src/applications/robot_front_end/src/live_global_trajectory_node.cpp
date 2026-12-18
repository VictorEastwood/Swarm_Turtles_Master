#include "live_trajectory_geometry.hpp"
#include "range_error_display.hpp"
#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/current_relative_pose_array.hpp>
#include <robot_interfaces/msg/initial_relative_transform_array.hpp>
#include <robot_interfaces/msg/turtle_observation.hpp>

#include <QApplication>
#include <QHeaderView>
#include <QLabel>
#include <QLayout>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QScrollArea>
#include <QScrollBar>
#include <QTableWidget>
#include <QTimer>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace
{
using Clock = std::chrono::steady_clock;
using Packet = robot_interfaces::msg::TurtleObservation;
using FixedPoses = robot_interfaces::msg::InitialRelativeTransformArray;
using RelativePoses = robot_interfaces::msg::CurrentRelativePoseArray;
using PeerPose = robot_interfaces::msg::CurrentRelativePose;
using live_trajectory::Alignment;
using live_trajectory::DisplayPose;
using live_trajectory::WorldPoint;

constexpr double pi = 3.14159265358979323846;
constexpr auto stream_timeout = std::chrono::seconds(2);
constexpr auto trail_interval = std::chrono::milliseconds(100);
constexpr std::size_t trail_limit = 6000;
constexpr int64_t range_pose_max_gap_ms = 250;

struct Pose2
{
  QPointF position;
  double yaw{0.0};
};

struct TrailPoint
{
  QPointF position;
  bool starts_segment;
};

struct WorldTrailPoint
{
  WorldPoint position;
  bool starts_segment;
};

struct RangingFrame
{
  Packet::ConstSharedPtr message;
  std::optional<WorldPoint> position;
  Clock::time_point received;
};

struct RobotState
{
  int id;
  int domain;
  std::optional<DisplayPose> odometry;
  std::deque<WorldTrailPoint> trail;
  Clock::time_point odometry_received{}, next_trail_point{};
  std::deque<RangingFrame> ranging;
  std::map<int, DisplayPose> fixed;
  RelativePoses::ConstSharedPtr relative;
  Clock::time_point relative_received{};
};

class FleetReceiver
{
public:
  explicit FleetReceiver(const rclcpp::Node::SharedPtr & node)
  {
    const auto domains = node->declare_parameter("source_domains", std::vector<int64_t>{});
    const auto ids = node->declare_parameter("robot_ids", std::vector<int64_t>{});
    reference_id_ = node->declare_parameter<int>("reference_robot_id", 1);
    if (ids.size() != domains.size() ||
      std::find(ids.begin(), ids.end(), reference_id_) == ids.end())
    {
      throw std::invalid_argument("Check fleet configuration");
    }
    for (size_t i = 0; i < ids.size(); ++i) {
      RobotState robot{};
      robot.id = ids[i];
      robot.domain = domains[i];
      robots_.push_back(std::move(robot));
    }
    observations_ = node->create_subscription<Packet>(
      "/master/observation", rclcpp::QoS(100).best_effort(),
      [this](Packet::ConstSharedPtr packet) {receive(std::move(packet));});
    fixed_ = node->create_subscription<FixedPoses>(
      "/initial_relative_transforms", rclcpp::QoS(1).reliable().transient_local(),
      [this](const FixedPoses & msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (msg.id != reference_id_) {return;}
        auto & reference = reference_robot();
        reference.fixed.clear();
        if (msg.solution_id.empty()) {
          for (auto & robot : robots_) {
            robot.trail.clear();
            robot.ranging.clear();
            robot.odometry.reset();
            robot.relative.reset();
          }
          return;
        }
        for (const auto & item : msg.transforms) {
          const auto pose = live_trajectory::read_pose(
            item.transform.translation, item.transform.rotation);
          if (pose && item.status == item.VALID) {reference.fixed.emplace(item.id, *pose);}
        }
      });
    relative_ = node->create_subscription<RelativePoses>(
      "/current_relative_poses", rclcpp::QoS(1).best_effort(),
      [this](RelativePoses::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (msg->id != reference_id_) {return;}
        auto & reference = reference_robot();
        reference.relative = std::move(msg);
        reference.relative_received = Clock::now();
      });
  }

  int reference_id() const {return reference_id_;}

  std::vector<RobotState> snapshot()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return robots_;
  }

private:
  RobotState & reference_robot()
  {
    return *std::find_if(robots_.begin(), robots_.end(),
      [this](const auto & robot) {return robot.id == reference_id_;});
  }

  void receive(Packet::ConstSharedPtr packet)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto found = std::find_if(robots_.begin(), robots_.end(), [&](const auto & robot) {
      return robot.id == packet->id && robot.domain == packet->domain_id;
    });
    if (found == robots_.end()) {return;}
    auto & robot = *found;
    auto & frames = robot.ranging;
    const auto now = Clock::now();
    while (!frames.empty() && now - frames.front().received > stream_timeout) {
      frames.pop_front();
    }
    const auto & pose = packet->odom.pose.pose;
    const auto odom = packet->has_odom ?
      live_trajectory::read_pose(pose.position, pose.orientation) : std::nullopt;
    frames.push_back({std::move(packet), odom ? std::optional{odom->position} : std::nullopt, now});
    if (!odom) {return;}
    const bool start = robot.trail.empty() || now - robot.odometry_received > stream_timeout;
    robot.odometry = odom;
    robot.odometry_received = now;
    if (start || (now >= robot.next_trail_point && robot.trail.back().position != odom->position)) {
      robot.trail.push_back({odom->position, start});
      if (robot.trail.size() > trail_limit) {robot.trail.pop_front();}
      robot.next_trail_point = now + trail_interval;
    }
  }

  int reference_id_{};
  std::mutex mutex_;
  std::vector<RobotState> robots_;
  rclcpp::Subscription<Packet>::SharedPtr observations_;
  rclcpp::Subscription<FixedPoses>::SharedPtr fixed_;
  rclcpp::Subscription<RelativePoses>::SharedPtr relative_;
};

QColor robot_color(std::size_t index)
{
  const std::array<QColor, 6> colors{
    QColor("#2563eb"), QColor("#059669"), QColor("#dc5c30"),
    QColor("#7c3aed"), QColor("#b45309"), QColor("#0891b2")};
  return colors[index % colors.size()];
}

struct PlotTrack
{
  int id;
  QColor color;
  QVector<TrailPoint> points;
  Pose2 current;
  bool online;
};

struct RangeLink
{
  WorldPoint first, second;
  QColor color;
};

int64_t uwb_time_offset(uint32_t time, uint32_t reference)
{
  // Interpret the unsigned difference as an offset across the uint32 rollover.
  constexpr int64_t period = int64_t{1} << 32;
  const uint32_t offset = time - reference;
  return offset < period / 2 ? offset : static_cast<int64_t>(offset) - period;
}

std::optional<WorldPoint> position_at(
  const std::deque<RangingFrame> & frames, uint32_t time, Clock::time_point now)
{
  const RangingFrame * before = nullptr, * after = nullptr;
  int64_t before_ms = -range_pose_max_gap_ms, after_ms = range_pose_max_gap_ms;
  for (const auto & frame : frames) {
    if (!frame.position || now - frame.received > stream_timeout) {
      continue;
    }
    const auto offset = uwb_time_offset(frame.message->system_time, time);
    if (offset == 0) {
      return frame.position;
    }
    if (offset < 0 && offset >= before_ms) {
      before = &frame;
      before_ms = offset;
    } else if (offset > 0 && offset <= after_ms) {
      after = &frame;
      after_ms = offset;
    }
  }
  const auto gap = after_ms - before_ms;
  if (!before || !after || gap > range_pose_max_gap_ms) {
    return std::nullopt;
  }
  return live_trajectory::interpolate(
    *before->position, *after->position, static_cast<double>(-before_ms) / gap);
}

struct RangeComparison
{
  uint32_t time;
  double measured;
  std::optional<double> estimated;
};

std::optional<RangeComparison> compare_ranges(
  const RobotState & first, const RobotState & second,
  const std::optional<Alignment> & first_alignment,
  const std::optional<Alignment> & second_alignment, Clock::time_point now)
{
  std::optional<RangeComparison> latest, matched;
  const auto compare_direction = [&](const RobotState & source, const RobotState & target,
      const std::optional<Alignment> & source_alignment,
      const std::optional<Alignment> & target_alignment) {
      for (auto frame = source.ranging.rbegin(); frame != source.ranging.rend(); ++frame) {
        const auto & message = *frame->message;
        const auto time = message.system_time;
        if (now - frame->received > stream_timeout) {
          break;
        }
        if (matched && uwb_time_offset(time, matched->time) <= 0) {
          continue;
        }
        const auto range = std::find_if(
          message.distances.begin(), message.distances.end(),
          [&](const auto & item) {
            return item.id == target.id && std::isfinite(item.dis) && item.dis > 0.0;
          });
        if (range == message.distances.end()) {
          continue;
        }
        if (!latest || uwb_time_offset(time, latest->time) > 0) {
          latest = RangeComparison{time, range->dis, std::nullopt};
        }
        if (!source_alignment || !target_alignment || !frame->position) {
          continue;
        }
        // Apply the same solved transforms as the plot, at the ranging timestamp.
        const auto target_position = position_at(target.ranging, time, now);
        if (target_position) {
          const double distance = live_trajectory::separation(
            source_alignment->map(*frame->position), target_alignment->map(*target_position));
          if (std::isfinite(distance)) {
            matched = RangeComparison{time, range->dis, distance};
          }
        }
      }
    };
  compare_direction(first, second, first_alignment, second_alignment);
  compare_direction(second, first, second_alignment, first_alignment);
  return matched ? matched : latest;
}

class TrajectoryPlot : public QWidget
{
public:
  TrajectoryPlot()
  {
    setMinimumSize(360, 360);
    setCursor(Qt::OpenHandCursor);
  }

  void set_data(std::vector<PlotTrack> tracks, std::vector<RangeLink> links)
  {
    tracks_ = std::move(tracks);
    links_ = std::move(links);
    update();
  }

  void fit()
  {
    fit_view_ = true;
    update();
  }

protected:
  void paintEvent(QPaintEvent *) override
  {
    if (fit_view_) {
      fit_tracks();
    }
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);
    painter.fillRect(rect(), Qt::white);
    draw_grid(painter);
    for (const auto & link : links_) {
      painter.setPen(QPen(link.color, 2.0, Qt::DashLine));
      painter.drawLine(screen_point(link.first.xy), screen_point(link.second.xy));
    }
    for (const auto & track : tracks_) {
      draw_track(painter, track);
    }
    if (tracks_.empty()) {
      painter.setPen(QColor("#526177"));
      painter.drawText(rect(), Qt::AlignCenter, QStringLiteral("等待里程计和坐标变换"));
    }
    painter.setPen(QColor("#64748b"));
    painter.drawText(
      rect().adjusted(12, 10, -12, -10),
      Qt::AlignTop | Qt::AlignLeft, QStringLiteral("Y (m)"));
    painter.drawText(
      rect().adjusted(12, 10, -12, -10),
      Qt::AlignBottom | Qt::AlignRight, QStringLiteral("X (m)"));
    painter.setPen(QColor("#dbe3ee"));
    painter.drawRect(rect().adjusted(0, 0, -1, -1));
  }

  void mousePressEvent(QMouseEvent * event) override
  {
    if (event->button() == Qt::LeftButton) {
      drag_position_ = event->localPos();
      setCursor(Qt::ClosedHandCursor);
    }
  }

  void mouseMoveEvent(QMouseEvent * event) override
  {
    if (drag_position_) {
      const auto delta = event->localPos() - *drag_position_;
      center_ -= QPointF(delta.x(), -delta.y()) / scale_;
      drag_position_ = event->localPos();
      fit_view_ = false;
      update();
    }
  }

  void mouseReleaseEvent(QMouseEvent * event) override
  {
    if (event->button() == Qt::LeftButton) {
      drag_position_.reset();
      setCursor(Qt::OpenHandCursor);
    }
  }

  void wheelEvent(QWheelEvent * event) override
  {
    const auto before = world_point(event->position());
    scale_ = std::clamp(scale_ * std::pow(1.15, event->angleDelta().y() / 120.0), 0.05, 1000.0);
    center_ += before - world_point(event->position());
    fit_view_ = false;
    update();
    event->accept();
  }

private:
  QPointF screen_point(const QPointF & point) const
  {
    return {
      width() * 0.5 + (point.x() - center_.x()) * scale_,
      height() * 0.5 - (point.y() - center_.y()) * scale_};
  }

  QPointF world_point(const QPointF & pixel) const
  {
    return center_ + QPointF(pixel.x() - width() * 0.5, height() * 0.5 - pixel.y()) / scale_;
  }

  void fit_tracks()
  {
    double left = 0.0, right = 0.0, bottom = 0.0, top = 0.0;
    const auto extend = [&](const QPointF & point) {
        left = std::min(left, point.x());
        right = std::max(right, point.x());
        bottom = std::min(bottom, point.y());
        top = std::max(top, point.y());
      };
    for (const auto & track : tracks_) {
      extend(track.current.position);
      for (const auto & point : track.points) {
        extend(point.position);
      }
    }
    center_ = QPointF((left + right) * 0.5, (bottom + top) * 0.5);
    scale_ = std::min(
      (width() - 90.0) / std::max(4.0, right - left),
      (height() - 90.0) / std::max(4.0, top - bottom));
  }

  void draw_grid(QPainter & painter)
  {
    const auto lower = world_point(QPointF(0, height()));
    const auto upper = world_point(QPointF(width(), 0));
    const double target_step = 54.0 / scale_;
    const double unit = std::pow(10.0, std::floor(std::log10(target_step)));
    const double step = unit * (target_step < 2 * unit ? 2 : target_step < 5 * unit ? 5 : 10);
    const QColor grid("#edf1f7"), labels("#73839a");
    for (double x = std::ceil(lower.x() / step) * step; x <= upper.x(); x += step) {
      const double pixel = screen_point({x, 0}).x();
      painter.setPen(grid);
      painter.drawLine(QPointF(pixel, 0), QPointF(pixel, height()));
      if (pixel > 35 && pixel < width() - 60) {
        painter.setPen(labels);
        painter.drawText(
          QRectF(pixel - 28, height() - 23, 56, 17),
          Qt::AlignCenter, QString::number(std::abs(x) < step * 1e-9 ? 0.0 : x, 'g', 4));
      }
    }
    for (double y = std::ceil(lower.y() / step) * step; y <= upper.y(); y += step) {
      const double pixel = screen_point({0, y}).y();
      painter.setPen(grid);
      painter.drawLine(QPointF(0, pixel), QPointF(width(), pixel));
      if (pixel > 33 && pixel < height() - 26) {
        painter.setPen(labels);
        painter.drawText(
          QRectF(7, pixel - 9, 55, 18),
          Qt::AlignVCenter | Qt::AlignLeft,
          QString::number(std::abs(y) < step * 1e-9 ? 0.0 : y, 'g', 4));
      }
    }
    painter.setPen(QColor("#a7b4c7"));
    painter.drawLine(screen_point({0, lower.y()}), screen_point({0, upper.y()}));
    painter.drawLine(screen_point({lower.x(), 0}), screen_point({upper.x(), 0}));
    painter.drawText(screen_point({0, 0}) + QPointF(6, 16), QStringLiteral("0"));
  }

  void draw_track(QPainter & painter, const PlotTrack & track)
  {
    painter.save();
    QColor color = track.color;
    color.setAlpha(track.online ? 255 : 115);
    QPainterPath path;
    for (const auto & point : track.points) {
      const auto pixel = screen_point(point.position);
      if (path.elementCount() == 0 || point.starts_segment) {
        path.moveTo(pixel);
      } else {
        path.lineTo(pixel);
      }
    }
    const auto current = screen_point(track.current.position);
    path.lineTo(current);
    painter.setPen(QPen(color, 2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    painter.drawPath(path);

    const QPointF forward(std::cos(track.current.yaw), -std::sin(track.current.yaw));
    const QPointF sideways(-forward.y(), forward.x());
    QPolygonF arrow;
    arrow << current + forward * 13 << current - forward * 8 + sideways * 7
          << current - forward * 4 << current - forward * 8 - sideways * 7;
    painter.setPen(QPen(Qt::white, 1.5));
    painter.setBrush(color);
    painter.drawPolygon(arrow);
    painter.setPen(track.color.darker(135));
    painter.drawText(current + QPointF(13, -10), QString::number(track.id));
    painter.restore();
  }

  std::vector<PlotTrack> tracks_;
  std::vector<RangeLink> links_;
  QPointF center_;
  std::optional<QPointF> drag_position_;
  double scale_{50.0};
  bool fit_view_{true};
};

class LiveWindow : public QWidget
{
public:
  explicit LiveWindow(FleetReceiver & receiver)
  : receiver_(receiver)
  {
    const auto window_title = QStringLiteral("小车集群 · 二维实时定位");
    setObjectName("liveTrajectoryWindow");
    setWindowTitle(window_title);
    resize(1150, 700);
    auto * layout = new QVBoxLayout(this);
    layout->setContentsMargins(20, 16, 20, 20);
    layout->setSpacing(12);
    auto * top = new QHBoxLayout;
    auto * title = new QLabel(window_title);
    auto font = title->font();
    font.setPointSize(20);
    font.setBold(true);
    title->setFont(font);
    top->addWidget(title);
    top->addStretch();
    top->addWidget(new QLabel(
      QStringLiteral("参考坐标系 · %1 号车里程计").arg(receiver_.reference_id())));
    auto * fit_button = new QPushButton(QStringLiteral("适应视图"));
    top->addWidget(fit_button);
    layout->addLayout(top);

    auto * body = new QHBoxLayout;
    body->setSpacing(14);
    planar_plot_ = new TrajectoryPlot;
    planar_plot_->setObjectName("trajectoryPlot");
    body->addWidget(planar_plot_, 1);
    auto * sidebar_area = new QScrollArea;
    sidebar_area->setFrameShape(QFrame::NoFrame);
    sidebar_area->setWidgetResizable(true);
    auto * sidebar_content = new QWidget;
    auto * sidebar = new QVBoxLayout(sidebar_content);
    sidebar->setContentsMargins(0, 0, 0, 0);
    sidebar_area->setWidget(sidebar_content);
    body->addWidget(sidebar_area);
    sidebar->addWidget(new QLabel(QStringLiteral("车辆状态")));
    status_ = make_table({QStringLiteral("车辆"), QStringLiteral("ROS 域"), QStringLiteral("状态"), "RTK"});
    status_->setObjectName("robotStatus");
    sidebar->addWidget(status_);
    relative_title_ = new QLabel;
    sidebar->addWidget(relative_title_);
    relative_ = make_table({QStringLiteral("车辆"), "X (m)", "Y (m)",
        QStringLiteral("Yaw (°)"), QStringLiteral("状态")});
    relative_->setObjectName("relativePoses");
    sidebar->addWidget(relative_);
    sidebar->addWidget(new QLabel(QStringLiteral("UWB 测距与解算距离")));
    ranges_ = make_table(
      {
        QStringLiteral("车辆对"), QStringLiteral("UWB (m)"), QStringLiteral("解算 (m)"),
        QStringLiteral("差值 (m)")});
    ranges_->setObjectName("rangeComparison");
    ranges_->horizontalHeaderItem(3)->setToolTip(
      QStringLiteral("UWB 测距 − 解算距离"));
    sidebar->addWidget(ranges_);
    auto * range_legend = new QLabel(
      QStringLiteral("偏短蓝紫 · 一致绿色 · 偏长红色（相对误差 ±20% 饱和）"));
    range_legend->setWordWrap(true);
    sidebar->addWidget(range_legend);
    sidebar->addStretch();
    sidebar_area->setFixedWidth(
      std::max(status_->minimumWidth(), relative_->minimumWidth()) +
      sidebar_area->verticalScrollBar()->sizeHint().width());
    layout->addLayout(body, 1);

    setStyleSheet(
      "QWidget#liveTrajectoryWindow { background: #f5f7fb; }"
      "QLabel { color: #223149; }"
      "QPushButton { padding: 5px 12px; }"
      "QHeaderView::section { background: #eef2f7; color: #405168; padding: 6px; border: 0; }"
      "QTableWidget { background: white; color: #18263d; border: 1px solid #dbe3ee; }");
    connect(fit_button, &QPushButton::clicked, this, [this]() {planar_plot_->fit();});
    connect(&timer_, &QTimer::timeout, this, [this]() {refresh();});
    timer_.start(50);
    refresh();
  }

private:
  static QTableWidget * make_table(const QStringList & headings)
  {
    auto * table = new QTableWidget(0, headings.size());
    table->setHorizontalHeaderLabels(headings);
    table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table->setSelectionMode(QAbstractItemView::NoSelection);
    table->setFocusPolicy(Qt::NoFocus);
    table->setShowGrid(false);
    table->verticalHeader()->hide();
    table->verticalHeader()->setDefaultSectionSize(28);
    table->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    table->setMinimumWidth(380);
    return table;
  }

  static void set_rows(QTableWidget * table, int rows)
  {
    if (table->rowCount() != rows) {
      table->setRowCount(rows);
      table->setFixedHeight(
        table->horizontalHeader()->sizeHint().height() +
        28 * std::clamp(rows, 1, 7) + 4);
    }
    table->setVisible(rows > 0);
  }

  static void cell(
    QTableWidget * table, int row, int column, const QString & text,
    const QColor & color = QColor("#18263d"))
  {
    auto * item = table->item(row, column);
    if (!item) {
      item = new QTableWidgetItem;
      item->setTextAlignment(Qt::AlignCenter);
      table->setItem(row, column, item);
    }
    item->setText(text);
    item->setForeground(color);
  }

  void refresh()
  {
    const auto robots = receiver_.snapshot();
    const int reference_id = receiver_.reference_id();
    const auto reference = std::find_if(
      robots.begin(), robots.end(), [reference_id](const auto & robot) {
        return robot.id == reference_id;
      });
    if (reference == robots.end()) {
      return;
    }
    const auto now = Clock::now();
    std::vector<PlotTrack> planar_tracks;
    std::vector<std::optional<Alignment>> alignments(robots.size());
    std::vector<std::optional<WorldPoint>> online_positions(robots.size());
    set_rows(status_, static_cast<int>(robots.size()));
    set_rows(relative_, static_cast<int>(robots.size()) - 1);
    relative_title_->setText(QStringLiteral("相对位姿 · %1 号车车体坐标系").arg(reference_id));
    int relative_row = 0;
    const DisplayPose origin;
    for (std::size_t index = 0; index < robots.size(); ++index) {
      const auto & robot = robots[index];
      const auto track_color = robot_color(index);
      const bool is_reference = robot.id == reference_id;
      const auto fixed = reference->fixed.find(robot.id);
      const auto * alignment = is_reference ? &origin :
        fixed != reference->fixed.end() ? &fixed->second : nullptr;
      const bool online = robot.odometry && now - robot.odometry_received <= stream_timeout;

      const QString status = !robot.odometry ? QStringLiteral("等待里程计") :
        !online ? QStringLiteral("里程计超时") :
        !alignment ? QStringLiteral("等待对齐") : QStringLiteral("在线");
      cell(status_, index, 0, QStringLiteral("%1 号").arg(robot.id), track_color);
      cell(status_, index, 1, QString::number(robot.domain));
      cell(
        status_, index, 2, status,
        QColor(online && alignment ? "#047857" : "#8a5417"));

      QString rtk = QStringLiteral("—");
      if (!robot.ranging.empty() && now - robot.ranging.back().received <= stream_timeout) {
        const auto & packet = *robot.ranging.back().message;
        if (packet.has_rtk) {
          rtk = packet.rtk_fixed ? QStringLiteral("固定解") :
            packet.fix_type == 5 ? QStringLiteral("浮点解") :
            packet.fix_type < 2 ? QStringLiteral("无解") : QStringLiteral("普通定位");
        }
      }
      cell(status_, index, 3, rtk);
      if (alignment) {
        const auto & transform = alignments[index].emplace(*alignment);
        if (robot.odometry) {
          const auto position = transform.map(robot.odometry->position);
          if (online) {
            online_positions[index] = position;
          }
          {
            PlotTrack track{robot.id, track_color, {}, {
                position.xy, std::remainder(alignment->yaw + robot.odometry->yaw, 2 * pi)}, online};
            track.points.reserve(static_cast<int>(robot.trail.size()));
            for (const auto & point : robot.trail) {
              track.points.push_back({transform.map(point.position).xy, point.starts_segment});
            }
            planar_tracks.push_back(std::move(track));
          }
        }
      }
      if (!is_reference) {
        update_relative_row(relative_row++, robot, track_color, *reference, now);
      }
    }
    auto links = update_ranges(robots, alignments, online_positions, now);
    planar_plot_->set_data(std::move(planar_tracks), std::move(links));
  }

  std::vector<RangeLink> update_ranges(
    const std::vector<RobotState> & robots,
    const std::vector<std::optional<Alignment>> & alignments,
    const std::vector<std::optional<WorldPoint>> & online_positions, Clock::time_point now)
  {
    std::vector<RangeLink> links;
    set_rows(ranges_, static_cast<int>(robots.size() * (robots.size() - 1) / 2));
    const auto dash = QStringLiteral("—");
    int row = 0;
    for (std::size_t i = 0; i < robots.size(); ++i) {
      for (std::size_t j = i + 1; j < robots.size(); ++j) {
        const auto comparison = compare_ranges(
          robots[i], robots[j], alignments[i], alignments[j], now);
        QString measured = dash, estimated = dash, difference = dash;
        QColor color("#18263d");
        if (comparison) {
          measured = QString::number(comparison->measured, 'f', 3);
          if (comparison->estimated) {
            estimated = QString::number(*comparison->estimated, 'f', 3);
            difference = QString::number(comparison->measured - *comparison->estimated, 'f', 3);
            double error = 0.0;
            if (range_display::relative_error(
                comparison->measured, *comparison->estimated, error))
            {
              const auto link_color = range_display::error_color(error);
              color = link_color.darker(150);
              if (online_positions[i] && online_positions[j]) {
                links.push_back({*online_positions[i], *online_positions[j], link_color});
              }
            }
          }
        }
        cell(ranges_, row, 0, QStringLiteral("%1 ↔ %2").arg(robots[i].id).arg(robots[j].id));
        cell(ranges_, row, 1, measured);
        cell(ranges_, row, 2, estimated);
        cell(ranges_, row, 3, difference, color);
        ++row;
      }
    }
    return links;
  }

  void update_relative_row(
    int row, const RobotState & robot, const QColor & color,
    const RobotState & reference, Clock::time_point now)
  {
    QString status = QStringLiteral("等待数据");
    const QString dash = QStringLiteral("—");
    constexpr int yaw_index = 2;
    std::array<QString, 4> values{dash, dash, dash, dash};
    if (reference.relative) {
      const auto & message = *reference.relative;
      const auto peer = std::find_if(
        message.poses.begin(), message.poses.end(), [&](const auto & pose) {
          return pose.id == robot.id;
        });
      if (now - reference.relative_received > stream_timeout) {
        status = QStringLiteral("消息超时");
      } else if (message.solution_id.empty() || peer == message.poses.end()) {
        status = QStringLiteral("等待解算");
      } else if (peer->status == PeerPose::STALE) {
        status = QStringLiteral("数据过期");
      } else if (peer->status == PeerPose::WAITING) {
        status = QStringLiteral("等待对齐");
      } else {
        const auto pose = live_trajectory::read_pose(
          peer->pose.position, peer->pose.orientation);
        status = QStringLiteral("数据无效");
        if (peer->status == PeerPose::VALID && pose) {
          status = QStringLiteral("有效");
          values[0] = QString::number(pose->position.xy.x(), 'f', 2);
          values[1] = QString::number(pose->position.xy.y(), 'f', 2);
          values[yaw_index] = QString::number(pose->yaw * 180.0 / pi, 'f', 1);
        }
      }
    }
    cell(relative_, row, 0, QStringLiteral("%1 号").arg(robot.id), color);
    for (int index = 0; index <= yaw_index; ++index) {
      cell(relative_, row, index + 1, values[index]);
    }
    cell(relative_, row, yaw_index + 2, status, QColor(values[0] == dash ? "#8a5417" : "#047857"));
  }

  FleetReceiver & receiver_;
  TrajectoryPlot * planar_plot_{};
  QTableWidget * status_{}, * relative_{}, * ranges_{};
  QLabel * relative_title_{};
  QTimer timer_;
};

int run(int argc, char ** argv)
{
  QApplication app(argc, argv);
  app.setStyle("Fusion");
  auto node = std::make_shared<rclcpp::Node>("live_global_trajectory_node");
  FleetReceiver receiver(node);
  LiveWindow window(receiver);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  window.show();
  bool spin_failed = false;
  std::thread worker([&]() {
      try {
        executor.spin();
      } catch (const std::exception & error) {
        RCLCPP_ERROR(node->get_logger(), "%s", error.what());
        spin_failed = true;
      }
      QMetaObject::invokeMethod(&app, "quit", Qt::QueuedConnection);
    });
  const int exit_code = app.exec();
  rclcpp::shutdown();
  worker.join();
  return spin_failed ? 1 : exit_code;
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    rclcpp::init(argc, argv);
    return run(argc, argv);
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("live_global_trajectory_node"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
}
