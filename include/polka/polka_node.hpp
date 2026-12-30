// Copyright 2025 Panav Arpit Raaj <praajarpit@gmail.com>
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef POLKA__POLKA_NODE_HPP_
#define POLKA__POLKA_NODE_HPP_

#include <Eigen/Geometry>

#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "polka/types.hpp"
#include "polka/config/config_loader.hpp"
#include "polka/diag/diagnostics_reporter.hpp"
#include "polka/diag/drift_tracker.hpp"
#include "polka/diag/stat_counters.hpp"
#include "polka/input/source_adapter.hpp"
#include "polka/input/imu_buffer.hpp"
#include "polka/input/odom_buffer.hpp"
#include "polka/merge_engine/i_merge_engine.hpp"
#include "polka/output/output_pipeline.hpp"
#include "polka/output/scan_builder.hpp"
#include "polka/util/cloud_transport.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#if __has_include(<tf2_ros/buffer.hpp>)
#include <tf2_ros/buffer.hpp>
#else
#include <tf2_ros/buffer.h>  // older tf2_ros (Iron, early Humble)
#endif
#if __has_include(<tf2_ros/transform_listener.hpp>)
#include <tf2_ros/transform_listener.hpp>
#else
#include <tf2_ros/transform_listener.h>  // older tf2_ros (Iron, early Humble)
#endif

namespace polka
{

class PolkaNode : public rclcpp::Node
{
public:
  explicit PolkaNode(const rclcpp::NodeOptions & options);

private:
  // Everything owned per source, bundled so runtime add/remove can never skew
  // parallel indices. Order always follows source_names / config_.sources.
  // adapter == nullptr marks a "pending" source: declared in source_names but
  // its topic parameter is still empty; it activates on a later reconfigure.
  struct SourceSlot
  {
    std::unique_ptr<SourceAdapter> adapter;
    Eigen::Isometry3d last_good_transform = Eigen::Isometry3d::Identity();
    DriftTracker drift;
    StatWindow stats_window;
    std::chrono::steady_clock::time_point created_at{};
  };

  void output_callback();
  rclcpp::Time compute_output_stamp(const std::vector<rclcpp::Time> & stamps);
  // Convert each point's absolute Unix 'time' to a relative offset (seconds) from
  // the output header stamp, the convention deskewing consumers (e.g. GLIM) expect.
  void rebase_point_time(CloudT & cloud, const rclcpp::Time & stamp);
  // Serialize the merged cloud to a message, honouring point_timestamps.enabled
  // (drops the 'time' field when disabled, for a legacy x/y/z/intensity output).
  // The message is reused between ticks, so its buffer is allocated once.
  sensor_msgs::msg::PointCloud2 & to_cloud_msg(const CloudT & cloud);
  // Output cloud publisher: point_cloud_transport, or a plain publisher for
  // outputs.cloud.gpu_buffer, whose device memory transport plugins cannot read.
  void make_cloud_publisher(const CloudOutputConfig & c);
  void drop_cloud_publisher();
  bool has_cloud_publisher() const;
  // Whether building an output message can reach anyone: a subscriber now, or
  // (transient_local) one that joins later.
  bool cloud_wanted() const;
  bool scan_wanted() const;
  // Traffic stats for a cloud of 'count' points, the same whether or not it is sent.
  void record_cloud_output(size_t count);
  void publish_host_cloud(const sensor_msgs::msg::PointCloud2 & msg);
  // Publishes the GPU pipeline's last result from device memory (gpu_buffer).
  void publish_device_cloud(size_t count, const rclcpp::Time & stamp);
  void log_startup_banner() const;
  // One-shot check that the node clock and the incoming sensor stamps agree. Emits a
  // single actionable warning when they don't (the classic rosbag-without-sim-time or
  // sim-time-without-/clock misconfiguration), then latches via clock_diagnosed_.
  void diagnose_clock_health(const rclcpp::Time & now);

  // --- Two-phase runtime reconfiguration ---
  // Humble's on-set callback fires BEFORE the proposed values are committed to
  // parameter storage, so it can only validate (against the proposed list) and
  // must never apply. On success a zero-delay one-shot timer is armed; it runs
  // on the executor thread after the commit, re-reads committed storage and
  // applies the diff. This also serializes apply against output_callback().
  rcl_interfaces::msg::SetParametersResult validate_parameters(
    const std::vector<rclcpp::Parameter> & params);
  void schedule_apply();
  void apply_reconfigure();
  void rebuild_sources(
    const MergeConfig & old_config, const MergeConfig & new_config,
    std::vector<std::string> & changes);
  std::unique_ptr<SourceAdapter> make_adapter(
    const SourceConfig & sc, const MergeConfig & cfg);
  SourceAdapter::ImuGetter make_imu_getter(const MergeConfig & cfg);
  SourceAdapter::TwistGetter make_twist_getter(const MergeConfig & cfg);
  // Velocity of the output frame's origin, in it, from odometry over [from, to].
  Eigen::Vector3d output_velocity(const rclcpp::Time & from, const rclcpp::Time & to);
  // Pose of a source frame in the output frame at 'stamp', or the newest pose when
  // TF has not reached it. Throws tf2::TransformException on any other TF error.
  geometry_msgs::msg::TransformStamped mount_pose(
    const std::string & source_frame, const rclcpp::Time & stamp);
  DriftTracker::Config drift_config(
    const SourceConfig & sc, const DiagnosticsConfig & d) const;

  // --- Diagnostics ---
  void configure_diagnostics(const DiagnosticsConfig & d);
  void diag_callback();
  void mark_published();

  MergeConfig config_;

  // Input
  std::vector<SourceSlot> sources_;
  std::shared_ptr<ImuBuffer> global_imu_;
  std::shared_ptr<OdomBuffer> odom_;

  // Transform
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // Processing
  std::unique_ptr<IMergeEngine> merge_engine_;
  OutputPipeline output_pipeline_;
  ScanBuilder scan_builder_;

  // Output
  CloudPublisher cloud_pub_;
  sensor_msgs::msg::PointCloud2 cloud_msg_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr device_cloud_pub_;
  bool device_output_{false};  // outputs.cloud.gpu_buffer requested and usable
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::TimerBase::SharedPtr output_timer_;

  // Stale data buffering — ensures publishing at output_rate even without new data
  CloudT::Ptr last_cloud_;
  std::vector<float> last_scan_ranges_;
  rclcpp::Time last_cloud_stamp_;
  mutable std::mutex last_data_mutex_;

  // Set once diagnose_clock_health() has emitted its warning, so it stays quiet after.
  bool clock_diagnosed_{false};

  // Runtime reconfiguration.
  //
  // Thread-safety model: validate_parameters (parameter service), the apply
  // timer, output/diagnostics timers, and all subscriptions share the node's
  // default MutuallyExclusive callback group, so every mutation of sources_/
  // config_/publishers is serialized even under a multithreaded executor.
  // Unsupported: moving polka's callbacks into a Reentrant group, or calling
  // set_parameters() from a thread that is not spinning this node.
  ConfigLoader config_loader_;
  std::vector<std::string> source_names_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  rclcpp::TimerBase::SharedPtr apply_timer_;
  bool applying_{false};  // suppresses re-entrant validation while apply declares params
  uint64_t reconfig_count_{0};

  // Diagnostics
  std::unique_ptr<DiagnosticsReporter> diag_reporter_;
  rclcpp::TimerBase::SharedPtr diag_timer_;
  StatCounters cloud_out_counters_;
  StatCounters scan_out_counters_;
  StatWindow cloud_out_window_;
  StatWindow scan_out_window_;
  StatWindow imu_stat_window_;
  int64_t last_points_in_{-1};
  int64_t last_points_out_{-1};
  std::chrono::steady_clock::time_point start_steady_{};
  std::chrono::steady_clock::time_point last_publish_steady_{};
  bool ever_published_{false};
};

}  // namespace polka

#endif  // POLKA__POLKA_NODE_HPP_
