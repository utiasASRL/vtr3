// Copyright 2021, Autonomous Space Robotics Lab (ASRL)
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

/**
 * \file cache.hpp
 * \author Yuchen Wu, Autonomous Space Robotics Lab (ASRL)
 */
#pragma once

#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/imu.hpp"

#include <opencv2/core.hpp>

#include "vtr_lidar/data_types/costmap.hpp"
#include "vtr_lidar/data_types/intensity_feature_map.hpp"
#include "vtr_lidar/data_types/intensity_features.hpp"
#include "vtr_lidar/data_types/point.hpp"
#include "vtr_lidar/data_types/pointmap.hpp"
#include "vtr_tactic/cache.hpp"
#include "vtr_tactic/types.hpp"

namespace vtr {
namespace lidar {

struct LidarQueryCache : virtual public tactic::QueryCache {
  PTR_TYPEDEFS(LidarQueryCache);

  // input
  tactic::Cache<const sensor_msgs::msg::PointCloud2> pointcloud_msg;  // ros
  tactic::Cache<const Eigen::MatrixXd> points;  // alternative input non-ros
  tactic::Cache<const tactic::EdgeTransform> T_s_r;

  // gyro input
  tactic::Cache<const tactic::EdgeTransform> T_s_r_gyro;
  tactic::Cache<std::vector<sensor_msgs::msg::Imu>> gyro_msgs;
  tactic::Cache<Eigen::Vector3d> gyro_bias;
  tactic::Cache<Eigen::Vector3d> init_gyro_bias; // katya to do: need better way to initialize gyro_bias

  // wheel input
  tactic::Cache<const tactic::EdgeTransform> T_s_r_wheel;
  tactic::Cache<std::vector<std::pair<rclcpp::Time, double>>> wheel_meas;

  // preprocessing
  tactic::Cache<const pcl::PointCloud<PointWithInfo>> raw_point_cloud;
  /// Unfiltered point cloud (full hardware grid, for intensity image creation)
  tactic::Cache<const pcl::PointCloud<PointWithInfo>> unfiltered_point_cloud;
  tactic::Cache<const pcl::PointCloud<PointWithInfo>> preprocessed_point_cloud;
  tactic::Cache<const pcl::PointCloud<PointWithInfo>> doppler_preprocessed_point_cloud;
  tactic::Cache<const pcl::PointCloud<PointWithInfo>> nn_point_cloud;

  // ===== Intensity Image Visual Features =====
  /// Intensity image (CV_8U) generated from lidar point cloud
  tactic::Cache<cv::Mat> intensity_image;
  /// Range image (CV_32F) for back-projection
  tactic::Cache<cv::Mat> range_image;
  /// Maps pixel (row,col) → index into unfiltered_point_cloud (-1 if empty)
  tactic::Cache<cv::Mat> pixel_to_point_index;
  /// Current frame ORB features
  tactic::Cache<IntensityFeatures> live_intensity_features;
  /// Features of the last successful scan, in the sensor frame at that scan's
  /// stamp (persists across frames for tracking)
  tactic::Cache<std::shared_ptr<IntensityFeatures>> prev_intensity_features;
  /// Robot pose (T_r_m, odometry map frame) at the stamp of
  /// prev_intensity_features (persists across frames with them)
  tactic::Cache<lgmath::se3::Transformation> T_r_m_prev_features;
  /// Live features motion-undistorted to the scan stamp (sensor frame, the
  /// frame of undistorted_point_cloud, paired with T_r_m_odo), produced by
  /// odometry on success for the visual map maintenance module and the LIV
  /// localization (which uses live_intensity_features when it is not set)
  tactic::Cache<IntensityFeatures> undistorted_intensity_features;
  /// For every feature of undistorted_intensity_features, the index of the
  /// landmark of sliding_feature_map_odo that odometry matched it to
  /// (mutual nearest neighbour + MD-RANSAC inlier), -1 = none
  tactic::Cache<std::vector<int>> feature_matched_landmark;
  /// Sliding visual landmark map for odometry (odometry map frame)
  tactic::Cache<IntensityFeatureMap> sliding_feature_map_odo;

  // odometry & mapping
  tactic::Cache<const pcl::PointCloud<PointWithInfo>> undistorted_point_cloud;
#if false  /// store raw point cloud
  tactic::Cache<const pcl::PointCloud<PointWithInfo>> undistorted_raw_point_cloud;
#endif
  tactic::Cache<PointMap<PointWithInfo>> sliding_map_odo;
  tactic::Cache<tactic::EdgeTransform> T_r_m_odo;
  tactic::Cache<Eigen::Matrix<double, 6, 1>> w_m_r_in_r_odo;

  tactic::Cache<lgmath::se3::Transformation> T_r_m_odo_prior;
  tactic::Cache<Eigen::Matrix<double, 6, 1>> w_m_r_in_r_odo_prior;
  tactic::Cache<Eigen::Matrix<double, 12, 12>> cov_prior;
  tactic::Cache<int64_t> timestamp_prior;

  // localization
  tactic::Cache<const PointMap<PointWithInfo>> submap_loc;
  tactic::Cache<const bool> submap_loc_changed;
  tactic::Cache<const tactic::EdgeTransform> T_v_m_loc;
  /// Merged visual landmark submap recalled from the teach graph
  tactic::Cache<const IntensityFeatureMap> feature_map_loc;
  /// Transform from the feature submap's map frame to the vid_loc vertex frame
  tactic::Cache<const tactic::EdgeTransform> T_v_m_feature_loc;

  // intra exp merging async
  tactic::Cache<const tactic::VertexId> intra_exp_merging_async;

  // dynamic detection async
  tactic::Cache<const tactic::VertexId> dynamic_detection_async;

  // inter exp merging async (priv, curr, T_priv_curr)
  tactic::Cache<const std::tuple<tactic::VertexId, tactic::VertexId,
                                 tactic::EdgeTransform>>
      inter_exp_merging_async;
};

struct LidarOutputCache : virtual public tactic::OutputCache {
  PTR_TYPEDEFS(LidarOutputCache);

  tactic::LockableCache<BaseCostMap> change_detection_costmap;
  tactic::LockableCache<BaseCostMap> ground_extraction_costmap;
  tactic::LockableCache<BaseCostMap> obstacle_detection_costmap;
  tactic::LockableCache<BaseCostMap> terrain_assessment_costmap;
  tactic::LockableCache<BaseCostMap> safe_corridor_costmap;
};

}  // namespace lidar
}  // namespace vtr