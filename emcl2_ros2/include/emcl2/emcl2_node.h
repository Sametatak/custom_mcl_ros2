// SPDX-FileCopyrightText: 2022 Ryuichi Ueda ryuichiueda@gmail.com
// SPDX-License-Identifier: LGPL-3.0-or-later
// CAUTION: Some lines came from amcl (LGPL).

#ifndef EMCL2__EMCL2_NODE_H_
#define EMCL2__EMCL2_NODE_H_

#include "emcl2/ExpResetMcl2.h"
#include "emcl2/LikelihoodFieldMap.h"
#include "emcl2/OdomModel.h"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/time.hpp>

#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_srvs/srv/empty.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <memory>
#include <string>

namespace emcl2
{
class EMcl2Node : public rclcpp::Node
{
      public:
	EMcl2Node();
	~EMcl2Node();

	void loop(void);
	int getOdomFreq(void);

      private:
	std::shared_ptr<ExpResetMcl2> pf_;

	rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr particlecloud_pub_;
	rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
	rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr alpha_pub_;
	rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
	  reset_penalty_marker_pub_;
	rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_scan_sub_;
	rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
	  initial_pose_sub_;
	rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
	rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr localization_lock_sub_;
	rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr icp_score_sub_;

	// ros::ServiceServer global_loc_srv_;
	rclcpp::Service<std_srvs::srv::Empty>::SharedPtr global_loc_srv_;
	rclcpp::Time scan_time_stamp_;

	std::string footprint_frame_id_;
	std::string global_frame_id_;
	std::string odom_frame_id_;
	std::string scan_frame_id_;
	std::string base_frame_id_;

	std::shared_ptr<tf2_ros::TransformBroadcaster> tfb_;
	std::shared_ptr<tf2_ros::TransformListener> tfl_;
	std::shared_ptr<tf2_ros::Buffer> tf_;

	tf2::Transform latest_tf_;
	tf2::Transform best_tf_;
	tf2::Transform locked_tf_;
	rclcpp::Time best_tf_stamp_;

	rclcpp::Clock ros_clock_;

	int odom_freq_;
	bool init_pf_;
	bool init_request_;
	bool initialpose_receive_;
	bool simple_reset_request_;
	bool scan_receive_;
	bool map_receive_;
	double init_x_, init_y_, init_t_;
	double transform_tolerance_;
	bool reset_penalty_enabled_;
	double reset_penalty_radius_;
	double reset_penalty_lateral_radius_;
	double reset_penalty_yaw_radius_;
	double reset_penalty_factor_;
	double reset_penalty_min_acceptance_;
	int reset_penalty_max_zones_;
	bool reset_penalty_marker_enabled_;
	std::string reset_penalty_marker_topic_;
	double reset_penalty_marker_z_;
	double reset_penalty_marker_alpha_;
	bool reset_penalty_clear_on_localized_;
	bool localization_tf_lock_enabled_;
	bool localization_tf_locked_;
	bool best_tf_initialized_;
	bool pause_filter_when_localized_;
	bool filter_paused_logged_;
	std::string localization_tf_lock_topic_;
	std::string icp_score_topic_;
	double last_icp_score_;
	double best_transform_quality_;
	double best_transform_icp_weight_;
	double best_transform_alpha_weight_;
	double best_transform_min_icp_;
	double best_transform_min_alpha_;
	double best_transform_max_age_sec_;

	void publishPose(
	  double x, double y, double t, double x_dev, double y_dev, double t_dev, double xy_cov,
	  double yt_cov, double tx_cov);
	void publishOdomFrame(double x, double y, double t);
	void publishLockedOdomFrame(void);
	void publishParticles(void);
	void publishResetPenaltyMarkers(void);
	void maybeUpdateBestTransform(void);
	void resetBestTransform(void);
	bool bestTransformIsFresh(void) const;
	bool getOdomPose(double & x, double & y, double & yaw);	 // same name is found in amcl
	bool getLidarPose(double & x, double & y, double & yaw, bool & inv);
	void receiveMap(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg);

	void declareParameter();

	void initCommunication(void);
	void initTF();
	void initPF(void);
	std::shared_ptr<LikelihoodFieldMap> initMap(void);
	std::shared_ptr<OdomModel> initOdometry(void);

	nav_msgs::msg::OccupancyGrid map_;

	void cbScan(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg);
	// bool cbSimpleReset(std_srvs::Empty::Request & req, std_srvs::Empty::Response & res);
	bool cbSimpleReset(
	  const std_srvs::srv::Empty::Request::ConstSharedPtr,
	  std_srvs::srv::Empty::Response::SharedPtr);
	void initialPoseReceived(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr
				   msg);  // same name is found in amcl
	void localizationLockReceived(const std_msgs::msg::Bool::ConstSharedPtr msg);
	void icpScoreReceived(const std_msgs::msg::Float32::ConstSharedPtr msg);
};

}  // namespace emcl2

#endif	// EMCL2__EMCL2_NODE_H_
