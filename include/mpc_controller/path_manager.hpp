#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.hpp"

#include "mpc_controller/parameter_manager.hpp"
#include <Eigen/Core>


#ifndef PATH_MANAGER_HPP_
#define PATH_MANAGER_HPP_


class PathManager{
public:

  void configure(
  rclcpp_lifecycle::LifecycleNode::WeakPtr parent,
  const Parameters* params,
  std::shared_ptr<tf2_ros::Buffer> tf_buffer);

  void setGlobalPath(const nav_msgs::msg::Path& global_path);
  nav_msgs::msg::Path getGlobalPath() {return global_path_;};

  void transformPath(
    const nav_msgs::msg::Path& in_path,
    nav_msgs::msg::Path& out_path,
    const std::string& frame_id,
    const double& transform_tolerance);

  nav_msgs::msg::Path computeReferencePath(const geometry_msgs::msg::PoseStamped& robot_pose);
  void publishOptimalTrajectory(const nav_msgs::msg::Path& predicted_state);
  void publishReferencePath(const nav_msgs::msg::Path& reference_path);

  nav_msgs::msg::Path convertEigenVectorToPathMsg(
    const Eigen::VectorXd& reference_path,
    const std::string& frame_id);

  Eigen::VectorXd convertPathMsgToEigenVector(
    const nav_msgs::msg::Path& path_msg);

private:
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  nav_msgs::msg::Path global_path_;
  nav_msgs::msg::Path reference_path_;
  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  const Parameters* params_;
  
  std::shared_ptr<rclcpp::Publisher<geometry_msgs::msg::PoseStamped>> projection_point_publisher_;
  std::shared_ptr<rclcpp::Publisher<nav_msgs::msg::Path>> reference_path_publisher_;
  std::shared_ptr<rclcpp::Publisher<nav_msgs::msg::Path>> optimal_trajectory_publisher_;

  int waypoints_num_;

  int findReferenceWaypointIndex(
    const nav_msgs::msg::Path& path,
    const geometry_msgs::msg::PoseStamped& robot_pose);

  geometry_msgs::msg::PoseStamped findProjectionPoint(
    const nav_msgs::msg::Path& path,
    const geometry_msgs::msg::PoseStamped& robot_pose, int ref_wp_idx);
  
  template<typename TypeT>
  inline TypeT lerp(TypeT first_point, TypeT second_point, TypeT ratio){
    return first_point + ratio * (second_point - first_point);
  }

  inline std::array<double, 2> getVectorFromPoints(
    const geometry_msgs::msg::Point& begin,
    const geometry_msgs::msg::Point& end)
  {
    return std::array<double, 2> {end.x - begin.x, end.y - begin.y};
  }

};
#endif  //PATH_MANAGER_HPP_