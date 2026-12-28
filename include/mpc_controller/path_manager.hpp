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

  void set_global_path(const nav_msgs::msg::Path& global_path);
  nav_msgs::msg::Path get_global_path() {return global_path_;};

  void transform_path(
    const nav_msgs::msg::Path& in_path,
    nav_msgs::msg::Path& out_path,
    const std::string& frame_id,
    const double& transform_tolerance);

  nav_msgs::msg::Path compute_reference_path(const geometry_msgs::msg::PoseStamped& robot_pose);
  void publish_optimal_trajectory(const nav_msgs::msg::Path& predicted_state);
  void publish_reference_path(const nav_msgs::msg::Path& reference_path);

  nav_msgs::msg::Path convert_eigen_vector_to_path_msg(
    const Eigen::VectorXd& reference_path,
    const std::string& frame_id);

  Eigen::VectorXd convert_path_msg_to_eigen_vector(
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

  std::size_t waypoints_num_;

  int find_reference_waypoint_index(
    const nav_msgs::msg::Path& path,
    const geometry_msgs::msg::PoseStamped& robot_pose);

  geometry_msgs::msg::PoseStamped find_projection_point(
    const nav_msgs::msg::Path& path,
    const geometry_msgs::msg::PoseStamped& robot_pose, std::size_t ref_wp_idx);

  template<typename TypeT>
  inline TypeT lerp(TypeT first_point, TypeT second_point, TypeT ratio){
    return first_point + ratio * (second_point - first_point);
  }

  inline std::array<double, 2> get_vector_from_points(
    const geometry_msgs::msg::Point& begin,
    const geometry_msgs::msg::Point& end)
  {
    return std::array<double, 2> {end.x - begin.x, end.y - begin.y};
  }

};
#endif  //PATH_MANAGER_HPP_
