#include "mpc_controller/mpc_controller.hpp"


namespace mpc_controller
{

void MPCController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
  std::string name,
  const std::shared_ptr<tf2_ros::Buffer> tf_buffer,
  const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  (void) costmap_ros;

  node_ = parent.lock();
  clock_ = node_->get_clock();
  tf_buffer_ = tf_buffer;
  plugin_name_ = name;

  parameters_manager_.configure(parent, name);
  params_ = parameters_manager_.get_parameters();
  path_manager_.configure(parent, params_, tf_buffer_);
  mpc_.configure(params_);
}

void MPCController::cleanup(){}

void MPCController::activate(){}

void MPCController::deactivate(){}

void MPCController::setSpeedLimit(const double &speed_limit, const bool &percentage){
  (void) speed_limit;
  (void) percentage;
}

void MPCController::setPlan(const nav_msgs::msg::Path& path){
  path_manager_.set_global_path(path);
}

geometry_msgs::msg::TwistStamped MPCController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped& robot_pose,
  const geometry_msgs::msg::Twist& robot_velocity,
  nav2_core::GoalChecker* /*goal_checker*/)
{

  nav_msgs::msg::Path reference_path = path_manager_.compute_reference_path(robot_pose);
  Eigen::VectorXd X_ref = path_manager_.convert_path_msg_to_eigen_vector(reference_path);

  const State X0 {
    robot_pose.pose.position.x,
    robot_pose.pose.position.y,
    tf2::getYaw(robot_pose.pose.orientation)
  };

  const Control U0 {
   robot_velocity.linear.x,
   robot_velocity.angular.z
  };

  auto [cmd_lin_vel, cmd_ang_vel] = mpc_.compute_control(X0, U0, X_ref);

  geometry_msgs::msg::TwistStamped cmd_vel;
  cmd_vel.header = robot_pose.header;
  cmd_vel.twist.linear.x = cmd_lin_vel;
  cmd_vel.twist.angular.z = cmd_ang_vel;

  path_manager_.publish_reference_path(reference_path);

  Eigen::VectorXd optimal_trajectory = mpc_.get_optimal_trajectory();
  nav_msgs::msg::Path optimal_trajectory_msg = path_manager_.convert_eigen_vector_to_path_msg(
    optimal_trajectory, robot_pose.header.frame_id);
  path_manager_.publish_optimal_trajectory(optimal_trajectory_msg);

  return cmd_vel;
}


} // namespace mpc_controller

// Register this controller as a nav2_core plugin
PLUGINLIB_EXPORT_CLASS(mpc_controller::MPCController, nav2_core::Controller)
