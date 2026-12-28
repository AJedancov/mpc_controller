#include "mpc_controller/path_manager.hpp"


void PathManager::configure(
  rclcpp_lifecycle::LifecycleNode::WeakPtr parent,
  const Parameters* params,
  std::shared_ptr<tf2_ros::Buffer> tf_buffer)
{
  node_ = parent.lock();
  clock_ = node_->get_clock();
  params_ = params;
  tf_buffer_ = tf_buffer;

  projection_point_publisher_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(
    "projection_point",
    10);
  reference_path_publisher_ = node_->create_publisher<nav_msgs::msg::Path>(
    "reference_path",
    10);
  optimal_trajectory_publisher_ = node_->create_publisher<nav_msgs::msg::Path>(
    "optimal_trajectory",
    10);
}


void PathManager::set_global_path(const nav_msgs::msg::Path &global_path){
  global_path_ = global_path;
  waypoints_num_ = global_path_.poses.size();
}


void PathManager::transform_path(
  const nav_msgs::msg::Path& in_path,
  nav_msgs::msg::Path& out_path,
  const std::string& frame_id,
  const double& transform_tolerance)
{
  out_path.header.frame_id = frame_id;
  out_path.header.stamp = in_path.header.stamp;

  out_path.poses.reserve(in_path.poses.size());
  for (const auto& in_path_pose : in_path.poses){
    geometry_msgs::msg::PoseStamped out_path_pose;

    out_path_pose.header.frame_id = frame_id;
    out_path_pose.header.stamp = in_path_pose.header.stamp;

    tf_buffer_->transform(
      in_path_pose, out_path_pose, frame_id,
      tf2::durationFromSec(transform_tolerance));
    out_path.poses.push_back(out_path_pose);
  }
}


nav_msgs::msg::Path PathManager::compute_reference_path(
  const geometry_msgs::msg::PoseStamped& robot_pose)
{
  nav_msgs::msg::Path path_in_odom_frame;
  transform_path(
    global_path_, path_in_odom_frame,
    robot_pose.header.frame_id,
    params_->transform_tolerance
  );

  std::size_t ref_wp_idx = find_reference_waypoint_index(path_in_odom_frame, robot_pose);

  auto projection_point = find_projection_point(path_in_odom_frame, robot_pose, ref_wp_idx);
  projection_point_publisher_->publish(projection_point);

  double arc_len_predict = params_->max_lin_vel * params_->dt;
  double arc_len_predict_total = arc_len_predict * params_->prediction_horizon;

  nav_msgs::msg::Path pruned_path; // prunePath(ref_wp_idx, projection_point)
  pruned_path.header = path_in_odom_frame.header;
  pruned_path.poses.push_back(projection_point);

  std::vector<double> arc_len_path_cum;
  arc_len_path_cum.push_back(0.0);
  std::size_t wp_idx = ref_wp_idx;
  while(arc_len_path_cum.back() < arc_len_predict_total && wp_idx < waypoints_num_ - 1){
    double dx, dy;
    if(wp_idx == ref_wp_idx){
      dx = path_in_odom_frame.poses[wp_idx + 1].pose.position.x - projection_point.pose.position.x;
      dy = path_in_odom_frame.poses[wp_idx + 1].pose.position.y - projection_point.pose.position.y;
    }else{
      dx = path_in_odom_frame.poses[wp_idx + 1].pose.position.x - path_in_odom_frame.poses[wp_idx].pose.position.x;
      dy = path_in_odom_frame.poses[wp_idx + 1].pose.position.y - path_in_odom_frame.poses[wp_idx].pose.position.y;
    }
    arc_len_path_cum.push_back(arc_len_path_cum.back() + std::hypot(dx, dy));
    pruned_path.poses.push_back(path_in_odom_frame.poses[wp_idx + 1]);
    wp_idx++;
  }

  double arc_len_path_total = arc_len_path_cum.back();

  bool reached_last_waypoint = false;
  if(arc_len_predict_total > arc_len_path_total){
    arc_len_predict = arc_len_path_total / params_->prediction_horizon;
    reached_last_waypoint = true;
  }

  std::vector<double> arc_len_predict_cum(params_->prediction_horizon + 1, 0.0);
  for(std::size_t i = 1; i < arc_len_predict_cum.size(); i++){
    arc_len_predict_cum[i] =  arc_len_predict_cum[i - 1] + arc_len_predict;
  }

  std::vector<double> x_refs;
  std::vector<double> y_refs;
  std::size_t arc_len_path_idx = 1;
  std::size_t arc_len_predict_idx = 1;

  while(arc_len_predict_idx < static_cast<std::size_t>(params_->prediction_horizon) + 1){

    while(arc_len_path_cum[arc_len_path_idx] < arc_len_predict_cum[arc_len_predict_idx]
      && arc_len_path_idx < arc_len_path_cum.size() - 1)
    {
      arc_len_path_idx++;
    }

    double ratio = (arc_len_predict_cum[arc_len_predict_idx] - arc_len_path_cum[arc_len_path_idx - 1]) /
      (arc_len_path_cum[arc_len_path_idx] - arc_len_path_cum[arc_len_path_idx - 1]);

    double x_k0 = pruned_path.poses[arc_len_path_idx - 1].pose.position.x;
    double x_k1 = pruned_path.poses[arc_len_path_idx].pose.position.x;
    double x_ref = lerp(x_k0, x_k1, ratio);
    x_refs.push_back(x_ref);

    double y_k0 = pruned_path.poses[arc_len_path_idx - 1].pose.position.y;
    double y_k1 = pruned_path.poses[arc_len_path_idx].pose.position.y;
    double y_ref = lerp(y_k0, y_k1, ratio);
    y_refs.push_back(y_ref);

    arc_len_predict_idx++;
  }


  std::vector<double> theta_refs;
  theta_refs.reserve(x_refs.size());

  for(std::size_t i = 0; i < static_cast<std::size_t>(params_->prediction_horizon) - 1; i++){
    double dx_ref = 0.0;
    double dy_ref = 0.0;
    dx_ref = x_refs[i + 1] - x_refs[i];
    dy_ref = y_refs[i + 1] - y_refs[i];
    theta_refs.push_back(std::atan2(dy_ref, dx_ref));
  }

  // Orientation of the last reference point
  if(reached_last_waypoint || params_->prediction_horizon == 1){
    theta_refs.push_back(tf2::getYaw(pruned_path.poses.back().pose.orientation));
  }else{
    theta_refs.push_back(theta_refs.back());
  }

  // Transform Reference path (odom) into Robot frame (base_frame)
  reference_path_.header.frame_id = robot_pose.header.frame_id;
  reference_path_.header.stamp = clock_->now();
  reference_path_.poses.resize(params_->prediction_horizon);
  tf2::Quaternion q;
  for(std::size_t i = 0; i < static_cast<std::size_t>(params_->prediction_horizon); i++){
    reference_path_.poses[i].pose.position.x = x_refs[i];
    reference_path_.poses[i].pose.position.y = y_refs[i];
    q.setRPY(0, 0, theta_refs[i]);
    reference_path_.poses[i].pose.orientation = tf2::toMsg(q);
  }

  return reference_path_;
}


int PathManager::find_reference_waypoint_index(
  const nav_msgs::msg::Path& path,
  const geometry_msgs::msg::PoseStamped& robot_pose)
{
  std::size_t ref_wp_idx = 0;
  double ref_wp_dist = std::numeric_limits<double>::max();
  for(std::size_t i = 0; i < waypoints_num_ - 1; i++){

    std::array<double, 2> v_rob = get_vector_from_points(
      path.poses[i].pose.position,
      robot_pose.pose.position);

    std::array<double, 2> v_wps = get_vector_from_points(
      path.poses[i].pose.position,
      path.poses[i + 1].pose.position);

    // Determine direction of robot relative to path
    double ip_rob = std::inner_product(v_rob.begin(), v_rob.end(), v_wps.begin(), 0.0);

    double dx = robot_pose.pose.position.x - path.poses[i].pose.position.x;
    double dy = robot_pose.pose.position.y - path.poses[i].pose.position.y;
    double hypot = std::hypot(dx, dy);
    if (hypot < ref_wp_dist && ip_rob >= 0){
      ref_wp_dist = hypot;
      ref_wp_idx = i;
    }
  }
  return ref_wp_idx;
}


geometry_msgs::msg::PoseStamped
PathManager::find_projection_point(
  const nav_msgs::msg::Path& path,
  const geometry_msgs::msg::PoseStamped& robot_pose,
  std::size_t ref_wp_idx)
{
  geometry_msgs::msg::PoseStamped projection_point;
  projection_point.header.frame_id = path.header.frame_id;
  projection_point.header.stamp = clock_->now();

  std::array<double, 2> v_rob = get_vector_from_points(
    path.poses[ref_wp_idx].pose.position,
    robot_pose.pose.position);

  std::array<double, 2> v_wps = get_vector_from_points(
    path.poses[ref_wp_idx].pose.position,
    path.poses[ref_wp_idx + 1].pose.position);

  double ip_rob = std::inner_product(v_rob.begin(), v_rob.end(), v_wps.begin(), 0.0);
  double ip_wp = std::inner_product(v_wps.begin(), v_wps.end(), v_wps.begin(), 0.0);
  double ratio = ip_rob / ip_wp;
  double x_gp_i0 = path.poses[ref_wp_idx].pose.position.x;
  double y_gp_i0 = path.poses[ref_wp_idx].pose.position.y;
  double x_gp_i1 = path.poses[ref_wp_idx + 1].pose.position.x;
  double y_gp_i1 = path.poses[ref_wp_idx + 1].pose.position.y;

  projection_point.pose.position.x = lerp(x_gp_i0, x_gp_i1, ratio);
  projection_point.pose.position.y = lerp(y_gp_i0, y_gp_i1, ratio);
  projection_point.pose.position.z = 0;

  return projection_point;
}


void PathManager::publish_optimal_trajectory(
  const nav_msgs::msg::Path& optimal_trajectory)
{
  optimal_trajectory_publisher_->publish(optimal_trajectory);
}


void PathManager::publish_reference_path(
  const nav_msgs::msg::Path& reference_path)
{
  reference_path_publisher_->publish(reference_path);
}


nav_msgs::msg::Path
PathManager::convert_eigen_vector_to_path_msg(
  const Eigen::VectorXd& path,
  const std::string& frame_id)
{
  nav_msgs::msg::Path path_msg;
  path_msg.poses.resize(params_->prediction_horizon);
  path_msg.header.frame_id = frame_id;
  path_msg.header.stamp = clock_->now();
  tf2::Quaternion q;

  for(std::size_t i = 0; i < static_cast<std::size_t>(params_->prediction_horizon); i++){
    path_msg.poses[i].header.frame_id = frame_id;
    path_msg.poses[i].header.stamp = clock_->now();
    path_msg.poses[i].pose.position.x = path[i * params_->nx];
    path_msg.poses[i].pose.position.y = path[i * params_->nx + 1];
    q.setRPY(0, 0, path[i * params_->nx + 2]);
    path_msg.poses[i].pose.orientation = tf2::toMsg(q);
  }
  return path_msg;
}


Eigen::VectorXd
PathManager::convert_path_msg_to_eigen_vector(
  const nav_msgs::msg::Path& path_msg)
{
  Eigen::VectorXd path;
  path.resize(params_->prediction_horizon * params_->nx);
  for(Eigen::Index i = 0; i < params_->prediction_horizon; i++){
    path.segment(i * params_->nx, params_->nx) <<
      path_msg.poses[i].pose.position.x,
      path_msg.poses[i].pose.position.y,
      tf2::getYaw(path_msg.poses[i].pose.orientation);
  }
  return path;
}
