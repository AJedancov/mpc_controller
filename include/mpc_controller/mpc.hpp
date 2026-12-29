#include "mpc_controller/unicycle_model.hpp"
#include "mpc_controller/qp_problem.hpp"
#include "mpc_controller/parameter_manager.hpp"
#include <Eigen/Core>


#ifndef SYSTEM_MODELS_HPP_
#define SYSTEM_MODELS_HPP_

using State = Eigen::Vector3d; // (x, y, theta)
using Control = Eigen::Vector2d; // (v, w)

class MPC{
public:
  MPC();
  void configure(const Parameters* params);

  std::pair<double, double> compute_control(
    const State& X0,
    const Control& U0,
    const Eigen::VectorXd& path);

  Eigen::VectorXd get_optimal_trajectory();

private:
  const Parameters* params_;

  QPProblem qp_problem_;
  UnicycleModel system_model_;

  Eigen::VectorXd X0_;
  Eigen::VectorXd X_pred_;

  StateSpaceModel mpc_model_;

  Eigen::MatrixXd A_stacked_;
  Eigen::MatrixXd B_stacked_;

  Eigen::MatrixXd Q_;
  Eigen::MatrixXd Q_term_;
  Eigen::MatrixXd R_;

  Eigen::VectorXd lower_bound_constraints_;
  Eigen::VectorXd upper_bound_constraints_;

  Eigen::VectorXd u_optimal_;
  Eigen::VectorXd u_last_;

  void update_state(const State& X0, const Control& U0);
  void augment_model(
    StateSpaceModel& model,
    Eigen::VectorXd& X0,
    Eigen::VectorXd& u_prev);

  Eigen::MatrixXd stack_matrix_A(
    const Eigen::MatrixXd& A,
    const Eigen::MatrixXd& C,
    const Eigen::Index& factor);

  Eigen::MatrixXd stack_matrix_B(
    const Eigen::MatrixXd& A,
    const Eigen::MatrixXd& B,
    const Eigen::MatrixXd& C,
    const Eigen::Index& factor);

  Eigen::MatrixXd stack_weight_matrix(
    const Eigen::MatrixXd& matrix,
    const Eigen::Index& factor);

  Eigen::VectorXd propagate_system_state(
    const Eigen::MatrixXd& A,
    const Eigen::MatrixXd& B,
    const Eigen::VectorXd& x,
    const Eigen::VectorXd& u);

  void normalize_angles(
    Eigen::VectorXd& state_vector,
    const Eigen::Index& state_ordinal_number,
    const Eigen::Index& horizon);
};

#endif // SYSTEM_MODELS_HPP_
