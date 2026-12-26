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

  void configure(const Parameters* params);

  std::pair<double, double> computeControl(
    const State& X0,
    const Control& U0,
    const Eigen::VectorXd& path);

  Eigen::VectorXd getOptimalTrajectory();

private:
  const Parameters* params_;

  QPProblem qp_problem_;
  UnicycleModel model_;

  Eigen::VectorXd X0_;
  Eigen::VectorXd X_pred_;

  Eigen::MatrixXd A_;
  Eigen::MatrixXd B_;
  Eigen::MatrixXd C_;

  Eigen::MatrixXd A_stacked_;
  Eigen::MatrixXd B_stacked_;

  Eigen::MatrixXd Q_;
  Eigen::MatrixXd Q_term_;
  Eigen::MatrixXd R_;

  Eigen::VectorXd lower_bound_constraints_;
  Eigen::VectorXd upper_bound_constraints_;

  Eigen::VectorXd u_optimal_;
  Eigen::VectorXd u_last_;

  void updateState(const State& X0, const Control& U0);

  Eigen::MatrixXd stackMatrixA(
    const Eigen::MatrixXd& A,
    const Eigen::MatrixXd& C,
    const int& factor);

  Eigen::MatrixXd stackMatrixB(
    const Eigen::MatrixXd& A,
    const Eigen::MatrixXd& B,
    const Eigen::MatrixXd& C,
    const int& factor);

  Eigen::MatrixXd stackWeightMatrix(
    const Eigen::MatrixXd& matrix,
    const int& factor);

  Eigen::VectorXd propagateSystemState(
    const Eigen::MatrixXd& A,
    const Eigen::MatrixXd& B,
    const Eigen::VectorXd& x,
    const Eigen::VectorXd& u);

  void normalizeAngles(
    Eigen::VectorXd& state_vector,
    const int& state_ordinal_number,
    const int& horizon);
};

#endif // SYSTEM_MODELS_HPP_
