#include "mpc_controller/unicycle_model.hpp"


UnicycleModel::State UnicycleModel::step(
  const State& X_k0,
  const Control& U_k0,
  const double& dt)
{
  State X_k1;
  const double x = X_k0(0);
  const double y = X_k0(1);
  const double yaw = X_k0(2);
  const double linear_velocity = U_k0(0);
  const double angular_velocity = U_k0(1);
  X_k1 << x   + dt * linear_velocity * std::cos(yaw),
          y   + dt * linear_velocity * std::sin(yaw),
          yaw + dt * angular_velocity;
  return X_k1;
}


Eigen::VectorXd UnicycleModel::rollout(
  const State& X0,
  const Eigen::VectorXd& UN,
  const double& dt)
{
  const std::size_t prediction_horizon = UN.size() / U_dim;
  Eigen::VectorXd XN(X_dim * prediction_horizon);

  State X_k = X0;
  for (std::size_t k = 0; k < prediction_horizon; k++) {
    const Control U_k = UN.segment(k * U_dim, U_dim);
    X_k = step(X_k, U_k, dt);
    XN.segment(k * X_dim, X_dim) = X_k;
  }
  return XN;
}


StateSpaceModel UnicycleModel::linearize(
  const State& X0,
  const Control& U,
  const double& dt)
{
  Eigen::Matrix<double, X_dim, X_dim> A;
  const double yaw = X0(2);
  const double linear_velocity = U(0);
  const double a13 = -1 * linear_velocity * std::sin(yaw) * dt;
  const double a23 = linear_velocity * std::cos(yaw) * dt;
  A << 1.0, 0.0, a13,
       0.0, 1.0, a23,
       0.0, 0.0, 1.0;
  linear_model_.setA(A);

  Eigen::Matrix<double, X_dim, U_dim> B;
  const double b11 = std::cos(yaw) * dt;
  const double b21 = std::sin(yaw) * dt;
  B << b11, 0.0,
       b21, 0.0,
       0.0, dt;
  linear_model_.setB(B);
  return linear_model_;
}
