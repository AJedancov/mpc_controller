#include "mpc_controller/unicycle_model.hpp"


UnicycleModel::State UnicycleModel::step(
  const State& X_k0,
  const Control& U_k0,
  const double& dt)
{
  State X_k1;
  X_k1 << X_k0(0) + dt * U_k0(0) * std::cos(X_k0(2)),
          X_k0(1) + dt * U_k0(0) * std::sin(X_k0(2)),
          X_k0(2) + dt * U_k0(1);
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
