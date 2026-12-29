#include <Eigen/Core>
#include "mpc_controller/state_space_model.hpp"


#ifndef UNICYCLE_MODEL_
#define UNICYCLE_MODEL_


class UnicycleModel {
public:
  static constexpr unsigned int X_dim = 3;
  static constexpr unsigned int U_dim = 2;
  static constexpr unsigned int Y_dim = X_dim;

  UnicycleModel()
    : linear_model_(X_dim, U_dim, Y_dim) {}

  using State = Eigen::Vector<double, X_dim>;
  using Control = Eigen::Vector<double, U_dim>;

  State step(const State& X_k0, const Control& U_k0, const double& dt);
  StateSpaceModel linearize(const State& X0, const Control& U, const double& dt);
  Eigen::VectorXd rollout(const State& X0, const Eigen::VectorXd& UN, const double& dt);

private:
  StateSpaceModel linear_model_;
};

#endif  //UNICYCLE_MODEL_
