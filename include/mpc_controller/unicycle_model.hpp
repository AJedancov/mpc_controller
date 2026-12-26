#include <Eigen/Core>


#ifndef UNICYCLE_MODEL_
#define UNICYCLE_MODEL_


class UnicycleModel {
public:
  static constexpr unsigned int X_dim = 3;
  static constexpr unsigned int U_dim = 2;

  using State = Eigen::Vector<double, X_dim>;
  using Control = Eigen::Vector<double, U_dim>;

  State step(const State& X_k0, const Control& U_k0, const double& dt);
  Eigen::VectorXd rollout(const State& X0, const Eigen::VectorXd& UN, const double& dt);
};

#endif  //UNICYCLE_MODEL_
