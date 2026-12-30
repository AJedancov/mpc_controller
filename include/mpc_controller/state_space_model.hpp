#include <Eigen/Core>


#ifndef STATE_SPACE_MODEL_HPP_
#define STATE_SPACE_MODEL_HPP_


class StateSpaceModel{
public:
  StateSpaceModel(
    Eigen::Index X_dim,
    Eigen::Index U_dim,
    Eigen::Index Y_dim)
  : A(Eigen::MatrixXd::Zero(X_dim, X_dim)),
    B(Eigen::MatrixXd::Zero(X_dim, U_dim)),
    C(Eigen::MatrixXd::Identity(Y_dim, X_dim))
  {
    validate();
  }

  Eigen::MatrixXd A;
  Eigen::MatrixXd B;
  Eigen::MatrixXd C;

  void validate() const {
    if (A.rows() != A.cols())
      throw std::invalid_argument("A must be square");
    if (B.rows() != A.rows())
      throw std::invalid_argument("B must have as many rows as A");
    if (C.cols() != A.rows())
      throw std::invalid_argument("C must have as many columns as A rows");
  }
};


#endif  // STATE_SPACE_MODEL_HPP_
