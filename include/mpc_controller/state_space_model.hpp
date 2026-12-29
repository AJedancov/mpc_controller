#include <Eigen/Core>


#ifndef STATE_SPACE_MODEL_HPP_
#define STATE_SPACE_MODEL_HPP_


class StateSpaceModel {
public:
  StateSpaceModel (const Eigen::Index X_dim, const Eigen::Index U_dim, const Eigen::Index Y_dim) {
    A_ = Eigen::MatrixXd::Zero(X_dim, X_dim);
    B_ = Eigen::MatrixXd::Zero(X_dim, U_dim);
    C_ = Eigen::MatrixXd::Identity(Y_dim, X_dim);
    validate();
  }

  void setA(Eigen::MatrixXd A) { A_ = std::move(A); validate(); }
  void setB(Eigen::MatrixXd B) { B_ = std::move(B); validate(); }
  void setC(Eigen::MatrixXd C) { C_ = std::move(C); validate(); }
  void set(
    Eigen::MatrixXd A,
    Eigen::MatrixXd B,
    Eigen::MatrixXd C)
  {
    A_ = std::move(A);
    B_ = std::move(B);
    C_ = std::move(C);
    validate();
  }


  const Eigen::MatrixXd& A() const { return A_; }
  const Eigen::MatrixXd& B() const { return B_; }
  const Eigen::MatrixXd& C() const { return C_; }

private:
  Eigen::MatrixXd A_;
  Eigen::MatrixXd B_;
  Eigen::MatrixXd C_;

  void validate() {
    if (A_.rows() != A_.cols())
      throw std::invalid_argument("A must be square");
    if (B_.rows() != A_.rows())
      throw std::invalid_argument("B must have as many rows as A");
    if (C_.cols() != A_.rows())
      throw std::invalid_argument("C must have as many columns as A rows");
  }
};


#endif  // STATE_SPACE_MODEL_HPP_
