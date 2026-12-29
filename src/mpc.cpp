#include "mpc_controller/mpc.hpp"

MPC::MPC()
  : mpc_model_(system_model_.X_dim, system_model_.Y_dim, system_model_.Y_dim) {}


void MPC::configure(const Parameters* params)
{
  params_ = params;

  qp_problem_.configure(params_);

  X0_.resize(params_->nx);
  X_pred_.resize(params_->prediction_horizon * params_->nx);

  A_stacked_.resize(params_->prediction_horizon * params_->ny, params_->nx);
  B_stacked_.resize(params_->prediction_horizon * params_->ny,
    params_->prediction_horizon * params_->nu);

  Q_.resize(params_->ny, params_->ny);
  Q_term_.resize(params_->ny, params_->ny);
  R_.resize(params_->nu, params_->nu);

  lower_bound_constraints_.resize(params_->nu);
  upper_bound_constraints_.resize(params_->nu);

  u_optimal_.resize(params_->prediction_horizon * params_->nu);

  u_last_.resize(params_->prediction_horizon * params_->nu);
  u_last_.setZero();
}


void MPC::update_state(const State& X0, const Control& U0)
{
  X0_.resize(params_->nx);
  X0_ = X0;

  auto lin_model = system_model_.linearize(X0, U0, params_->dt);
  mpc_model_.setA(lin_model.A());
  mpc_model_.setB(lin_model.B());
  mpc_model_.setC(lin_model.C());

  std::vector<double> q = params_->state_weights_diag;
  std::vector<double> q_term = params_->state_weights_term_diag;
  std::vector<double> r = params_->control_weights_diag;
  Q_ = Eigen::Map<Eigen::VectorXd>(q.data(), q.size()).asDiagonal();
  Q_term_ = Eigen::Map<Eigen::VectorXd>(q_term.data(), q_term.size()).asDiagonal();
  R_ = Eigen::Map<Eigen::VectorXd>(r.data(), r.size()).asDiagonal();

  lower_bound_constraints_ << params_->min_lin_vel, params_->min_ang_vel;
  upper_bound_constraints_ << params_->max_lin_vel, params_->max_ang_vel;

  if(params_->use_input_increment){
    // === Input increment model ===
    // [x_k+1] = [A B]*[x_k  ]+[B]*delta_u
    // [u_k]     [0 I] [u_k-1] [I]
    //
    // y_k = [C 0]*[x_k  ]
    //             [u_K-1]

    Eigen::Index A_rows = mpc_model_.A().rows();
    Eigen::Index A_cols = mpc_model_.A().cols();
    Eigen::Index B_rows_number = mpc_model_.B().rows();
    Eigen::Index B_cols = mpc_model_.B().cols();
    Eigen::MatrixXd A_augmented(A_rows + B_cols, A_cols + B_cols);
    A_augmented.setZero();
    A_augmented.block(0, 0, A_rows, A_cols) = mpc_model_.A();
    A_augmented.block(0, A_cols, B_rows_number, B_cols) = mpc_model_.B();
    A_augmented.block(A_rows, A_cols, B_cols, B_cols).setIdentity();

    Eigen::MatrixXd B_augmented(B_rows_number + B_cols, B_cols);
    B_augmented.setZero();
    B_augmented.block(0, 0, B_rows_number, B_cols) = mpc_model_.B();
    B_augmented.block(B_rows_number, 0, B_cols, B_cols).setIdentity();

    Eigen::Index C_rows = mpc_model_.C().rows();
    Eigen::Index C_cols = mpc_model_.C().cols();
    Eigen::MatrixXd C_augmented(C_rows, C_cols + B_cols);
    C_augmented.setZero();
    C_augmented.block(0, 0, C_rows, C_cols) = mpc_model_.C();

    Eigen::VectorXd X_augmented(params_->nx + params_->nu);
    X_augmented.segment(0, params_->nx) = X0_;
    X_augmented.segment(params_->nx, params_->nu) << u_last_[0], u_last_[1];

    mpc_model_.setA(A_augmented);
    mpc_model_.setB(B_augmented);
    mpc_model_.setC(C_augmented);
    X0_ = X_augmented;
  }
}


std::pair<double, double> MPC::compute_control(
  const State& X0,
  const Control& U0,
  const Eigen::VectorXd& X_ref)
{
  update_state(X0, U0);

  // =======================
  // === System stacking ===
  // =======================
  A_stacked_ = stack_matrix_A(mpc_model_.A(), mpc_model_.C(), params_->prediction_horizon);
  B_stacked_ = stack_matrix_B(mpc_model_.A(), mpc_model_.B(), mpc_model_.C(), params_->prediction_horizon);

  Eigen::MatrixXd Q_stacked = stack_weight_matrix(Q_, params_->prediction_horizon);
  Eigen::MatrixXd R_stacked = stack_weight_matrix(R_, params_->prediction_horizon);

  int predict_step = params_->prediction_horizon - 1;
  Q_stacked.block(
    predict_step * Q_.rows(), predict_step * Q_.cols(),
    Q_.rows(), Q_.cols()) = Q_term_;


  Eigen::VectorXd lower_bound_stacked = lower_bound_constraints_.replicate(params_->prediction_horizon, 1);
  Eigen::VectorXd upper_bound_stacked = upper_bound_constraints_.replicate(params_->prediction_horizon, 1);

  if(params_->use_input_increment){
    lower_bound_stacked -= u_last_;
    upper_bound_stacked -= u_last_;
  }

  // ==================
  // === QP problem ===
  // ==================
  Eigen::VectorXd state_error = A_stacked_ * X0_ - X_ref;
  int state_ordinal_number = 2;
  normalize_angles(state_error, state_ordinal_number, params_->prediction_horizon);

  qp_problem_.update(
    B_stacked_,
    state_error,
    Q_stacked,
    R_stacked,
    lower_bound_stacked,
    upper_bound_stacked);

  Eigen::VectorXd qp_optimal_solution = qp_problem_.solve();

  if(params_->use_input_increment){
    // To get current control u_k from control increment delta_u: u_k = u_k-1 + delta_u
    u_optimal_ = u_last_ + qp_optimal_solution;
    u_last_ = u_optimal_;
  }
  else{
    u_optimal_ = qp_optimal_solution;
  }

  X_pred_ = system_model_.rollout(X0_, u_optimal_, params_->dt);

  // Apply only first control input
  double cmd_lin_vel = u_optimal_[0];
  double cmd_ang_vel = u_optimal_[1];

  return {cmd_lin_vel, cmd_ang_vel};
}


Eigen::MatrixXd MPC::stack_matrix_A(
  const Eigen::MatrixXd& A,
  const Eigen::MatrixXd& C,
  const Eigen::Index& horizon)
{
  Eigen::Index A_rows = A.rows();
  Eigen::Index A_cols = A.cols();
  Eigen::Index C_rows = C.rows();
  Eigen::MatrixXd A_pow(A_rows, A_cols);
  A_pow << A;

  Eigen::MatrixXd A_blk(horizon * C_rows, A_cols);
  A_blk.setZero();
  for(Eigen::Index predict_step = 0; predict_step < horizon; predict_step++){
    A_blk.middleRows(predict_step * C_rows, C_rows) = C * A_pow;
    A_pow *= A;
  }
  return A_blk;
}


Eigen::MatrixXd MPC::stack_matrix_B(
  const Eigen::MatrixXd& A,
  const Eigen::MatrixXd& B,
  const Eigen::MatrixXd& C,
  const Eigen::Index& horizon)
{
  Eigen::Index A_rows = A.rows();
  Eigen::Index A_cols = A.cols();
  Eigen::Index C_rows = C.rows();
  Eigen::MatrixXd A_pow(A_rows, A_cols);
  A_pow.setZero();

  Eigen::Index B_cols = B.cols();
  Eigen::MatrixXd B_blk(
    horizon * C_rows,
    horizon * B_cols);
  B_blk.setZero();
  for(Eigen::Index state_step = 0; state_step < horizon; state_step++){
    A_pow.setIdentity(A_rows, A_cols);
    for(Eigen::Index predict_step = 0; predict_step < horizon - state_step; predict_step++){
      B_blk.block(
        (predict_step + state_step) * C_rows, state_step * B_cols,
        C_rows, B_cols) = C * A_pow * B;
      A_pow *= A;
    }
  }
  return B_blk;
}


Eigen::MatrixXd MPC::stack_weight_matrix(
  const Eigen::MatrixXd& matrix,
  const Eigen::Index& horizon)
{
  Eigen::Index matrix_rows = matrix.rows();
  Eigen::Index matrix_cols = matrix.cols();
  Eigen::MatrixXd matrix_blk(horizon * matrix_rows, horizon * matrix_cols);
  matrix_blk.setZero();
  for(Eigen::Index predict_step = 0; predict_step < horizon; predict_step++){
    matrix_blk.block(
      predict_step * matrix_rows, predict_step * matrix_cols,
      matrix_rows, matrix_cols) = matrix;
  }
  return matrix_blk;
}


Eigen::VectorXd MPC::propagate_system_state(
  const Eigen::MatrixXd& A,
  const Eigen::MatrixXd& B,
  const Eigen::VectorXd& x,
  const Eigen::VectorXd& u)
{
  return A * x + B * u;
}


Eigen::VectorXd MPC::get_optimal_trajectory(){
  return X_pred_;
}


void MPC::normalize_angles(
  Eigen::VectorXd& state_vector,
  const Eigen::Index& state_ordinal_number,
  const Eigen::Index& horizon)
{
  Eigen::Index state_vector_size = state_vector.rows() / horizon;
  for(Eigen::Index predict_step = 0; predict_step < horizon; predict_step++){
    double& angle = state_vector[predict_step * state_vector_size + state_ordinal_number];
    if(angle > M_PI){
      angle -= 2 * M_PI;
    }
    if(angle < -M_PI){
      angle += 2 * M_PI;
    }
  }
}
