#include "dual_arm_tool_qp/core.hpp"

#include <Eigen/SVD>
#include <algorithm>

namespace dual_arm_tool_qp {

void QpController::refinePosture(SolveResult &out, const Eigen::MatrixXd &tool,
                                 const Eigen::MatrixXd &grasp,
                                 const Eigen::VectorXd &reference,
                                 const Eigen::VectorXd &physical_q,
                                 const Eigen::VectorXd &lower,
                                 const Eigen::VectorXd &upper) const {
  using proxsuite::proxqp::dense::QP;
  using proxsuite::proxqp::QPSolverOutput;
  const int n = robot_.variables();
  const int arms = n - shared_count_;
  const Eigen::VectorXd primary = out.velocity;
  Eigen::MatrixXd task(tool.rows() + grasp.rows(), n);
  task << tool, grasp;
  const Eigen::JacobiSVD<Eigen::MatrixXd> svd(task, Eigen::ComputeFullV);
  const int freedom = n - svd.rank();
  out.posture_stage = 1;
  if (freedom == 0) {
    out.posture_stage = 3;
    return;
  }
  const Eigen::MatrixXd basis = svd.matrixV().rightCols(freedom);
  // A failed refinement retains the last certified level.
  constexpr double tolerance = 1e-6;
  auto certified = [&](const Eigen::VectorXd &velocity, const Eigen::VectorXd &lo,
                       const Eigen::VectorXd &hi) {
    return velocity.allFinite() && (velocity.array() >= lo.array() - tolerance).all() &&
        (velocity.array() <= hi.array() + tolerance).all() &&
        (task * (velocity - primary)).lpNorm<Eigen::Infinity>() <= tolerance;
  };
  Eigen::VectorXd preserved_lower = lower, preserved_upper = upper;
  if (avoidance_weight_ > 0.) {
    Eigen::VectorXd arm_lower(arms), arm_upper(arms);
    for (int i = 0; i < arms; ++i) {
      const int j = shared_count_ + i;
      // Slack keeps this feasible even when the tool pose prevents inward motion.
      const double lo = robot_.lowerLimits()[j] + avoidance_margin_;
      const double hi = robot_.upperLimits()[j] - avoidance_margin_;
      arm_lower[i] = std::clamp(config_.damper_gain * (lo - std::min(reference[j], physical_q[j])),
                               lower[j], upper[j]);
      arm_upper[i] = std::clamp(config_.damper_gain * (hi - std::max(reference[j], physical_q[j])),
                               lower[j], upper[j]);
    }
    // Minimize the worst miss across both sides of every arm joint so a
    // severely constrained joint cannot be traded for several easier ones.
    const int variables = freedom + 1;
    Eigen::MatrixXd h = Eigen::MatrixXd::Identity(variables, variables) * config_.regularization;
    h(freedom, freedom) = avoidance_weight_;
    Eigen::MatrixXd c = Eigen::MatrixXd::Zero(n + 2 * arms, variables);
    c.topLeftCorner(n, freedom) = basis;
    c.block(n, 0, arms, freedom) = -basis.bottomRows(arms);
    c.bottomLeftCorner(arms, freedom) = basis.bottomRows(arms);
    c.col(freedom).tail(2 * arms).setConstant(-1.);
    Eigen::VectorXd lo = Eigen::VectorXd::Constant(n + 2 * arms, -1e20);
    Eigen::VectorXd hi(n + 2 * arms);
    lo.head(n) = lower - primary;
    hi << upper - primary, primary.tail(arms) - arm_lower, arm_upper - primary.tail(arms);
    Eigen::VectorXd box_lo = Eigen::VectorXd::Constant(variables, -1e20);
    box_lo[freedom] = 0.;
    QP<double> qp(variables, 0, c.rows(), true);
    qp.settings.eps_abs = 1e-8;
    qp.settings.compute_timings = true;
    qp.init(h, Eigen::VectorXd::Zero(variables), proxsuite::nullopt, proxsuite::nullopt,
            c, lo, hi, box_lo, Eigen::VectorXd::Constant(variables, 1e20));
    qp.solve();
    out.solve_time_us += qp.results.info.solve_time;
    const Eigen::VectorXd velocity = primary + basis * qp.results.x.head(freedom);
    const Eigen::VectorXd bounded = velocity.cwiseMax(lower).cwiseMin(upper);
    if (qp.results.info.status != QPSolverOutput::PROXQP_SOLVED ||
        !certified(velocity, lower, upper) || !certified(bounded, lower, upper))
      return;
    out.velocity = bounded;
    // Waist and posture may only improve each attained arm-side violation.
    preserved_lower.tail(arms) = arm_lower.cwiseMin(bounded.tail(arms));
    preserved_upper.tail(arms) = arm_upper.cwiseMax(bounded.tail(arms));
  }
  out.posture_stage = 2;
  Eigen::VectorXd weight = Eigen::VectorXd::Constant(n, config_.regularization);
  Eigen::VectorXd target = Eigen::VectorXd::Zero(n);
  weight.tail(arms).array() += config_.posture_weight;
  target.tail(arms) = config_.posture_weight * config_.posture_gain *
      (nominal_.tail(arms) - reference.tail(arms));
  if (have_shared_targets_) {
    weight.head(shared_count_).array() += config_.shared_target_weight;
    target.head(shared_count_) = config_.shared_target_weight * config_.shared_target_gain *
        (shared_targets_ - reference.head(shared_count_));
  }
  weight.head(shared_count_).array() += config_.shared_motion_weight;
  const Eigen::VectorXd arm_solution = out.velocity;
  const Eigen::MatrixXd h = basis.transpose() * weight.asDiagonal() * basis;
  const Eigen::VectorXd g = basis.transpose() * (weight.cwiseProduct(arm_solution) - target);
  QP<double> qp(freedom, 0, n);
  qp.settings.eps_abs = 1e-8;
  qp.settings.compute_timings = true;
  qp.init(h, g, proxsuite::nullopt, proxsuite::nullopt, basis,
          preserved_lower - arm_solution, preserved_upper - arm_solution);
  qp.solve();
  out.solve_time_us += qp.results.info.solve_time;
  const Eigen::VectorXd velocity = arm_solution + basis * qp.results.x;
  const Eigen::VectorXd bounded = velocity.cwiseMax(lower).cwiseMin(upper);
  if (qp.results.info.status == QPSolverOutput::PROXQP_SOLVED &&
      certified(velocity, preserved_lower, preserved_upper) &&
      certified(bounded, preserved_lower, preserved_upper)) {
    out.velocity = bounded;
    out.posture_stage = 3;
  }
}

}  // namespace dual_arm_tool_qp
