#include "three_link_arm_controller/osqp_solver_wrapper.hpp"
#include <osqp.h>
#include <algorithm>
#include <stdexcept>
#include <vector>

namespace three_link_arm_controller
{
struct OSQPSolverWrapper::Impl
{
  int n;
  int m;
  OSQPWorkspace * work = nullptr;
  // CSC稀疏矩阵存储
  std::vector<c_float> P_x, A_x;
  std::vector<c_int> P_i, P_p;
  std::vector<c_int> A_i, A_p;
  // QP向量及热启动缓冲区
  std::vector<c_float> f, lower, upper;
  std::vector<c_float> x_start, y_start;
  csc P_csc{};
  csc A_csc{};
  explicit Impl(int variables, int constraints)
  : n(variables), m(constraints)
  {
    if (n <= 0 || m <= 0) {
      throw std::invalid_argument( "Invalid QP dimensions");
    }
    // P仅存储上三角，包括显式零元素
    P_x.resize(n*(n + 1)/2, 0.0);
    P_i.resize(P_x.size());
    P_p.resize(n + 1);
    // A预留完整矩阵结构
    A_x.resize(m*n, 0.0);
    A_i.resize(A_x.size());
    A_p.resize(n + 1);
    f.resize(n, 0.0);
    lower.resize(m, -1.0);
    upper.resize(m, 1.0);
    x_start.resize(n, 0.0);
    y_start.resize(m, 0.0);
    // 初始化P为单位矩阵
    c_int index = 0;
    for (int col = 0; col < n; ++col) {
      P_p[col] = index;
      for (int row = 0; row <= col; ++row) {
        P_i[index] = row;
        P_x[index] =
          row == col ? 1.0 : 0.0;
        ++index;
      }
    }
    P_p[n] = index;
    // 初始化A的CSC结构
    index = 0;
    for (int col = 0; col < n; ++col) {
      A_p[col] = index;
      for (int row = 0; row < m; ++row) {
        A_i[index] = row;
        A_x[index] =
          row == col ? 1.0 : 0.0;
        ++index;
      }
    }

    A_p[n] = index;
    // 绑定CSC矩阵数据
    P_csc.m = n;
    P_csc.n = n;
    P_csc.nzmax = P_x.size();
    P_csc.x = P_x.data();
    P_csc.i = P_i.data();
    P_csc.p = P_p.data();
    P_csc.nz = -1;

    A_csc.m = m;
    A_csc.n = n;
    A_csc.nzmax = A_x.size();
    A_csc.x = A_x.data();
    A_csc.i = A_i.data();
    A_csc.p = A_p.data();
    A_csc.nz = -1;

    OSQPData data{};

    data.n = n;
    data.m = m;
    data.P = &P_csc;
    data.A = &A_csc;
    data.q = f.data();
    data.l = lower.data();
    data.u = upper.data();

    OSQPSettings settings{};

    osqp_set_default_settings(&settings);

    // 第一版保持Python求解参数
    settings.verbose = 0;
    settings.eps_abs = 1e-6;
    settings.eps_rel = 1e-6;
    settings.max_iter = 20000;
    settings.polish = 1;
    settings.adaptive_rho = 1;
    settings.warm_start = 1;

    // 仅在初始化阶段创建工作空间
    const c_int flag = osqp_setup( &work, &data, &settings);
    if (flag != 0 || work == nullptr) {
      if (work != nullptr) {
        osqp_cleanup(work);
        work = nullptr;
      }
      throw std::runtime_error(
        "OSQP initialization failed");
    }
  }
  ~Impl()
  {
    if (work != nullptr) { osqp_cleanup(work);}
  }
};

OSQPSolverWrapper::OSQPSolverWrapper(
  int variables,
  int constraints)
: impl_(std::make_unique<Impl>(
    variables, constraints))
{
}

OSQPSolverWrapper::~OSQPSolverWrapper() = default;

OSQPSolverWrapper::Status OSQPSolverWrapper::solve(
  const Eigen::Ref<const Eigen::MatrixXd> & P,
  const Eigen::Ref<const Eigen::VectorXd> & f,
  const Eigen::Ref<const Eigen::MatrixXd> & A,
  const Eigen::Ref<const Eigen::VectorXd> & lower,
  const Eigen::Ref<const Eigen::VectorXd> & upper,
  const Eigen::Ref<const Eigen::VectorXd> & warm_start,
  Eigen::Ref<Eigen::VectorXd> solution)
{
  auto & s = *impl_;
  // 检查矩阵和向量维度
  if (
    P.rows() != s.n ||
    P.cols() != s.n ||
    A.rows() != s.m ||
    A.cols() != s.n ||
    f.size() != s.n ||
    lower.size() != s.m ||
    upper.size() != s.m ||
    warm_start.size() != s.n ||
    solution.size() != s.n
  ) {
    return Status::Failed;
  }

  // 检查输入数值
  if (
    !P.allFinite() ||
    !A.allFinite() ||
    !f.allFinite() ||
    !lower.allFinite() ||
    !upper.allFinite() ||
    !warm_start.allFinite() ||
    (lower.array() > upper.array()).any()
  ) {
    return Status::Failed;
  }

  // 更新P的上三角数值
  c_int index = 0;

  for (int col = 0; col < s.n; ++col) {
    for (int row = 0; row <= col; ++row) {
      s.P_x[index++] = P(row, col);
    }
  }

  // 更新A的数值
  index = 0;
  for (int col = 0; col < s.n; ++col) {
    for (int row = 0; row < s.m; ++row) {
      s.A_x[index++] = A(row, col);
    }
  }

  // 更新向量缓冲区
  for (int i = 0; i < s.n; ++i) {
    s.f[i] = f(i);
    s.x_start[i] = warm_start(i);
  }

  for (int i = 0; i < s.m; ++i) {
    s.lower[i] = lower(i);
    s.upper[i] = upper(i);
  }

  // 不继承上一次求解的对偶变量
  std::fill(
    s.y_start.begin(),
    s.y_start.end(),
    0.0
  );

  // 更新问题，不重新创建工作空间
  if (osqp_update_P_A(
      s.work,
      s.P_x.data(),
      nullptr,
      static_cast<c_int>(s.P_x.size()),
      s.A_x.data(),
      nullptr,
      static_cast<c_int>(s.A_x.size())
    ) != 0)
  {
    return Status::Failed;
  }

  if (osqp_update_lin_cost(
      s.work, s.f.data()) != 0)
  {
    return Status::Failed;
  }

  if (osqp_update_bounds(
      s.work,
      s.lower.data(),
      s.upper.data()) != 0)
  {
    return Status::Failed;
  }

  // 使用原始力矩限幅结果作为初始值
  if (osqp_warm_start(
      s.work,
      s.x_start.data(),
      s.y_start.data()) != 0)
  {
    return Status::Failed;
  }

  // 求解QP
  if (osqp_solve(s.work) != 0) {
    return Status::Failed;
  }

  const c_int status =
    s.work->info->status_val;

  if (status == OSQP_PRIMAL_INFEASIBLE) {
    return Status::PrimalInfeasible;
  }

  if (
    status ==
    OSQP_PRIMAL_INFEASIBLE_INACCURATE
  ) {
    return Status::PrimalInfeasibleInaccurate;
  }

  // 与Python一致，仅接受SOLVED
  if (
    status != OSQP_SOLVED ||
    s.work->solution == nullptr ||
    s.work->solution->x == nullptr
  ) {
    return Status::Failed;
  }

  for (int i = 0; i < s.n; ++i) {
    solution(i) = s.work->solution->x[i];
  }

  if (!solution.allFinite()) {
    return Status::Failed;
  }

  return Status::Solved;
}

}  // namespace three_link_arm_controller