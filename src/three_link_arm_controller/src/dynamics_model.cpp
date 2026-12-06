#include "three_link_arm_controller/dynamics_model.hpp"
#include <Eigen/Cholesky>
#include <array>
#include <cmath>
#include <stdexcept>
namespace three_link_arm_controller
{
namespace
{
constexpr double L1 = 0.5, L2 = 0.4;
constexpr double r1 = 0.25, r2 = 0.2, r3 = 0.2;
constexpr double m1 = 1.0, m2 = 0.8, m3 = 0.8;
constexpr double I1 = 0.02104, I2 = 0.01083, I3 = 0.01083;
}

// 初始化重力参数
DynamicsModel::DynamicsModel(double gravity): g_(gravity)
{
  if (!std::isfinite(g_)) { throw std::invalid_argument("Invalid gravity");}
}

// 计算三个连杆质心的平移雅可比
void DynamicsModel::center_of_mass_jacobians(
  const Vector3 & q,
  Jacobian & J1,
  Jacobian & J2,
  Jacobian & J3) const
{
  if (!q.allFinite()) { throw std::invalid_argument("Invalid joint position");}
  const double a = q(0);
  const double b = a + q(1);
  const double c = b + q(2);
  const double sa = std::sin(a);
  const double sb = std::sin(b);
  const double sc = std::sin(c);
  const double ca = std::cos(a);
  const double cb = std::cos(b);
  const double cc = std::cos(c);
  J1 << -r1*sa, 0.0, 0.0,
         r1*ca, 0.0, 0.0;
  J2 << -L1*sa-r2*sb, -r2*sb, 0.0,
         L1*ca+r2*cb,  r2*cb, 0.0;
  J3 << -L1*sa-L2*sb-r3*sc, -L2*sb-r3*sc, -r3*sc,
         L1*ca+L2*cb+r3*cc,  L2*cb+r3*cc,  r3*cc;
}

// 计算关节空间惯性矩阵
DynamicsModel::Matrix3 DynamicsModel::calculate_mass_matrix(
  const Vector3 & q) const
{
  Jacobian J1, J2, J3;
  center_of_mass_jacobians(q, J1, J2, J3);
  // 各连杆角速度雅可比的转置
  const Vector3 w1(1.0, 0.0, 0.0);
  const Vector3 w2(1.0, 1.0, 0.0);
  const Vector3 w3(1.0, 1.0, 1.0);
  // 各连杆平移动能与转动动能的贡献
  const Matrix3 M1 =
    m1*(J1.transpose()*J1) + I1*(w1*w1.transpose());
  const Matrix3 M2 =
    m2*(J2.transpose()*J2) + I2*(w2*w2.transpose());
  const Matrix3 M3 =
    m3*(J3.transpose()*J3) + I3*(w3*w3.transpose());
  return M1 + M2 + M3;
}

// 计算重力补偿力矩
DynamicsModel::Vector3 DynamicsModel::calculate_gravity(
  const Vector3 & q) const
{
  Jacobian J1, J2, J3;
  center_of_mass_jacobians(q, J1, J2, J3);
  // 当前URDF安装姿态下，重力沿局部-X方向
  const Eigen::Vector2d gravity(-g_, 0.0);
  return -(
    m1*(J1.transpose()*gravity) +
    m2*(J2.transpose()*gravity) +
    m3*(J3.transpose()*gravity)
  );
}

// 计算科里奥利与离心力矩
DynamicsModel::Vector3 DynamicsModel::calculate_velocity_term(
  const Vector3 & q,
  const Vector3 & dq,
  double epsilon) const
{
  if (
    !q.allFinite() ||
    !dq.allFinite() ||
    !std::isfinite(epsilon) ||
    epsilon <= 0.0
  ) { throw std::invalid_argument( "Invalid velocity term input");}

  // dM[k]表示惯性矩阵对第k个关节角的偏导
  std::array<Matrix3, 3> dM;
  // 中心差分计算惯性矩阵偏导
  for (int k = 0; k < 3; ++k) {
    Vector3 delta = Vector3::Zero();
    delta(k) = epsilon;
    dM[k] = (
      calculate_mass_matrix(q + delta) -
      calculate_mass_matrix(q - delta)
    ) / (2.0*epsilon);
  }

  Vector3 V = Vector3::Zero();
  // 根据Christoffel符号计算速度相关项
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      for (int k = 0; k < 3; ++k) {
        const double gamma = 0.5*(
          dM[k](i, j) +
          dM[j](i, k) -
          dM[i](j, k)
        );
        V(i) += gamma*dq(j)*dq(k);
      }
    }
  }
  return V;
}
// 逆动力学
DynamicsModel::Vector3 DynamicsModel::calculate_inverse_dynamics(
  const Vector3 & q,
  const Vector3 & dq,
  const Vector3 & ddq) const
{
  if (!ddq.allFinite()) {
    throw std::invalid_argument( "Invalid joint acceleration");
  }
  return
    calculate_mass_matrix(q)*ddq +
    calculate_velocity_term(q, dq) +
    calculate_gravity(q);
}

// 正动力学
DynamicsModel::Vector3 DynamicsModel::calculate_forward_dynamics(
  const Vector3 & q,
  const Vector3 & dq,
  const Vector3 & tau) const
{
  if (!tau.allFinite()) {
    throw std::invalid_argument( "Invalid joint torque");
  }

  const Matrix3 M = calculate_mass_matrix(q);
  const Vector3 rhs =
    tau -
    calculate_velocity_term(q, dq) -
    calculate_gravity(q);

  // 利用惯性矩阵的对称正定性质求解线性方程
  const Eigen::LDLT<Matrix3> solver(M);
  if (
    solver.info() != Eigen::Success ||
    !solver.isPositive()
  ) { throw std::runtime_error("Invalid mass matrix");}
  
  return solver.solve(rhs);
}

}  // namespace three_link_arm_controller