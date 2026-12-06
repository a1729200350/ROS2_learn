#include "three_link_arm_controller/operational_space_kinematics.hpp"
#include <Eigen/SVD>
#include <cmath>
namespace three_link_arm_controller
{
OperationalSpaceKinematics::OperationalSpaceKinematics(double L1, double L2, double L3)
: L1_(L1), L2_(L2), L3_(L3)
{

}

// 正运动学
OperationalSpaceKinematics::Vector2
OperationalSpaceKinematics::forward_kinematics( const Vector3 & q) const
{
  const double a = q(0);
  const double b = a + q(1);
  const double c = b + q(2);
  return Vector2(
    L1_*std::cos(a) + L2_*std::cos(b) + L3_*std::cos(c),
    L1_*std::sin(a) + L2_*std::sin(b) + L3_*std::sin(c));
}

// 平面平移雅可比矩阵
OperationalSpaceKinematics::Jacobian
OperationalSpaceKinematics::jacobian(
  const Vector3 & q) const
{
  const double a = q(0);
  const double b = a + q(1);
  const double c = b + q(2);
  const double s1 = L1_*std::sin(a);
  const double s2 = L2_*std::sin(b);
  const double s3 = L3_*std::sin(c);
  const double c1 = L1_*std::cos(a);
  const double c2 = L2_*std::cos(b);
  const double c3 = L3_*std::cos(c);
  Jacobian J;
  J << -s1-s2-s3, -s2-s3, -s3,
       c1+c2+c3,  c2+c3,  c3;
  return J;
}

// 雅可比矩阵时间导数
OperationalSpaceKinematics::Jacobian
OperationalSpaceKinematics::jacobian_dot(const Vector3 & q,const Vector3 & dq) const
{
  const double a = q(0);
  const double b = a + q(1);
  const double c = b + q(2);
  const double da = dq(0);
  const double db = da + dq(1);
  const double dc = db + dq(2);
  const double c1 = L1_*std::cos(a)*da;
  const double c2 = L2_*std::cos(b)*db;
  const double c3 = L3_*std::cos(c)*dc;
  const double s1 = L1_*std::sin(a)*da;
  const double s2 = L2_*std::sin(b)*db;
  const double s3 = L3_*std::sin(c)*dc;
  Jacobian J_dot;
  J_dot << -c1-c2-c3, -c2-c3, -c3,
           -s1-s2-s3, -s2-s3, -s3;
  return J_dot;
}

// 末端任务空间速度
OperationalSpaceKinematics::Vector2
OperationalSpaceKinematics::task_velocity(const Vector3 & q, const Vector3 & dq) const
{
  return jacobian(q)*dq;
}
// 末端任务空间加速度
OperationalSpaceKinematics::Vector2
OperationalSpaceKinematics::task_acceleration(
  const Vector3 & q,
  const Vector3 & dq,
  const Vector3 & ddq) const
{
  return jacobian(q)*ddq + jacobian_dot(q, dq)*dq;
}
// 最小奇异值
double OperationalSpaceKinematics::min_sigma(const Vector3 & q) const
{
  const Eigen::JacobiSVD<Jacobian> svd(jacobian(q));
  return svd.singularValues()(1);
}

}  // namespace three_link_arm_controller