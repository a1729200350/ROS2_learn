#pragma once
#include <Eigen/Core>
namespace three_link_arm_controller
{
class OperationalSpaceKinematics
{
  public:
    using Vector2 = Eigen::Vector2d;
    using Vector3 = Eigen::Vector3d;
    using Jacobian = Eigen::Matrix<double, 2, 3>;
    explicit OperationalSpaceKinematics( double L1 = 0.5, double L2 = 0.4, double L3 = 0.4);
    Vector2 forward_kinematics(const Vector3 & q) const;
    Jacobian jacobian(const Vector3 & q) const;
    Jacobian jacobian_dot(const Vector3 & q,const Vector3 & dq) const;
    Vector2 task_velocity(const Vector3 & q, const Vector3 & dq) const;
    Vector2 task_acceleration( const Vector3 & q, const Vector3 & dq, const Vector3 & ddq) const;
    double min_sigma( const Vector3 & q) const;

  private:
    double L1_;
    double L2_;
    double L3_;
};

}  // namespace three_link_arm_controller