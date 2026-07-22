#pragma once

// Pure-Eigen geometry conversions — no ROS, no tf dependency.
// Ported from ff_ros_interface/Conversions.h, tf calls replaced with Eigen.

#include <Eigen/Dense>
#include <cmath>

namespace mlio::conversion {

// ---------------------------------------------------------------------------
// Rotation helpers
// ---------------------------------------------------------------------------

inline Eigen::Matrix3d rpyToR(const Eigen::Vector3d& rpy) {
    const double r = rpy(0), p = rpy(1), y = rpy(2);
    return (Eigen::AngleAxisd(y, Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(p, Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(r, Eigen::Vector3d::UnitX()))
               .toRotationMatrix();
}

inline void matrix4dToRPY(const Eigen::Matrix4d& T,
                           double& roll, double& pitch, double& yaw) {
    const Eigen::Quaterniond q(T.block<3, 3>(0, 0));
    roll  = std::atan2(2.0 * (q.w() * q.x() + q.y() * q.z()),
                       1.0 - 2.0 * (q.x() * q.x() + q.y() * q.y()));
    pitch = std::asin(std::clamp(2.0 * (q.w() * q.y() - q.z() * q.x()), -1.0, 1.0));
    yaw   = std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
                       1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
}

// ---------------------------------------------------------------------------
// 4x4 transform helpers
// ---------------------------------------------------------------------------

inline Eigen::Matrix4d rpyxyzToMatrix4d(double x, double y, double z,
                                         double roll, double pitch, double yaw) {
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T.block<3, 3>(0, 0) = rpyToR({roll, pitch, yaw});
    T(0, 3) = x;
    T(1, 3) = y;
    T(2, 3) = z;
    return T;
}

// Reorder pose covariance from [rot, trans] to [trans, rot] (ROS convention)
inline Eigen::Matrix<double, 6, 6> reorderCovariancePoseToRos(
    const Eigen::Matrix<double, 6, 6>& cov_rot_trans) {
    Eigen::Matrix<double, 6, 6> out;
    out.block<3, 3>(0, 0) = cov_rot_trans.block<3, 3>(3, 3); // trans-trans
    out.block<3, 3>(3, 3) = cov_rot_trans.block<3, 3>(0, 0); // rot-rot
    out.block<3, 3>(0, 3) = cov_rot_trans.block<3, 3>(0, 3);
    out.block<3, 3>(3, 0) = cov_rot_trans.block<3, 3>(3, 0);
    return out;
}

} // namespace mlio::conversion
