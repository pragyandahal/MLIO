#pragma once

#include <Eigen/Dense>
#include <string>
#include <vector>

namespace mlio {

// ---------------------------------------------------------------------------
// Input measurement types (replace sensor_msgs/*)
// ---------------------------------------------------------------------------

struct ImuMeasurement {
    double timestamp;          // seconds
    Eigen::Vector3d acc;       // linear acceleration  [m/s^2], body frame
    Eigen::Vector3d gyro;      // angular velocity     [rad/s], body frame
};

struct LidarFrame {
    double timestamp;                       // seconds (scan end time)
    std::string frame_id;                   // e.g. "lidar_front"
    std::vector<Eigen::Vector3d> points;    // Nx3 in sensor frame
};

struct GnssMeasurement {
    double timestamp;          // seconds
    double latitude;           // [deg]
    double longitude;          // [deg]
    double altitude;           // [m]
    Eigen::Vector3d cov_xyz;   // diagonal of 3x3 position covariance [m^2]
};

struct WheelSpeed {
    double timestamp;          // seconds
    double speed;              // forward speed [m/s]
};

// ---------------------------------------------------------------------------
// Output state (replaces nav_msgs/Odometry + custom bias topics)
// ---------------------------------------------------------------------------

struct StateOutput {
    double timestamp;                       // seconds

    // IMU-propagated / predicted pose in odom frame (odom → imu)
    Eigen::Matrix4d T_odom_imu = Eigen::Matrix4d::Identity();
    // Latest GTSAM-optimized pose in odom frame (may lag the prediction)
    Eigen::Matrix4d T_odom_imu_opt = Eigen::Matrix4d::Identity();
    // Pose in map frame   (map  → imu)
    Eigen::Matrix4d T_map_imu  = Eigen::Matrix4d::Identity();
    // True once at least one GTSAM optimize cycle has produced a pose
    bool has_optimized = false;

    Eigen::Vector3d velocity   = Eigen::Vector3d::Zero();   // linear  [m/s]
    Eigen::Vector3d angular_vel= Eigen::Vector3d::Zero();   // angular [rad/s]

    Eigen::Vector3d acc_bias   = Eigen::Vector3d::Zero();   // [m/s^2]
    Eigen::Vector3d gyro_bias  = Eigen::Vector3d::Zero();   // [rad/s]

    Eigen::Matrix<double, 6, 6> cov_pose = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 6> cov_vel  = Eigen::Matrix<double, 6, 6>::Zero();
};

// Fired after each LiDAR frame is registered (for debug visualization).
struct ScanOutput {
    double timestamp = 0.0;
    std::string frame_id;
    // Registered scan in the odom frame (downsampled keypoints used by ICP)
    std::vector<Eigen::Vector3d> points_odom;
    // LiDAR odometry pose that registered this scan (odom → lidar)
    Eigen::Matrix4d T_odom_lidar = Eigen::Matrix4d::Identity();
    // Corresponding IMU pose used/produced by this registration (odom → imu)
    Eigen::Matrix4d T_odom_imu = Eigen::Matrix4d::Identity();
};

} // namespace mlio
