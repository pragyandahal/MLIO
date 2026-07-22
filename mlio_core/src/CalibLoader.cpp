#include "mlio_core/CalibLoader.h"
#include "mlio_core/Conversions.h"

#include <yaml-cpp/yaml.h>
#include <stdexcept>
#include <iostream>

namespace mlio {

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

Eigen::Matrix4d CalibLoader::vec6ToMatrix(const std::vector<double>& v) {
    if (v.size() != 6)
        throw std::runtime_error("CalibLoader: T_xxx entry must have exactly 6 elements [x y z roll pitch yaw]");
    return conversion::rpyxyzToMatrix4d(v[0], v[1], v[2], v[3], v[4], v[5]);
}

// ---------------------------------------------------------------------------
// load()
// ---------------------------------------------------------------------------

CalibData CalibLoader::load(const std::string& calib_yaml_path) {
    YAML::Node root;
    try {
        root = YAML::LoadFile(calib_yaml_path);
    } catch (const YAML::Exception& e) {
        throw std::runtime_error("CalibLoader: cannot open '" + calib_yaml_path + "': " + e.what());
    }

    CalibData data;
    data.imu_frame  = root["imu_frame"]  ? root["imu_frame"].as<std::string>()  : "imu";
    data.odom_frame = root["odom_frame"] ? root["odom_frame"].as<std::string>() : "odom";
    data.map_frame  = root["map_frame"]  ? root["map_frame"].as<std::string>()  : "map";

    // Lidars
    if (!root["lidars"] || !root["lidars"].IsSequence())
        throw std::runtime_error("CalibLoader: 'lidars' sequence missing in " + calib_yaml_path);

    for (const auto& node : root["lidars"]) {
        LidarCalib lc;
        lc.frame      = node["frame"].as<std::string>();
        lc.T_imu_lidar = vec6ToMatrix(node["T_imu_lidar"].as<std::vector<double>>());
        lc.T_lidar_imu = lc.T_imu_lidar.inverse();
        data.lidars.push_back(lc);
        std::cout << "[CalibLoader] Loaded lidar: " << lc.frame
                  << "  t=[" << lc.T_imu_lidar(0,3) << ", "
                  << lc.T_imu_lidar(1,3) << ", " << lc.T_imu_lidar(2,3) << "]\n";
    }

    // GNSS (optional)
    if (root["gnss"]) {
        data.gnss.frame      = root["gnss"]["frame"].as<std::string>();
        data.gnss.T_imu_gnss = vec6ToMatrix(root["gnss"]["T_imu_gnss"].as<std::vector<double>>());
        data.gnss.T_gnss_imu = data.gnss.T_imu_gnss.inverse();
        std::cout << "[CalibLoader] Loaded GNSS frame: " << data.gnss.frame << "\n";
    }

    return data;
}

// ---------------------------------------------------------------------------
// buildStaticTransforms()
// ---------------------------------------------------------------------------

// CalibStaticTransforms is declared in CalibLoader.h

std::shared_ptr<factor_fusion::StaticTransforms>
CalibLoader::buildStaticTransforms(const std::string& calib_yaml_path) {
    CalibData data = load(calib_yaml_path);

    auto st = std::make_shared<CalibStaticTransforms>();
    st->setImuFrame(data.imu_frame);
    st->setNumberOfLidars(static_cast<int>(data.lidars.size()));
    st->odomFrame_ = data.odom_frame;
    st->mapFrame_  = data.map_frame;
    st->gnssFrame_ = data.gnss.frame;

    const std::string& imu = data.imu_frame;

    for (const auto& lc : data.lidars) {
        st->lidarFrames_.push_back(lc.frame);
        st->set_ST_frame1_frame2(imu,      lc.frame) = lc.T_imu_lidar;
        st->set_ST_frame1_frame2(lc.frame, imu)      = lc.T_lidar_imu;
    }

    if (!data.gnss.frame.empty()) {
        st->set_ST_frame1_frame2(imu,             data.gnss.frame) = data.gnss.T_imu_gnss;
        st->set_ST_frame1_frame2(data.gnss.frame, imu)             = data.gnss.T_gnss_imu;
    }

    return st;
}

} // namespace mlio
