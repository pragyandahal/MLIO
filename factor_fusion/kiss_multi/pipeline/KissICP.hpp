// MIT License
//
// Copyright (c) 2022 Ignacio Vizzo, Tiziano Guadagnino, Benedikt Mersch, Cyrill
// Stachniss.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <vector>
#include <iostream>

#include "kiss_multi/core/Deskew.hpp"
#include "kiss_multi/core/Threshold.hpp"
#include "kiss_multi/core/VoxelHashMap.hpp"


namespace kiss_multi::pipeline {

struct KISSConfig {
    // map params
    double voxel_size = 1.0;
    double max_range = 1000.0;
    double min_range = 1.0;
    int max_points_per_voxel = 20;

    // th parms
    double min_motion_th = 0.1;
    double initial_threshold = 2.0;

    // Motion compensation
    bool deskew = false;
    double frame_rate = 10.0;  // [Hz]

    // Number of Lidars in the System
    int numberOfLidars = 1;
};

class KissICP {
public:
    using Vector3dVector = std::vector<Eigen::Vector3d>;
    using Vector3dVectorTuple = std::tuple<Vector3dVector, Vector3dVector>;

public:
    KissICP(std::shared_ptr< KISSConfig>& config)
        : config_(config),
          local_map_(config->voxel_size, config->max_range, config->max_points_per_voxel),
          compensator_(config->frame_rate), numOfLidars_(config->numberOfLidars) {
          posesAllLidars_.resize(numOfLidars_);
          // One AdaptiveThreshold per sensor: a single shared instance would
          // let a noisy/degenerate sensor's ICP deviation contaminate the
          // correspondence tolerance used by every other sensor.
          adaptiveThresholds_.reserve(numOfLidars_);
          for (int i = 0; i < numOfLidars_; ++i) {
              adaptiveThresholds_.emplace_back(config->initial_threshold, config->min_motion_th, config->max_range);
          }
        }

    // KissICP(){};
        // : local_map_(config_->voxel_size, config_->max_range, config_->max_points_per_voxel),
        //   adaptive_threshold_(config_->initial_threshold, config_->min_motion_th, config_->max_range),
        //   compensator_(config_->frame_rate), numOfLidars_(config_->numberOfLidars) {
        //   posesAllLidars_.resize(numOfLidars_);
        //   for (int i = 0; i < numOfLidars_; ++i) {
        //     posesAllLidars_[i] = std::vector<Eigen::Matrix4d>();
        //   }
        // }

    // frame_downsample, source (for map insertion), ICP inlier fitness [0,1], ICP inlier RMS residual [m]
    using RegistrationResultTuple = std::tuple<Vector3dVector, Vector3dVector, double, double>;

public:
    RegistrationResultTuple RegisterFrame(const std::vector<Eigen::Vector3d>& frame,const Eigen::Matrix4d& init_guess,const int lidarIdentity);
    Vector3dVectorTuple Voxelize(const std::vector<Eigen::Vector3d>& frame) const;
    double GetAdaptiveThreshold(const int& sensorId);
    Eigen::Matrix4d GetPredictionModel(const int& lidarId) const;
    bool HasMoved(const int& sensorId);

    void addToLocalMap(const Vector3dVector &points,const Eigen::Matrix4d new_pose);
    void updateLocalMap(const Vector3dVector &points,const Eigen::Matrix4d new_pose);


public:
    // Extra C++ API to facilitate ROS debugging
    std::vector<Eigen::Vector3d> getLocalMap() const { return local_map_.Pointcloud(); };
    VoxelHashMap getVoxelMap() const { return local_map_; };
    std::vector<std::vector<Eigen::Matrix4d>> getAllLidarsPoses() const { return posesAllLidars_; };
    std::vector<Eigen::Matrix4d> getNLidarPoses(const int& N) const { return posesAllLidars_[N]; };
    // Cheap accessor for the common case of only needing the latest pose —
    // avoids copying the whole (bounded but still non-trivial) pose history.
    Eigen::Matrix4d getLastLidarPose(const int& N) const {
        return posesAllLidars_[N].empty() ? Eigen::Matrix4d::Identity() : posesAllLidars_[N].back();
    }
    

private:
    // KISS-ICP pipeline modules
    int numOfLidars_ = 1;
    // Bounded per-sensor pose history: only the last few poses are ever
    // read (HasMoved's motion window, GetPredictionModel's last two), so an
    // unbounded vector just wastes memory and makes getNLidarPoses() copies
    // increasingly expensive on long runs.
    static constexpr std::size_t kMaxPoseHistory_ = 50;
    std::vector<std::vector<Eigen::Matrix4d>> posesAllLidars_;
    std::shared_ptr< KISSConfig> config_ = NULL;
    MotionCompensator compensator_;
    // One adaptive threshold per sensor (see ctor comment) — must not be shared.
    std::vector<AdaptiveThreshold> adaptiveThresholds_;
    VoxelHashMap local_map_;
    bool mapInitialized_;
    bool posesInitialized_ = false;
};

}  // namespace kiss_multi::pipeline
