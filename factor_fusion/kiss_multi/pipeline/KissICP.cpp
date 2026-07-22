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

#include "KissICP.hpp"

#include <Eigen/Core>
#include <tuple>
#include <vector>

#include "kiss_multi/core/Deskew.hpp"
#include "kiss_multi/core/Preprocessing.hpp"
#include "kiss_multi/core/VoxelHashMap.hpp"


namespace kiss_multi::pipeline {

namespace {
inline void TransformPointsLocal(const Eigen::Matrix4d& T, std::vector<Eigen::Vector3d>& points) {
    const Eigen::Matrix3d R = T.block<3, 3>(0, 0);
    const Eigen::Vector3d t = T.block<3, 1>(0, 3);
    std::transform(points.cbegin(), points.cend(), points.begin(),
                   [&](const auto& p) { return Eigen::Vector3d{R * p + t}; });
}
}  // namespace

KissICP::RegistrationResultTuple KissICP::RegisterFrame(const std::vector<Eigen::Vector3d>& frame,
                                                    const Eigen::Matrix4d& init_guess, const int lidarIdentity) {


    // Check the Lidar Identity Number. IDs are 0..numOfLidars_-1, so
    // lidarIdentity == numOfLidars_ is already out of bounds (was previously
    // allowed through by `>`, causing an OOB access into posesAllLidars_).
    if (lidarIdentity < 0 || lidarIdentity >= numOfLidars_)
    {
        throw std::runtime_error("Lidar ID not correct");
    }

    // Preprocess the input cloud
    const auto& cropped_frame = Preprocess(frame, config_->max_range, config_->min_range);

    // Voxelize
    const auto& [source, frame_downsample] = Voxelize(cropped_frame);

    // Get motion prediction and adaptive_threshold
    const double sigma  = GetAdaptiveThreshold(lidarIdentity);
    // const double sigma = 2;           // 2
    // const auto initial_guess = init_guess;



    // Use the caller-supplied IMU/state prior as the ICP seed. Absolute unary
    // factors pin this pose into the graph; seeding from last_pose*prediction
    // alone lets ICP drift away from the IMU trajectory and then force that
    // drift into GTSAM as a prior.
    const Eigen::Matrix4d initial_guess = init_guess;


    // Run icp
    const Eigen::Matrix4d new_pose = local_map_.RegisterPoinCloud(source,         //
                                                                  initial_guess,  //
                                                                  3.0 * sigma,    //
                                                                  sigma / 3.0);
    
    // local_map_.Update(frame_downsample, new_pose);
    adaptiveThresholds_[lidarIdentity].UpdateModelDeviation(initial_guess.inverse() * new_pose);

    // Registration quality: re-evaluate correspondences at the final pose so
    // the caller can scale factor-graph noise instead of trusting every
    // registration equally (see VoxelHashMap::EvaluateFit).
    Vector3dVector source_in_map = source;
    TransformPointsLocal(new_pose, source_in_map);
    const auto quality = local_map_.EvaluateFit(source_in_map, 3.0 * sigma);

    posesAllLidars_[lidarIdentity].push_back(new_pose);
    // Bound per-sensor pose history — only the tail is ever read.
    if (posesAllLidars_[lidarIdentity].size() > kMaxPoseHistory_) {
        posesAllLidars_[lidarIdentity].erase(posesAllLidars_[lidarIdentity].begin());
    }

    std::cout<<"KissICP:: "<< "Frame Registration done, sigma value :: "<<sigma
             <<", fitness :: "<<quality.fitness<<", rms :: "<<quality.rms<<std::endl;

    return {frame_downsample, source, quality.fitness, quality.rms};
}

void KissICP::addToLocalMap(const  Vector3dVector &frame,const Eigen::Matrix4d new_pose){

    const auto& cropped_frame = Preprocess(frame, config_->max_range, config_->min_range);

    // Voxelize
    const auto& [source, frame_downsample] = Voxelize(cropped_frame);

    // New Pose here should be the static TF between the CG or the baselink and the lidars
    local_map_.Update(frame_downsample, new_pose);
}

void KissICP::updateLocalMap(const Vector3dVector &points,const Eigen::Matrix4d new_pose){
    local_map_.Update(points, new_pose);
}



KissICP::Vector3dVectorTuple KissICP::Voxelize(const std::vector<Eigen::Vector3d>& frame) const {

    const auto voxel_size = config_->voxel_size;
    const auto frame_downsample = kiss_multi::VoxelDownsample(frame, voxel_size * 0.5);
    std::cout<<"KissICP:: "<< "Frame Refistered inside Voxelize After Downsample :: "<<frame_downsample.size()<<std::endl;
    const auto source = kiss_multi::VoxelDownsample(frame_downsample, voxel_size * 1.5);
    std::cout<<"KissICP:: "<< "Frame Refistered inside Voxelize After Downsample Source :: "<<source.size()<<std::endl;
    return {source, frame_downsample};
}

double KissICP::GetAdaptiveThreshold(const int& sensorId) {
    if (!HasMoved(sensorId)) {
        return config_->initial_threshold;
    }
    return adaptiveThresholds_[sensorId].ComputeThreshold();
}

bool KissICP::HasMoved(const int& sensorId) {
    if (posesAllLidars_[sensorId].empty()) return false;
    auto ComputeMotion = [&](const Eigen::Matrix4d& T1, const Eigen::Matrix4d& T2) {
        return ((T1.inverse() * T2).block<3, 1>(0, 3)).norm();
    };
    const double motion = ComputeMotion(posesAllLidars_[sensorId].front(), posesAllLidars_[sensorId].back());
    return motion > 5.0 * config_->min_motion_th;
}

Eigen::Matrix4d KissICP::GetPredictionModel(const int& lidarIdentity) const {
    const size_t N = posesAllLidars_[lidarIdentity].size();
    if (N < 2) return Eigen::Matrix4d::Identity();
    return posesAllLidars_[lidarIdentity][N - 2].inverse() * posesAllLidars_[lidarIdentity][N - 1];
}

}  // namespace kiss_multi::pipeline
