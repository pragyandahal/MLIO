/*
Copyright 2022 by Julian Nubert, Robotic Systems Lab, ETH Zurich.
All rights reserved.
This file is released under the "BSD-3-Clause License".
Please see the LICENSE file that has been included as part of this package.
 */

// Implementation
#include "factor_fusion/imu/ImuAnalyzer.hpp"

// CPP
#include <iomanip>

namespace factor_fusion::imu {

// Public --------------------------------------------------------
void ImuBuffer::addToIMUBuffer(double ts, const gtsam::Vector6& imuMeas) {
  // Check that imuBufferLength was set
  if (imuBufferLength_ < 0) {
    throw std::runtime_error("ImuBuffer: imuBufferLength has to be set by the user.");
  }

  // Add to buffer
  {
    // Writing to IMU buffer --> acquire mutex
    const std::lock_guard<std::mutex> writeInBufferLock(writeInBufferMutex_);
    timeToImuBuffer_[ts] = imuMeas;
  }
  
  if (ts > tLatestInBuffer_) {
    tLatestInBuffer_ = ts;
  }

  // If IMU buffer is too large, remove first element
  if (timeToImuBuffer_.size() > imuBufferLength_) {
    timeToImuBuffer_.erase(timeToImuBuffer_.begin());
  }


  // This line is probably not necessary
  if (timeToImuBuffer_.size() > imuBufferLength_) {
    std::ostringstream errorStream;
    errorStream << YELLOW << "ImuBuffer" << RESET << " IMU Buffer has grown too large. It contains "
                << timeToImuBuffer_.size() << " measurements instead of " << imuBufferLength_ << ".";
    throw std::runtime_error(errorStream.str());
  }
}

void ImuBuffer::addToKeyBuffer(double ts, gtsam::Key key) {
  if (verboseLevel_ >= 5) {
    std::cout << YELLOW << "ImuBuffer" << RESET << " Adding key " << key << " to timeToKeyBuffer for time " << ts
              << std::endl;
  }

  {
    // Writing to IMU buffer --> acquire mutex
    const std::lock_guard<std::mutex> writeInBufferLock(writeInBufferMutex_);
    timeToKeyBuffer_[ts] = key;
  }

  // If Key buffer is too large, remove first element
  if (timeToKeyBuffer_.size() > imuBufferLength_) {
    timeToKeyBuffer_.erase(timeToKeyBuffer_.begin());
  }


  
  if (timeToKeyBuffer_.size() > imuBufferLength_) {
    std::ostringstream errorStream;
    errorStream << YELLOW << "ImuBuffer" << RESET << " Key Buffer has grown too large. It contains "
                << timeToKeyBuffer_.size() << " measurements instead of " << imuBufferLength_ << ".";
    throw std::runtime_error(errorStream.str());
  }
}

void ImuBuffer::getLastTwoMeasurements(TimeToImuMap& imuMap) {
  TimeToImuMap::iterator endItr = --(timeToImuBuffer_.end());
  TimeToImuMap::iterator previousItr = --(--(timeToImuBuffer_.end()));

  // Write into IMU Map
  imuMap[previousItr->first] = previousItr->second;
  imuMap[endItr->first] = endItr->second;
}

bool ImuBuffer::getClosestKeyAndTimestamp(double& tInGraph, gtsam::Key& key, const std::string& callingName,
                                          const double maxSearchDeviation, const double tK) 
{
  std::_Rb_tree_iterator<std::pair<const double, gtsam::Key>> upperIterator;              // It represents an iterator that can traverse the elements of a std::map in a red-black tree data structure.
  {
    // Read frp, IMU buffer --> acquire mutex
    const std::lock_guard<std::mutex> writeInBufferLock(writeInBufferMutex_);
    upperIterator = timeToKeyBuffer_.upper_bound(tK);
  } 

  // The std::map::upper_bound() function returns an iterator pointing to the first element in the map that is considered to go after the provided key.
  // if we do map.upper_bound(1), it will give the iterator pointing to the element whose key is greater than 1, i.e 2 

  auto lowerIterator = upperIterator;                // Keep in mind that upperIterator is also a <time, key> pair
  --lowerIterator;

  // Keep key which is closer to tLidar
  tInGraph = std::abs(tK - lowerIterator->first) < std::abs(upperIterator->first - tK) ? lowerIterator->first : upperIterator->first;
  key = std::abs(tK - lowerIterator->first) < std::abs(upperIterator->first - tK) ? lowerIterator->second : upperIterator->second;
  double timeDeviation = tInGraph - tK;

  if (verboseLevel_ >= 2) {
    std::cout << YELLOW << "ImuBuffer" << RESET << " " << callingName << std::setprecision(14)
              << " searched time step: " << tK << std::endl;
    std::cout << YELLOW << "ImuBuffer" << RESET << " " << callingName << std::setprecision(14)
              << " found time step: " << tInGraph << " at key " << key << std::endl;
    std::cout << YELLOW << "ImuBuffer" << RESET << " Time Deviation (t_graph-t_request): " << 1000 * timeDeviation << " ms"
              << std::endl;
    std::cout << YELLOW << "ImuBuffer" << RESET << " Latest IMU timestamp: " << tLatestInBuffer_
              << ", hence absolut delay of measurement is " << 1000 * (tLatestInBuffer_ - tK) << "ms." << std::endl;
  }

  // Check for error and warn user
  if (std::abs(timeDeviation) > maxSearchDeviation) {
    std::cerr << YELLOW << "ImuBuffer " << RED << callingName << " Time deviation at key " << key << " is "
              << 1000 * timeDeviation << " ms, being larger than admissible deviation of " << 1000 * maxSearchDeviation << " ms"
              << RESET << std::endl;
    return false;
  }

  return true;
}

bool ImuBuffer::getIMUBufferIteratorsInInterval(const double& ts, const double& ts_end, TimeToImuMap::iterator& s_itr,
                                                TimeToImuMap::iterator& e_itr) {
  // Check if timestamps are in correct order
  if (ts >= ts_end) {
    std::cerr << YELLOW << "ImuBuffer" << RED << " IMU Lookup Timestamps are not correct ts(" << std::fixed
              << ts << ") >= ts_end(" << ts_end << ")\n";
    return false;
  }

  // Get Iterator Belonging to ts
  s_itr = timeToImuBuffer_.lower_bound(ts);
  // Get Iterator Belonging to ts_end
  e_itr = timeToImuBuffer_.lower_bound(ts_end);

  // Check if it is first value in the buffer which means there is no value before to interpolate with
  if (s_itr == timeToImuBuffer_.begin()) {
    std::cerr << YELLOW << "ImuBuffer" << RED
              << " Lookup requires first message of IMU buffer, cannot Interpolate back, "
                 "Lookup Start/End: "
              << std::fixed << ts << "/" << ts_end << ", Buffer Start/End: " << timeToImuBuffer_.begin()->first << "/"
              << timeToImuBuffer_.rbegin()->first << std::endl;
    return false;
  }

  // Check if lookup start time is ahead of buffer start time
  if (s_itr == timeToImuBuffer_.end()) {
    std::cerr << YELLOW << "ImuBuffer" << RED
              << " IMU Lookup start time ahead latest IMU message in the buffer, lookup: " << ts
              << ", latest IMU: " << timeToImuBuffer_.rbegin()->first << std::endl;
    return false;
  }

  // Check if last value is valid
  if (e_itr == timeToImuBuffer_.end()) {
    std::cerr << YELLOW << "ImuBuffer" << RED << " Lookup is past IMU buffer, with lookup Start/End: " << std::fixed
              << ts << "/" << ts_end << " and latest IMU: " << timeToImuBuffer_.rbegin()->first << std::endl;
    e_itr = timeToImuBuffer_.end();
    --e_itr;
  }

  // Check if two IMU messages are different
  if (s_itr == e_itr) {
    std::cerr << YELLOW << "ImuBuffer" << RED
              << " Not Enough IMU values between timestamps , with Start/End: " << std::fixed << ts << "/" << ts_end
              << ", with diff: " << ts_end - ts << std::endl;
    return false;
  }

  // If everything is good
  return true;
}

bool ImuBuffer::getIMUMeasurementsBetweenStamps(const double& ts_start, const double& ts_end,TimeToImuMap& imuMap){

  TimeToImuMap::iterator start_itr;
  TimeToImuMap::iterator end_itr;

  if (getIMUBufferIteratorsInInterval(ts_start,ts_end,start_itr,end_itr)){

    for (auto itr = start_itr; itr != end_itr; ++itr) {
        imuMap[itr->first] = itr->second;
    }

    return true;

  }
  else {return false;}

}


bool ImuBuffer::estimateAttitudeFromImu(const std::string& imuGravityDirection, gtsam::Rot3& initAttitude, double& gravityMagnitude,
                                        Eigen::Vector3d& gyrBias, Eigen::Vector3d& accBias) {
  // Make sure that imuBuffer is long enough
  if (imuBufferLength_ < (imuRate_ * imuPoseInitWaitSecs_)) {
    throw std::runtime_error("ImuBufferLength is not large enough for initialization. Must be at least 1 second.");
  }

  // Get timestamp of first message for lookup
  if (timeToImuBuffer_.size() < (imuRate_ * imuPoseInitWaitSecs_)) {
    return false;
  } else {
    // Accumulate Acceleration part of IMU Messages
    Eigen::Vector3d initAccMean(0.0, 0.0, 0.0), initGyrMean(0.0, 0.0, 0.0);
    for (auto& itr : timeToImuBuffer_) {
      initAccMean += itr.second.head<3>();
      initGyrMean += itr.second.tail<3>();
    }

    // Average IMU measurements and set assumed gravity direction
    initAccMean /= timeToImuBuffer_.size();

    // accBias = initAccMean;
    // accBias(2) = 0;                                                       // This has been done to remove the gravity component of the acclerometer measurement 

    gravityMagnitude = initAccMean.norm();
    Eigen::Vector3d gUnitVec;
    if (imuGravityDirection == "up") {
      gUnitVec = Eigen::Vector3d(0.0, 0.0, 1.0);  // ROS convention
    } else if (imuGravityDirection == "down") {
      gUnitVec = Eigen::Vector3d(0.0, 0.0, -1.0);
    } else {
      throw std::runtime_error("Gravity direction must be either 'up' or 'down'.");
    }


    // Normalize gravity vectors to remove the affect of gravity magnitude from place-to-place
    initAccMean.normalize();
    
    initAttitude = gtsam::Rot3(Eigen::Quaterniond().setFromTwoVectors(initAccMean, gUnitVec));

    // Gyro
    initGyrMean /= timeToImuBuffer_.size();
    gyrBias = initGyrMean;

    // Calculate robot initial orientation using gravity vector.
    std::cout << YELLOW << "ImuBuffer" << RESET << " Gravity Magnitude: " << gravityMagnitude << std::endl;
    std::cout << YELLOW << "ImuBuffer" << RESET << " Mean IMU Acceleration Vector(x,y,z): " << initAccMean.transpose()
              << " - Gravity Unit Vector(x,y,z): " << gUnitVec.transpose() << std::endl;
    std::cout << YELLOW << "ImuBuffer" << GREEN
              << " Yaw/Pitch/Roll(deg): " << initAttitude.ypr().transpose() * (180.0 / M_PI) << RESET << std::endl;
    std::cout << YELLOW << "ImuBuffer" << RESET << "  Gyro bias(x,y,z): " << initGyrMean.transpose() << std::endl;
  }
  return true;
}
}  // namespace factor_fusion