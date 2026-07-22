#ifndef SENSOR_STATIC_TRANSFORMS_H
#define SENSOR_STATIC_TRANSFORMS_H

#include <Eigen/Eigen>
#include <iostream>
#include "factor_fusion/utils/color.h"

namespace factor_fusion {

class StaticTransforms {
 public:
  // Constructor
  StaticTransforms() { std::cout << YELLOW << "SensorStaticTransforms" << RESET << " SensorStaticTransforms instance created." << std::endl; }

  // Setters
  Eigen::Matrix4d& set_ST_frame1_frame2(const std::string& frame1, const std::string& frame2) {

    std::pair<std::string, std::string> framePair(frame1, frame2);
    auto keyIterator = T_frame1_frame2_map_.find(framePair);
    return T_frame1_frame2_map_[framePair];   // I think this returns the empty reference to the Matrix4d, which is then filled in or set by tfToMatrix4 function
  }


  void setImuFrame(const std::string& s) { imuFrame_ = s; }
  void setNumberOfLidars(const int& n) {numberOfLidars_ = n;}

  // Getters
  const Eigen::Matrix4d& get_ST_frame1_frame2(const std::string& frame1, const std::string& frame2) {
    // Get Static Transformation between the sensors that have been already mapped

    std::pair<std::string, std::string> framePair(frame1, frame2);
    auto keyIterator = T_frame1_frame2_map_.find(framePair);

    if (keyIterator == T_frame1_frame2_map_.end()) 
    {
      std::cout << RED << "SensorStaticTransforms" << RESET << " No transform found for " << frame1 << " and " << frame2
                << std::endl;
      throw std::runtime_error("No transform found for " + frame1 + " and " + frame2);
    }

    return keyIterator->second;
  }

  
  const std::string& getImuFrame() { return imuFrame_; }
  const int& getNumOfLidars() { return numberOfLidars_; }

  // Functionality
  virtual void findTransformations() = 0;

 protected:
  // General container class
  std::map<std::pair<std::string, std::string>, Eigen::Matrix4d> T_frame1_frame2_map_;
 

  // Required frames
  std::string imuFrame_;  
  int numberOfLidars_;
};

}  // namespace factor_fusion

#endif  // SENSOR_STATIC_TRANSFORMS_H
