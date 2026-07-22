#include <chrono>
#include <mutex>
#include <vector>
#include <stdexcept>
#include <string_view>
#include <thread>


// GTSAM
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearISAM.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/base/types.h>
#include <gtsam/nonlinear/factorTesting.h>  // for unit tests

#include <gtsam_unstable/nonlinear/IncrementalFixedLagSmoother.h>

// Factors
#include <gtsam/base/Vector.h>


// Factors
#include "factor_fusion/factors/DynamicsBetweenFactor5.h"
#include "factor_fusion/factors/DynamicsMeasFactor5.h"

//Vehicle Parameters for prediction
#include "factor_fusion/vehicle/vehicle.h"



namespace factor_fusion::dyna {

#define GREEN_START "\033[92m"
#define YELLOW_START "\033[33m"
#define RED_START "\033[31m"
#define COLOR_END "\033[0m"


class FactorDynamics5 {
public:
  FactorDynamics5();
  
  // Destructor
  ~FactorDynamics5(){};
private:

  std::mutex operateOnGraphDataDynaMutex_;
  std::mutex activelyUsingActiveGraphDynaMutex_;
  

  const auto newStateKey_() { return ++currentVariableKey_; }

  template <class CHILDPTR>
  bool addFactorToGraph_(std::shared_ptr<gtsam::NonlinearFactorGraph> modifiedGraphPtr, const gtsam::NoiseModelFactor* noiseModelFactorPtr);
  template <class CHILDPTR>
  bool addFactorToGraph_(std::shared_ptr<gtsam::NonlinearFactorGraph> modifiedGraphPtr, const gtsam::NoiseModelFactor* noiseModelFactorPtr,
                         const double measurementTimestamp);
  template <class CHILDPTR>
  bool addFactorSafelyToGraph_(std::shared_ptr<gtsam::NonlinearFactorGraph> modifiedGraphPtr,
                               const gtsam::NoiseModelFactor* noiseModelFactorPtr, const double measurementTimestamp);
  inline void writeValueKeysToKeyTimeStampMap_(const gtsam::Values& values, const double measurementTime,
                                               std::shared_ptr<std::map<gtsam::Key, double>> keyTimestampMapPtr) {
    for (const auto& value : values) {
      (*keyTimestampMapPtr)[value.key] = measurementTime;
    }
  }

  static void addFactorsToSmootherAndOptimize(std::shared_ptr<gtsam::IncrementalFixedLagSmoother> smootherPtr,
                                              const gtsam::NonlinearFactorGraph& newGraphFactors, const gtsam::Values& newGraphValues,
                                              const std::map<gtsam::Key, double>& newGraphKeysTimestampsMap);
  static gtsam::Vector5 calculateStateAtKey(std::shared_ptr<gtsam::IncrementalFixedLagSmoother> graphPtr,const gtsam::Key& key);

  gtsam::Vector5 predict( const gtsam::Vector5& prev_state,const double dt,const double ax,const double wz,const double delta);
  void test_dynamicfactor5();

  gtsam::ISAM2Params isamParams_;

  // Graphs
  std::shared_ptr<gtsam::IncrementalFixedLagSmoother> dynaSmootherPtr_;
  
  /// Data buffers
  std::shared_ptr<gtsam::NonlinearFactorGraph> dynaFactorsBufferPtr_;
  
  // Values map
  std::shared_ptr<gtsam::Values> dynaGraphValuesBufferPtr_;

  // Timestampmaps
  std::shared_ptr<std::map<gtsam::Key, double>> dynaGraphKeysTimestampsMapBufferPtr_;

  gtsam::Vector5 prevState_;
  gtsam::Vector5 predState_;
  gtsam::Vector5 dynaState_;

  /// Factor Graph
  gtsam::Key currentVariableKey_ = 0;  // Current state key
  double currentTime_;
  double pastTime_;

  factor_fusion::Vehicle car { 740, 1.765, 0.7918, 0.9732, 1.35, 1.56, 0.85, 3.016+1, 0.5, 1.8,
                            635.4, 0.3, 27673., 38738., 0.020, 0.8,
                            9, 10*M_PI/180, 20*M_PI/180, 0.9, 3.0, 4/3.6,
                            0, 0, 0.03, 0.1, 0.5,
                            50., 1e-2, 0};

  // 
  int verboseLevel = 6;

  bool graph_initialized;

public:
    
    gtsam::Vector5 optimizeAndGetState();

    void addFactorsToDynaGraph(const double timeK,const Eigen::Vector3d imudata, const Eigen::Vector2d speedsteer, const double dt);

    bool initDynamicsGraph(const double ts,double vx, double wz);           
    // When passing the double and ints as parameters to the function, there is no point in passing by reference as they consume more memory doing that

    const gtsam::Vector5& getDynaState() const { return dynaState_; }
    const gtsam::Key getStateKey() { return ++currentVariableKey_; }
};
} // namespace factor_fusion::dyna