// GTSAM
#include "factor_fusion/core/DynaCore5.hpp"

namespace factor_fusion::dyna {

  FactorDynamics5::FactorDynamics5() {

    // ISAM2Params setter methods were removed in GTSAM 4.2; the equivalent
    // public fields are set directly instead (same semantics).
    isamParams_.enableDetailedResults = true;
    isamParams_.relinearizeSkip = 1;
    isamParams_.enableRelinearization = true;
    isamParams_.evaluateNonlinearError = false;
    isamParams_.cacheLinearizedFactors = true;
    isamParams_.enablePartialRelinearizationCheck = true;

    gtsam::FastMap<char, gtsam::Vector> relinTh;
    relinTh['x'] = (gtsam::Vector(5) << 1e-7,1e-7,1e-7,1e-7,1e-7).finished();
                                                      
    isamParams_.relinearizeThreshold = relinTh;
    isamParams_.factorization = gtsam::ISAM2Params::QR;  // CHOLESKY:Fast but non-stable //QR:Slower but more stable in
                                                        // poorly conditioned problems
    
    // Global Graph
    dynaSmootherPtr_ =  std::make_shared<gtsam::IncrementalFixedLagSmoother>(5,isamParams_);    //
    dynaSmootherPtr_->params().print("Factor Graph Parameters of dyna graph.");

    // Buffer
    dynaFactorsBufferPtr_ = std::make_shared<gtsam::NonlinearFactorGraph>();
    dynaGraphValuesBufferPtr_ = std::make_shared<gtsam::Values>();
    dynaGraphKeysTimestampsMapBufferPtr_ = std::make_shared<std::map<gtsam::Key, double>>();

    test_dynamicfactor5();

  }

  void FactorDynamics5::test_dynamicfactor5()
  {
    // Use MRPT macros for testing as "EXPECT"
    #define EXPECT
    const std::string name_ = "DynamicInBetween2";

    const auto X = gtsam::SymbolGenerator('x');

    const double dt = 1e-3;    // [s]
    const double vx = 5;      // m/s
    const double delta = 0.174533;  // steering angle
    const double ax = 0.1;  // steering angle
    const double wz = 0.1;  // steering angle
    
    gtsam::Key key0= X(0);
    gtsam::Key key1= X(1);

    auto noise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(5) << 0.1,0.1,0.1,0.1,10).finished());
    auto errorFunction = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(1.5), noise);

    
    factor_fusion::factors::DynamicsBetweenFactor5 testfactor(dt,delta,vx,ax,wz,key0,key1,errorFunction);

    

    // Set the linearization point
    gtsam::Values values;

    values.insert(key0, (gtsam::Vector(5)<< 1e-3, 0.1,0.1,0.0001,0.001).finished());
    values.insert(key1, predict((gtsam::Vector(5)<<1e-3, 0.1,0.1,0.0001,0.001).finished(),dt,ax,wz,delta));

    EXPECT_CORRECT_FACTOR_JACOBIANS(testfactor, values, 1e-7 /*diff*/, 1e-10 /*tolerance*/);
  }

  bool FactorDynamics5::initDynamicsGraph(const double timeStep,const double velocity, double wz) 
  {
   
    // Create Prior factor and Initialize factor graph
    /// Prior factor noise
    auto priorNoise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(5) << 1e-3, 1e-3,1e-3, 1e-3, 1e-3).finished());  // rad,rad,rad,m, m, m

    double velocity_check;
    
     // (condition) ? expression_if_true : expression_if_false;

    (velocity ==0) ? velocity_check = 0.01 : velocity_check = velocity;

    prevState_ << velocity_check,0.0001,wz,0.00001,0.00001;

    std::cout<<"RILO5:: Current INit key  ::  "<< currentVariableKey_<<std::endl;

    
    // Initial estimate
    gtsam::Values valuesEstimate;
    std::cout << YELLOW_START << "RILO5:: " << COLOR_END << "Initial Values " << (gtsam::Vector(5) <<velocity_check,0.0001,wz,0.00001,0.00001).finished().transpose()<<std::endl;
    valuesEstimate.insert(gtsam::symbol_shorthand::X(currentVariableKey_),(gtsam::Vector(5) <<velocity_check,0.0001,wz,0.00001,0.00001).finished());
    
    /// Timestamp mapping for incremental fixed lag smoother
    std::shared_ptr<std::map<gtsam::Key, double>> priorKeyTimestampMapPtr = std::make_shared<std::map<gtsam::Key, double>>();
    writeValueKeysToKeyTimeStampMap_(valuesEstimate, timeStep, priorKeyTimestampMapPtr);

    
    // Initialize graphs
    /// Global Factors
    dynaFactorsBufferPtr_->resize(0);
    dynaFactorsBufferPtr_->emplace_shared<gtsam::PriorFactor<gtsam::Vector5>>
                                      (gtsam::symbol_shorthand::X(currentVariableKey_),(gtsam::Vector(5) <<velocity_check,0.0001,wz,0.00001,0.00001).finished(),priorNoise);  
  
    dynaSmootherPtr_->update(*dynaFactorsBufferPtr_, valuesEstimate, *priorKeyTimestampMapPtr);

    gtsam::Vector5 resultState = dynaSmootherPtr_->calculateEstimate<gtsam::Vector5>(gtsam::symbol_shorthand::X(currentVariableKey_));
    dynaFactorsBufferPtr_->resize(0);


    std::cout << GREEN_START << "RILO5:: GRAPH Initialized " <<"Initial Optimized State:: "<<resultState.transpose()<< COLOR_END <<std::endl;

    graph_initialized = true;
    pastTime_ = timeStep;

    return true;
  }

  gtsam::Vector5 FactorDynamics5::predict( const gtsam::Vector5& prev_state,const double dt,const double ax,const double wz,const double delta){

    gtsam::Vector5  pred_state;
    double Fxf;
    (ax>0) ? Fxf = car.m*ax: Fxf = car.m*ax*0.6;
    double a = tan(delta) - prev_state(1) - prev_state(2)*car.lf/prev_state(0);
    double b = - prev_state(1) + prev_state(2)*car.lf/prev_state(0);


    pred_state(0) = prev_state(0) + ax*dt;
    pred_state(1) = prev_state(1) + (1/(car.m*prev_state(0)))*(prev_state(3)*cos(delta) + Fxf*sin(delta) + prev_state(4))*dt;
    pred_state(2) = prev_state(2) + (1/car.J) * ((prev_state(3)*cos(delta) + Fxf*sin(delta)) * car.lf -prev_state(4)*car.lr);
    pred_state(3) = prev_state(3) + (prev_state(0)/car.lambda)*(car.Csigmaf*a - prev_state(3))*dt;
    pred_state(4) = prev_state(4) + (prev_state(0)/car.lambda)*(car.Csigmar*b - prev_state(4))*dt;

    std::cout<<"RILO5:: Prediction Done " <<"Predicted State :: "<< pred_state.transpose()<<std::endl;


    return pred_state;


  }

  void FactorDynamics5::addFactorsToDynaGraph(const double timeK,const Eigen::Vector3d imudata, const Eigen::Vector2d speedsteer, const double dt)
  {
    // Keys
    gtsam::Key oldKey;
    gtsam::Key newKey;

  
    // const std::lock_guard<std::mutex>operateOnGraphDataLockDyna(operateOnGraphDataDynaMutex_); 

    // Get new key
    oldKey = currentVariableKey_;
    newKey = newStateKey_();

    std::cout<<"RILO5:: Current newKey  ::  "<< newKey<<"  Current oldKey  ::  "<< oldKey<<std::endl;

    currentTime_ = timeK;
    double steer_bias = 8;
    double dt_ = currentTime_-pastTime_;
    double delta = ((speedsteer(1)-steer_bias)/18)*3.14/180;
    double speed = speedsteer(0);
    double speed_check;

    (speed ==0) ? speed_check = 0.01 : speed_check = speed;

    auto noise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(5) << 0.01,0.1,0.1,0.01,0.01).finished()); 
    auto errorBetweenFunction = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(1.5), noise);

    auto noise_meas = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(3) << 1e-7,3.6408452100988e-07,9.3444017112674e-05).finished()); 
    auto errorMeasFunction = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(1.5), noise_meas);


    factor_fusion::factors::DynamicsBetweenFactor5 dynamicsfactor(dt_,delta,speed_check,imudata(0),imudata(2),gtsam::symbol_shorthand::X(oldKey), gtsam::symbol_shorthand::X(newKey), errorBetweenFunction);
    bool success0 = addFactorToGraph_<const factor_fusion::factors::DynamicsBetweenFactor5*>(dynaFactorsBufferPtr_, &dynamicsfactor, timeK);

    factor_fusion::factors::DynamicsMeasFactor5 measfactor(dt_,delta,speed_check,imudata(1),imudata(2),gtsam::symbol_shorthand::X(newKey), errorMeasFunction);
    bool success1 = addFactorToGraph_<const factor_fusion::factors::DynamicsMeasFactor5*>(dynaFactorsBufferPtr_, &measfactor, timeK);


    // if (currentVariableKey_ >1){
    // auto priorNoise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(5) << 1e-3, 1e-3,1e-3,1e-3,1e-3).finished());  // rad,rad,rad,m, m, m
    // dynaFactorsBufferPtr_->emplace_shared<gtsam::PriorFactor<gtsam::Vector5>>
    //                                   (gtsam::symbol_shorthand::X(newKey),(gtsam::Vector(5) << speed_check,0.1,imudata(2),0.1,0.1).finished(),priorNoise);  }


    predState_ = predict(prevState_,dt_,imudata(0),imudata(2),delta);

    gtsam::Values valuesEstimate;
    valuesEstimate.insert(gtsam::symbol_shorthand::X(newKey), predState_);

    dynaGraphValuesBufferPtr_->insert(valuesEstimate);
    
    // Add timestamp for fixed lag smoother
    writeValueKeysToKeyTimeStampMap_(valuesEstimate, timeK, dynaGraphKeysTimestampsMapBufferPtr_); 


    currentVariableKey_ = newKey;

    std::cout << YELLOW_START << "RILO5:: All Factor added for key : " << COLOR_END <<newKey<<std::endl;
    pastTime_ = currentTime_;

  }

  gtsam::Vector5 FactorDynamics5::optimizeAndGetState()
  {
    
    // const std::lock_guard<std::mutex> operateOnGraphDataLock(operateOnGraphDataDynaMutex_);

      
      std::cout << YELLOW_START << "RILO:: Optimization Called" << COLOR_END<<std::endl;
      if (currentVariableKey_>0){ 

        try {
          dynaSmootherPtr_->update(*dynaFactorsBufferPtr_, *dynaGraphValuesBufferPtr_,*dynaGraphKeysTimestampsMapBufferPtr_);
          // Additional iterations
          for (size_t itr = 0; itr < 1; ++itr) {
            dynaSmootherPtr_->update();
            dynaSmootherPtr_->update();
            dynaSmootherPtr_->update();
          }

          dynaFactorsBufferPtr_->resize(0);
          dynaGraphValuesBufferPtr_->clear();
          dynaGraphKeysTimestampsMapBufferPtr_->clear();

        } catch (const std::out_of_range& outOfRangeExeception) {
          std::cerr << "Out of Range exeception while optimizing graph: " << outOfRangeExeception.what() << '\n';
          std::cout << YELLOW_START << "RILO:: "<< " :: While adding the Factors to Smooth and Optimize" << RED_START
                    << " This happens if the measurement delay is larger than the graph-smootherLag, i.e. the optimized graph instances are not "
                      "connected. Increase the lag in this case."
                    << COLOR_END << std::endl;
          throw std::out_of_range("");
        }

        dynaState_ = calculateStateAtKey(dynaSmootherPtr_, currentVariableKey_);

        std::cout<<"RILO:: Optimization Done, " <<"Optimized State :: "<< dynaState_.transpose()<<std::endl;

        prevState_ = dynaState_;
      }
      else{
        prevState_ = predState_;
      }
   return dynaState_;
  }

  void FactorDynamics5::addFactorsToSmootherAndOptimize(std::shared_ptr<gtsam::IncrementalFixedLagSmoother> smootherPtr,
                                                   const gtsam::NonlinearFactorGraph& newGraphFactors, const gtsam::Values& newGraphValues,
                                                   const std::map<gtsam::Key, double>& newGraphKeysTimestampsMap) 
  {
    // Perform update
    try {
      smootherPtr->update(newGraphFactors, newGraphValues, newGraphKeysTimestampsMap);
      // Additional iterations
      // for (size_t itr = 0; itr < 1; ++itr) {
      //   smootherPtr->update();
      // }

      
    } catch (const std::out_of_range& outOfRangeExeception) {
      std::cerr << "Out of Range exeception while optimizing graph: " << outOfRangeExeception.what() << '\n';
      std::cout << YELLOW_START << "RILO:: "<< " :: While adding the Factors to Smooth and Optimize" << RED_START
                << " This happens if the measurement delay is larger than the graph-smootherLag, i.e. the optimized graph instances are not "
                  "connected. Increase the lag in this case."
                << COLOR_END << std::endl;
      throw std::out_of_range("");
    }
  }

  gtsam::Vector5 FactorDynamics5::calculateStateAtKey(std::shared_ptr<gtsam::IncrementalFixedLagSmoother> graphPtr,const gtsam::Key& key) 
  {
    gtsam::Vector5 resultState;
    if (true) {
      try {
        resultState = graphPtr->calculateEstimate<gtsam::Vector5>(gtsam::symbol_shorthand::X(key));  
        
      } catch (const std::out_of_range& outOfRangeExeception) {
        std::cerr << "Out of Range exeception while optimizing graph: " << outOfRangeExeception.what() << '\n';
        std::cout << YELLOW_START << "RILO::" <<" :: While Calculating the State at this key"<< RED_START
                  << " This happens if the measurement delay is larger than the graph-smootherLag, i.e. the optimized graph instances are "
                    "not connected. Increase the lag in this case."
                  << COLOR_END << std::endl;
        throw std::out_of_range("");
      }
    }
    return resultState;
  }


  // Private --------------------------------------------------------------------
  template <class CHILDPTR>
  bool FactorDynamics5::addFactorToGraph_(std::shared_ptr<gtsam::NonlinearFactorGraph> modifiedGraphPtr,
                                      const gtsam::NoiseModelFactor* noiseModelFactorPtr) {
    modifiedGraphPtr->add(*dynamic_cast<CHILDPTR>(noiseModelFactorPtr));
    return true;
  }

  template <class CHILDPTR>
  bool FactorDynamics5::addFactorToGraph_(std::shared_ptr<gtsam::NonlinearFactorGraph> modifiedGraphPtr,
                                      const gtsam::NoiseModelFactor* noiseModelFactorPtr, const double measurementTimestamp) {
    return addFactorToGraph_<CHILDPTR>(modifiedGraphPtr, noiseModelFactorPtr);
  }


  template <class CHILDPTR>
  bool FactorDynamics5::addFactorSafelyToGraph_(std::shared_ptr<gtsam::NonlinearFactorGraph> modifiedGraphPtr,
                                            const gtsam::NoiseModelFactor* noiseModelFactorPtr, const double measurementTimestamp) {
    // Operating on graph data --> acquire mutex
    // const std::lock_guard<std::mutex> operateOnGraphDataLock(operateOnGraphDataDynaMutex_);
    // Add measurements
    return addFactorToGraph_<CHILDPTR>(modifiedGraphPtr, noiseModelFactorPtr, measurementTimestamp);
  }
} // namespace factor_fusion