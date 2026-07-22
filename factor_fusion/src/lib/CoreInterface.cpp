#include <factor_fusion/interface/CoreInterface.hpp>

namespace factor_fusion {

CoreInterface::CoreInterface(){
    std::cout<<YELLOW<<"CoreInterface:: " << " ---------Core Interface Instance Created Ya'll------------"<<RESET <<std::endl;
}

CoreInterface::~CoreInterface() {
    // Ask optimizeGraph_()'s loop to exit, then join. A joinable std::thread
    // that is destroyed while still running calls std::terminate() — this
    // must be done explicitly rather than relying on the default destructor.
    stopOptimizeGraphThread_ = true;
    if (optimizeGraphThread_.joinable()) {
        optimizeGraphThread_.join();
    }
}


bool CoreInterface::setup(std::shared_ptr<FactorConfig> factorConfigPtr, std::shared_ptr<StaticTransforms> staticTransformsPtr) {
    std::cout << YELLOW << "CoreInterface:: " << GREEN << " Setting up." << RESET << std::endl;

    // Graph Config
    factorConfigPtr_ = factorConfigPtr;
    staticTransformsPtr_ = staticTransformsPtr;

    corePtr_ = std::make_shared<core::Core>(factorConfigPtr_);


    /// Initialize helper threads
    optimizeGraphThread_ = std::thread(&CoreInterface::optimizeGraph_, this);
    std::cout << YELLOW << "CoreInterface:: " << RESET << " Initialized thread for optimizing the graph in parallel." << std::endl;
    std::cout << YELLOW << "CoreInterface:: " << GREEN << " Set up successfully." << RESET << std::endl;
    return true;
}

bool CoreInterface::yawAndPositionInited() {
    return foundInitialYawAndPositionFlag_;
}

Eigen::Matrix4d CoreInterface::getOptimizedPose_(){

  std::cout<<YELLOW<<"Core Interface:: Optimized Translation value"<<(T_W_I_opt_).matrix().block<3, 1>(0, 3).transpose()<<RESET<<std::endl;
  return T_W_I_opt_.matrix();
}

Eigen::Matrix4d CoreInterface::getInitPose_(){
  return T_W_I0_.matrix();
}

bool CoreInterface::analyzeIMU(const double& imuTimeK, const gtsam::Vector3& linearAcc, const gtsam::Vector3& angularVel){
  ++imuMeasBeforeInit;

  
  gtsam::Vector6 imuMeas;
  imuMeas << linearAcc(0),linearAcc(1),linearAcc(2),angularVel(0),angularVel(1),angularVel(2);

  // Add measurement to buffer
  corePtr_->addToIMUBuffer(imuTimeK, imuMeas);

  if (imuMeasBeforeInit<factorConfigPtr_->imuBufferLength){
    return false;
  }
  

  // Try to align
  if (!alignImu_()) 
  {
      // Print only once per second
      // if (imuMeasBeforeInit % int(factorConfigPtr_->imuRate) == 0) {
      std::cout << YELLOW << "CoreInterface:: " << RESET << " NOT ENOUGH IMU MESSAGES TO INITIALIZE POSE. WAITING FOR MORE..." << std::endl;
      // }
      return false;

  } else 
  {
    gtsam::Rot3 R_W_I0 = gtsam::Rot3::Ypr(0.0, imuAttitudePitch_, imuAttitudeRoll_);

    T_W_Ik_ = gtsam::Pose3(R_W_I0, gtsam::Point3(0.0001, 0.0001, 0.0001));
    T_W_O_ = gtsam::Pose3(gtsam::Rot3::Ypr(0.0,0.0,0.0), gtsam::Point3(0.0, 0.0, 0.0));
    T_W_Ikm1_ = gtsam::Pose3(R_W_I0, gtsam::Point3(0.0001, 0.0001, 0.0001));

    I_v_O_I_ = gtsam::Vector3(0.0, 0.0, 0.0);
    I_w_O_I_ = gtsam::Vector3(0.0, 0.0, 0.0);

    alignedImuFlag_ = true;
    return true;
  }
}


bool CoreInterface::initYawAndPosition(const double yaw_W_frame1,const double velocity, const std::string& frame1, const Eigen::Vector3d& W_t_W_frame2,
                                  const std::string& frame2) {
    // Transform yaw to imu frame
    gtsam::Rot3 yawR_W_frame1 = gtsam::Rot3::Yaw(yaw_W_frame1);
    gtsam::Rot3 yawR_W_I0;
    std::cout << YELLOW << "CoreInterface:: " << GREEN << " Setting yaw in " << frame1 << " frame." << RESET << std::endl;

    // frame1 is usually imu frame and what we get from the staticTransform is an identity matrix
    // if (frame1 == staticTransformsPtr_->getImuFrame()){ 
    //   yawR_W_I0 = yawR_W_frame1 * gtsam::Pose3(Eigen::Matrix4d::Identity()).rotation();}
    // else{
    //   yawR_W_I0 = yawR_W_frame1 * gtsam::Pose3(staticTransformsPtr_->get_ST_frame1_frame2(frame1, staticTransformsPtr_->getImuFrame())).rotation();
    // }


    yawR_W_I0 = yawR_W_frame1 * gtsam::Pose3(Eigen::Matrix4d::Identity()).rotation();
    // Locking
    const std::lock_guard<std::mutex> initYawAndPositionLock(initYawAndPositionMutex_);

    // IMU needs to be aligned before adding yaw the into the initial rotation matrix
    if (not alignedImuFlag_) {
        std::cout << YELLOW << "CoreInterface:: " << RED << " Tried to set initial yaw, but initial attitude is not yet set." << RESET
                << std::endl;
        return false;
        
    } else if (not yawAndPositionInited()) {
        velocity0 = velocity;
        yaw_W_I0_ = yawR_W_I0.yaw();
        std::cout << YELLOW << "CoreInterface:: " << GREEN << " Initial global yaw of imu in world has been set to (deg) "<< 180.0 * yaw_W_I0_ / M_PI << "." << RESET << std::endl;

        gtsam::Rot3 R_W_I0 = gtsam::Rot3::Ypr(yawR_W_I0.yaw(), imuAttitudePitch_, imuAttitudeRoll_);

        if (frame1 == frame2){W_t_W_I0_ = W_t_W_frame2;}
        else {W_t_W_I0_ = W_t_W_Frame1_to_W_t_W_Frame2_(W_t_W_frame2, frame2, staticTransformsPtr_->getImuFrame(), R_W_I0);}
        // Set Member Variables
        
        foundInitialYawAndPositionFlag_ = true;
        return true;
    } else {
        std::cout << YELLOW << "CoreInterface:: " << RED << " Tried to set initial yaw, but it has been set before." << RESET << std::endl;
        return false;
    }
}

bool CoreInterface::initYawAndPosition(const Eigen::Matrix4d& T_O_frame, const std::string& frameName) {
    gtsam::Pose3 T_O_frame_gtsam(T_O_frame);
    double velocity;
    return initYawAndPosition(T_O_frame_gtsam.rotation().yaw(),velocity, frameName, T_O_frame.block<3, 1>(0, 3), frameName);
}


void CoreInterface::addImuMeasurementAndPublishState_(const Eigen::Vector3d& linearAcc, const Eigen::Vector3d& angularVel,
                                                          const double imuTimeK ) {
  static int imuCabinCallbackCounter__ = -1;

  ++imuCabinCallbackCounter__;

  std::shared_ptr<InterfacePrediction> predictionPtr;

  bool success = addImuMeasurement(linearAcc, angularVel,imuTimeK, predictionPtr);

  // std::cout << YELLOW << "CoreInterface:: " << RESET << " IMU factor added " <<success<< std::endl;

  if (success) {
    publishStateAndMeasureTime_(imuTimeK, predictionPtr->T_Ik_Ikm1, predictionPtr->T_O_Ik, predictionPtr->I_v_W_I, predictionPtr->I_w_W_I,predictionPtr->CovX,predictionPtr->CovV,predictionPtr->AccBias,predictionPtr->GyroBias);
  }
}


void CoreInterface::publishStateAndMeasureTime_(const double imuTimeK, const Eigen::Matrix4d& T_W_O, const Eigen::Matrix4d& T_O_Ik,
                                                    const Eigen::Vector3d& I_v_W_I, const Eigen::Vector3d& I_w_W_I,const Eigen::MatrixXd& CovX,
                                                    const Eigen::MatrixXd& CovV,const Eigen::Vector3d& AccBias,const Eigen::Vector3d& GyroBias) {
  // Define variables for timing
  std::chrono::time_point<std::chrono::high_resolution_clock> startLoopTime;
  std::chrono::time_point<std::chrono::high_resolution_clock> endLoopTime;

  startLoopTime = std::chrono::high_resolution_clock::now();

  // std::cout << YELLOW << "Coreinterface:: " << RESET << "Inside _Publish State" << std::endl;

  publishState_(imuTimeK, T_W_O, T_O_Ik, I_v_W_I, I_w_W_I,CovX,CovV,AccBias,GyroBias);

  endLoopTime = std::chrono::high_resolution_clock::now();
  if (std::chrono::duration_cast<std::chrono::microseconds>(endLoopTime - startLoopTime).count() > (1e6 / factorConfigPtr_->imuRate / 2.0)) {
    std::cout << YELLOW << "GMsf-Interface" << RED<< " Publishing state took "
              << std::chrono::duration_cast<std::chrono::microseconds>(endLoopTime - startLoopTime).count()
              << " microseconds, which is slower than double IMU-rate (" << (1e6 / factorConfigPtr_->imuRate / 2.0) << " microseconds)."
              << RESET << std::endl;
  }
}

bool CoreInterface::addImuMeasurement(const Eigen::Vector3d& linearAcc, const Eigen::Vector3d& angularVel, const double imuTimeK,
                                 std::shared_ptr<InterfacePrediction>& predictionPtr)
{
    // Static Members
    static gtsam::Pose3 T_W_I_km1__;
    static int imuCallbackCounter__ = -1;

    // Increase counter
    ++imuCallbackCounter__;

    double imuTimeKm1 = imuTimeK_;
    imuTimeK_ = imuTimeK;

    // Filter out imu messages with same time stamp
    if (std::abs(imuTimeK_ - imuTimeKm1) < 1e-8) {
        std::cout << YELLOW << " CoreInterface:: " << RED << " Imu time " << std::setprecision(14) << imuTimeK << " was repeated." << RESET
                << std::endl;
        return false;
    }

    gtsam::Vector6 imuMeas;
    imuMeas << linearAcc(0),linearAcc(1),linearAcc(2),angularVel(0),angularVel(1),angularVel(2);


    // Add measurement to buffer
    corePtr_->addToIMUBuffer(imuTimeK, imuMeas);

    // Variable of odometry
    gtsam::NavState T_W_Ik_nav;

    if (!yawAndPositionInited()) 
    {  // Gravity Aligned but not yaw-aligned
        if (imuMeasBeforeInit % int(factorConfigPtr_->imuRate) == 0) 
        {
            std::cout << YELLOW << "CoreInterface:: " << RESET << " IMU callback waiting for initialization of global yaw and initial position."
                        << std::endl;
        }
      return false;
        
    } else if (!initedGraphFlag_) 
    {  // Initialization
      initGraph_(imuTimeK);
      std::cout << YELLOW << "CoreInterface:: " << GREEN << " ...graph is initialized." << RESET << std::endl;
      return false;
    }
    else {
      // Loop variables
      relocalizationFlag = false;  // Edited by corePtr_->addImuFactorAndGetState
      normalOperationFlag_ = true;
      // Add IMU factor and get propagated state
      T_W_Ik_nav = corePtr_->addImuFactorAndGetState(imuTimeK, relocalizationFlag);
    }

    
    // std::cout << YELLOW << "Coreinterface:: " << RESET << "IMU Factor Added" << std::endl;

    const State& OptimizedState = corePtr_->getGraphState();
    // Assign poses and velocities ---------------------------------------------------
    T_W_Ik_ = T_W_Ik_nav.pose();
    I_v_O_I_ = T_W_Ik_nav.bodyVelocity();
    I_w_O_I_ = OptimizedState.get_imuBias().correctGyroscope(angularVel);
    imuAttitudeRoll_ =   T_W_Ik_.rotation().roll();
    imuAttitudePitch_ =  T_W_Ik_.rotation().pitch();


    gtsam::Matrix CovX = OptimizedState.get_CovarianceX();
    gtsam::Matrix CovV = OptimizedState.get_CovarianceV();    
    acc_bias = OptimizedState.get_imuBias().accelerometer();
    gyro_bias = OptimizedState.get_imuBias().gyroscope();

    if (relocalizationFlag) {
      // Print
      std::cout << YELLOW << "GMsf" << GREEN << " Relocalization is needed. Publishing to map->odom." << RESET << std::endl;
      // For this computation step assume T_O_Ik ~ T_O_Ikm1
      gtsam::Pose3 T_I_O_km1 = T_W_I_km1__.inverse() * T_W_O_;
      
      T_W_O_ = T_W_Ik_ * T_I_O_km1;

      relocalizationFlag = false;
    
    }
     
    T_O_Ik = T_W_O_.inverse() * T_W_Ik_;

    // Publish
    predictionPtr =
        std::make_shared<InterfacePrediction>(T_W_O_.matrix(), T_O_Ik.matrix(), Eigen::Vector3d(I_v_O_I_), Eigen::Vector3d(I_w_O_I_),Eigen::MatrixXd(CovX),Eigen::MatrixXd(CovV),acc_bias,gyro_bias);

    return true;
}

void CoreInterface::addDualGnssPositionMeasurement(const UnaryMeasurement3D& W_t_W_frameF, const Eigen::Vector3d& W_t_W_frame_km1F,
                                              const Eigen::Vector3d& estCovarianceXYZF,const UnaryMeasurement3D& W_t_W_frameR, const Eigen::Vector3d& W_t_W_frame_km1R,
                                              const Eigen::Vector3d& estCovarianceXYZR,const UnaryMeasurement1D& meas_yaw_W_I,
                                              const UnaryMeasurement1D& meas_pitch_W_I,int chosen_sensor){
  // Only take actions if graph has been initialized
  if (!initedGraphFlag_) {
    
    std::cout << YELLOW << "CoreInterface:: " << RED << "GRAPH Not initialized" << std::endl;
    return;
  }
  
  // Case for Both GNSS to be seen as Accurate
  if (chosen_sensor == 1){
    
    addGnssPositionMeasurement(W_t_W_frameF);
    addGnssPositionMeasurement(W_t_W_frameR);
    addGnssHeadingMeasurement(meas_yaw_W_I);
    // addGnssPitchMeasurement(meas_pitch_W_I);
    gnssFailureCounter_  = 0;

    std::cout << YELLOW << "CoreInterface:: " << GREEN << " Both GNSS Measurement Added to the Graph"<<RESET << std::endl;
    gnssUsed_ = true;
  }

  // If both GNSS are not working, check if anyone of them have 
  else if (chosen_sensor == 2){
    addGnssPositionMeasurement(W_t_W_frameF);
    std::cout << YELLOW << "CoreInterface:: " << GREEN << " Only Front GNSS Measurement Added to the Graph"<<RESET << std::endl;
    gnssUsed_ = true;
    gnssFailureCounter_  = 0;
  
  }
  
  else if (chosen_sensor == 3){
    addGnssPositionMeasurement(W_t_W_frameR);
    gnssUsed_ = true;
    // ++gnssFailureCounter_;
    std::cout << YELLOW << "CoreInterface:: " << GREEN << " Only Rear GNSS Measurement Added to the Graph"<<RESET << std::endl;
    gnssFailureCounter_  = 0;
  }
  else if(chosen_sensor ==4 ) {
    
    
    gnssUsed_ = false;
    ++gnssFailureCounter_;
    std::cout << YELLOW << "CoreInterface:: " << RED << "--Both GNSS not added-- "<<"Failure Counter :: "<<gnssFailureCounter_<<RESET << std::endl;
    
  }
  else {

    gnssUsed_ = false;
    ++gnssFailureCounter_;
    std::cout << RED << "CoreInterface:: " << RED << "Chosen Sensor Failure Value must be within 0-4 "<<"Failure Counter :: "<<gnssFailureCounter_<<RESET << std::endl;
    
  }
  // Optimize
    // {
    //   // Mutex for optimizeGraph Flag
    //   const std::lock_guard<std::mutex> optimizeGraphLock(optimizeGraphMutex_);
    //   optimizeGraphFlag_ = true;
    // }
}


void CoreInterface::addDynamicMeasurement(double timeK, Eigen::Vector2d velocities, Eigen::Vector2d Noises){

  if (!initedGraphFlag_) {
    return;
  }
  
  corePtr_->addDynamicVelocitiesToMainGraph(timeK, velocities, Noises);

}


void CoreInterface::addsingleGnssPositionMeasurement(const UnaryMeasurement3D& W_t_W_frame,const Eigen::Vector3d& lastPosition,
                                      const Eigen::Vector3d& estCovarianceXYZ,const bool use_gps) 
{
  // Only take actions if graph has been initialized
  if (!initedGraphFlag_) {
    
    std::cout << YELLOW << "CoreInterface:: " << RED << "GRAPH Not initialized"<<RESET << std::endl;
    return;
  }

  if (use_gps){
    addGnssPositionMeasurement(W_t_W_frame);
    
    gnssUsed_ = true;
    //++gnssFailureCounter_;
    gnssFailureCounter_  = 0;
    std::cout << YELLOW << "CoreInterface:: " << GREEN << "--GNSS Added --"<<"Failure Counter :: "<<gnssFailureCounter_<<RESET << std::endl;

    {
      // Mutex for optimizeGraph Flag
      const std::lock_guard<std::mutex> optimizeGraphLock(optimizeGraphMutex_);
      optimizeGraphFlag_ = true;
    }
  }
  else 
  {
    gnssUsed_ = false;
    ++gnssFailureCounter_;
    std::cout << YELLOW << "CoreInterface:: " << RED << "--GNSS not added-- "<<"Failure Counter :: "<<gnssFailureCounter_ <<RESET<< std::endl;
  }
}


void CoreInterface::addGnssPositionMeasurement(const UnaryMeasurement3D& W_t_W_frame) {
  // Only take actions if graph has been initialized
  if (!initedGraphFlag_) {
    return;
  }

  // Add unary factor
  gtsam::Point3 W_t_W_I = W_t_W_Frame1_to_W_t_W_Frame2_(W_t_W_frame.measurementVector(), W_t_W_frame.frameName(),
                                                        staticTransformsPtr_->getImuFrame(), T_W_Ik_.rotation());
  std::cout <<YELLOW <<"CoreInterface:: : "<< GREEN << " GPS W_t_W_I :: " << RESET << W_t_W_I(0)<< ","<< W_t_W_I(1)<< ","<< W_t_W_I(2) << std::endl;
  if (corePtr_->getStateKey() == 0) {
    return;
  }
  corePtr_->addGnssPositionUnaryFactorToMainGraph(W_t_W_frame.timeK(), W_t_W_frame.measurementRate(), W_t_W_frame.measurementNoise(), W_t_W_I);
}

void CoreInterface::addGnssHeadingMeasurement(const UnaryMeasurement1D& yaw_W_frame) {
  // Only take actions if graph has been initialized
  if (!initedGraphFlag_) {
    return;
  }

  // Transform yaw to imu frame
  gtsam::Rot3 yawR_W_frame = gtsam::Rot3::Yaw(yaw_W_frame.measurementValue());
  gtsam::Rot3 yawR_W_I0 =
      yawR_W_frame ;
      // *
      // gtsam::Pose3(staticTransformsPtr_->rv_T_frame1_frame2(yaw_W_frame.frameName(), staticTransformsPtr_->getImuFrame())).rotation();

  corePtr_->addGnssHeadingFactorToMainGraph(yaw_W_frame.timeK(), yaw_W_frame.measurementRate(), yaw_W_frame.measurementNoise(),
                                          yawR_W_I0.yaw());
  
}

void CoreInterface::addGnssPitchMeasurement(const UnaryMeasurement1D& pitch_W_frame) {
  // Only take actions if graph has been initialized
  if (!initedGraphFlag_) {
    return;
  }

  // Transform yaw to imu frame
  gtsam::Rot3 pitchR_W_frame = gtsam::Rot3::Pitch(pitch_W_frame.measurementValue());
  gtsam::Rot3 pitchR_W_I0 =
      pitchR_W_frame ;
      // *
      // gtsam::Pose3(staticTransformsPtr_->rv_T_frame1_frame2(yaw_W_frame.frameName(), staticTransformsPtr_->getImuFrame())).rotation();

  corePtr_->addGnssPitchFactorToMainGraph(pitch_W_frame.timeK(), pitch_W_frame.measurementRate(), pitch_W_frame.measurementNoise(),
                                          pitchR_W_I0.pitch());
  
}

void CoreInterface::addZeroMotionMeasurement(double timekm1, double timek,Eigen::Vector3d biasA, Eigen::Vector3d biasW) {
  // Only take actions if graph has been initialized
  if (!initedGraphFlag_) {
    return;
  }
  ++staticCallCounter_;

  corePtr_->addZeroMotionFactorToMainGraph(timekm1,timek,biasA,biasW);

  if (staticCallCounter_%10 == 0){

    {
    // Mutex for optimizeGraph Flag
    const std::lock_guard<std::mutex> optimizeGraphLock(optimizeGraphMutex_);
    optimizeGraphFlag_ = true;
  }

  }
  
}

void CoreInterface::addDualLidarOdometryMeasurement(const UnaryMeasurement6D& odometryKm1, const UnaryMeasurement6D& odometryK,
                                          const Eigen::Matrix<double, 6, 1>& poseBetweenNoise,bool gpsOriented) {

  if (!initedGraphFlag_) {
    return;
  }

  // Static variables
  static gtsam::Key lastDeltaMeasurementKey__;

  // Move from Lidar_km1 -- Lidar_k to IMU_km1 to IMU_k
    Eigen::Matrix4d T_Lkm1_Lk = odometryKm1.measurementPose().inverse() * odometryK.measurementPose();
    Eigen::Matrix4d T_Ikm1_Ik = staticTransformsPtr_->get_ST_frame1_frame2(staticTransformsPtr_->getImuFrame(), odometryKm1.frameName()) *
                                T_Lkm1_Lk *
                                staticTransformsPtr_->get_ST_frame1_frame2(odometryK.frameName(), staticTransformsPtr_->getImuFrame());

    // std::cout<<YELLOW<<"CoreInterface:: " << GREEN<< "Relative Odometry" << T_Ik_Ikm1<<std::endl;

    lastDeltaMeasurementKey__ = corePtr_->addLidarFactorToMainGraph(
        odometryKm1.timeK(), odometryK.timeK(), odometryK.measurementRate(), poseBetweenNoise, gtsam::Pose3(T_Ikm1_Ik));
  // Optimize
  {
    // Mutex for optimizeGraph Flag
    const std::lock_guard<std::mutex> optimizeGraphLock(optimizeGraphMutex_);
    optimizeGraphFlag_ = true;
  }

  if (!receivedLidarOdometryFlag_) {
    receivedLidarOdometryFlag_ = true;
  }
}

void CoreInterface::addSingleLidarPoseMeasurement(const UnaryMeasurement6D& odometryK){
    // Only take actions if graph has been initialized
  if (!initedGraphFlag_) {
    return;
  }
  
  corePtr_->addPoseUnaryFactorToMainGraph(odometryK.timeK(),odometryK.measurementRate(),
                                            odometryK.measurementNoise(),gtsam::Pose3(odometryK.measurementPose()));
  {
    // Mutex for optimizeGraph Flag
    const std::lock_guard<std::mutex> optimizeGraphLock(optimizeGraphMutex_);
    optimizeGraphFlag_ = true;
  }

}

void CoreInterface::addDualLidarOdometryMeasurement1(const UnaryMeasurement6D& odometryKm1, const UnaryMeasurement6D& odometryK,
                                          const Eigen::Matrix<double, 6, 1>& poseBetweenNoise,bool gpsOriented) {

  
  // Only take actions if graph has been initialized
  if (!initedGraphFlag_) {
    return;
  }

  // Static variables
  static gtsam::Key lastDeltaMeasurementKey__;

  if (gnssFailureCounter_ ==0){
    lidarUnaryFactorInitialized_ = false;
  }
  // Create Pseudo Unary Factor
  if (!gnssUsed_ && !lidarUnaryFactorInitialized_) {
    
    // Write current odometry pose to latest delta pose
    T_Wl_Lj_ = odometryK.measurementPose();

    // Calculate state still from globalGraph
    T_W_Ij_Graph_ = getOptimizedPose_();
    lidarUnaryFactorInitialized_ = true;
    std::cout << YELLOW << "CoreInterface:: " << GREEN << "Lidar Pseudo Unary Pose Initialized"<<RESET << std::endl;
    
  }  //
  else if (!gnssUsed_ && gnssFailureCounter_>1) {

    ++lidarPseudoPointcounter_;
    
    /// Delta pose
    Eigen::Matrix4d  T_Ij_Ik = (staticTransformsPtr_->get_ST_frame1_frame2(staticTransformsPtr_->getImuFrame(), odometryKm1.frameName()) *
                         T_Wl_Lj_.inverse() * odometryK.measurementPose() *
                         staticTransformsPtr_->get_ST_frame1_frame2(odometryK.frameName(), staticTransformsPtr_->getImuFrame()));

    
    Eigen::Matrix4d pseudo_T_O_Ik = T_W_Ij_Graph_.matrix() * T_Ij_Ik;
  
    std::shared_ptr<factor_fusion::UnaryMeasurement6D>odometryKPtr;
    odometryKPtr = std::make_unique<factor_fusion::UnaryMeasurement6D>(
        "Lidar 6D", odometryK.frameName(), int(odometryK.measurementRate()), odometryK.timeK(),
        pseudo_T_O_Ik,odometryK.measurementNoise());
    
    addSingleLidarPoseMeasurement(*odometryKPtr);

    std::cout << YELLOW << "CoreInterface:: " << GREEN << " Lidar Pseudo Unary Pose Added "<<RESET << std::endl;
    

  }
  else{
  // Move from Lidar_km1 -- Lidar_k to IMU_km1 to IMU_k
    Eigen::Matrix4d T_Lkm1_Lk = odometryKm1.measurementPose().inverse() * odometryK.measurementPose();
    Eigen::Matrix4d T_Ikm1_Ik = staticTransformsPtr_->get_ST_frame1_frame2(staticTransformsPtr_->getImuFrame(), odometryKm1.frameName()) *
                                T_Lkm1_Lk *
                                staticTransformsPtr_->get_ST_frame1_frame2(odometryK.frameName(), staticTransformsPtr_->getImuFrame());
    lastDeltaMeasurementKey__ = corePtr_->addLidarFactorToMainGraph(
        odometryKm1.timeK(), odometryK.timeK(), odometryK.measurementRate(), poseBetweenNoise, gtsam::Pose3(T_Ikm1_Ik));


  }

  //Optimize
  {
    // Mutex for optimizeGraph Flag
    const std::lock_guard<std::mutex> optimizeGraphLock(optimizeGraphMutex_);
    optimizeGraphFlag_ = true;
  }

  // if (!receivedOdometryFlag_) {
  //   receivedOdometryFlag_ = true;
  // }
}



bool CoreInterface::alignImu_() {
  gtsam::Rot3 imuAttitude;
  static int alignImuCounter__ = -1;
  ++alignImuCounter__;
  if (corePtr_->estimateAttitudeFromImu(factorConfigPtr_->imuGravityDirection, imuAttitude, gravityConstant_,
                                            factorConfigPtr_->gyroBiasPrior,factorConfigPtr_->accBiasPrior)) {
    imuAttitudeRoll_ = imuAttitude.roll();
    imuAttitudePitch_ = imuAttitude.pitch();
    std::cout << YELLOW << "CoreInterface:: " << RESET
              << " Attitude of IMU is initialized. Determined Gravity Magnitude: " << gravityConstant_ << std::endl;
    return true;
  } else {
    return false;
  }
}


// Graph initialization for roll & pitch from starting attitude, assume zero yaw
void CoreInterface::initGraph_(const double timeStamp_k) {
  // Calculate initial attitude;


  gtsam::Rot3 yawR_W_I0 = gtsam::Rot3::Yaw(yaw_W_I0_);
  
  gtsam::Rot3 R_W_I0 = gtsam::Rot3::Ypr(yawR_W_I0.yaw(), imuAttitudePitch_, imuAttitudeRoll_);

  std::cout << YELLOW << "CoreInterface:: " << GREEN
            << " Total initial IMU attitude is Roll/Pitch/Yaw in radians " << R_W_I0.rpy().transpose() << RESET
            << std::endl;

  // Gravity
  corePtr_->initImuPreIntegrator(gravityConstant_, factorConfigPtr_->imuGravityDirection);
  /// Add initial IMU translation based on intial orientation
  gtsam::Pose3 T_W_I0;

  T_W_I0 = gtsam::Pose3(R_W_I0, W_t_W_I0_);

  /// Initialize graph node
  corePtr_->initMainGraph(timeStamp_k,velocity0,T_W_I0);
  
  // Read initial pose from graph
  T_W_I0 = gtsam::Pose3(corePtr_->getGraphState().get_State().pose().matrix());
  std::cout << YELLOW << "CoreInterface::  " << GREEN << " INIT t(x,y,z): " << T_W_I0.translation().transpose()
            << ", RPY(deg): " << T_W_I0.rotation().rpy().transpose() << RESET << std::endl;

  std::cout << YELLOW << "CoreInterface:: " << RESET << " Factor graph key of very first node: " << corePtr_->getStateKey() << std::endl;

  // Write in tf member variable
  T_W_I0_ = T_W_I0;
  // Initialize global pose
  T_W_Ik_ = T_W_I0_;
  imuTimeK_ = timeStamp_k;
  // Set flag
  initedGraphFlag_ = true;
}

void CoreInterface::optimizeGraph_() {
  // Timing
  std::chrono::time_point<std::chrono::high_resolution_clock> startLoopTime;
  std::chrono::time_point<std::chrono::high_resolution_clock> endLoopTime;

  // While loop
  std::cout << YELLOW << "CoreInterface:: " << RESET << " Thread for updating graph is ready." << std::endl;
  while (!stopOptimizeGraphThread_) {
    bool optimizeGraphFlag = false;
    // Mutex for optimizeGraph Flag
    {
      // Lock
      const std::lock_guard<std::mutex> optimizeGraphLock(optimizeGraphMutex_);
      if (optimizeGraphFlag_) {
        optimizeGraphFlag = optimizeGraphFlag_;             // copy the global value to local one and set global to false so optimization doesnt keep on happening
        optimizeGraphFlag_ = false;
      }
    }

    if (optimizeGraphFlag) {
      // Get result
      startLoopTime = std::chrono::high_resolution_clock::now();
      double currentTime;
      gtsam::NavState optimizedNavState = corePtr_->optimizeAndGetState(currentTime);
      endLoopTime = std::chrono::high_resolution_clock::now();

      if (factorConfigPtr_->verboseLevel > 0) {
        std::cout << YELLOW << "CoreInterface:: " << GREEN << " Whole optimization loop took "
                  << std::chrono::duration_cast<std::chrono::milliseconds>(endLoopTime - startLoopTime).count() << " milliseconds."
                  << RESET << std::endl;
      }
      // Transform pose
      // TODO proper datatype
      T_W_I_opt_ = optimizedNavState.pose();
      optTime_ = currentTime;
      // std::cout<<YELLOW<<"Core Interface:: Optimized Translation value"<<(T_O_I_opt_).matrix().block<3, 1>(0, 3)<<RESET<<std::endl;

      long seconds = long(currentTime);

    }  // else just sleep for a short amount of time before polling again
    else {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
}

gtsam::Vector3 CoreInterface::W_t_W_Frame1_to_W_t_W_Frame2_(const gtsam::Point3& W_t_W_frame1, const std::string& frame1,
                                                       const std::string& frame2, const gtsam::Rot3& R_W_frame2) {
 

  
  const Eigen::Matrix4d& T_frame1_frame2 = staticTransformsPtr_->get_ST_frame1_frame2(frame1, frame2);
  const Eigen::Matrix4d& T_frame2_frame1 = staticTransformsPtr_->get_ST_frame1_frame2(frame2, frame1);  
  


  Eigen::Vector3d frame1_t_frame1_frame2 = T_frame1_frame2.block<3, 1>(0, 3);

  /// Global rotation
  gtsam::Rot3 R_W_frame1 = R_W_frame2 * gtsam::Pose3(T_frame2_frame1).rotation();

  /// Translation in global frame
  Eigen::Vector3d W_t_frame1_frame2 = R_W_frame1 * frame1_t_frame1_frame2;

  /// Shift observed Gnss position to IMU frame (instead of Gnss antenna)
  return W_t_W_frame1 + W_t_frame1_frame2;
}

}  // namespace factor_fusion
