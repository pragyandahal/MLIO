#include <factor_fusion/core/Core.hpp>

namespace factor_fusion::core {


    Core::Core(std::shared_ptr<FactorConfig> factorConfigPtr) : factorConfigPtr_(factorConfigPtr){

        imuBuffer_.setImuBufferLength(factorConfigPtr_->imuBufferLength);
        imuBuffer_.setImuRate(factorConfigPtr_->imuRate);
        imuBuffer_.setVerboseLevel(factorConfigPtr_->verboseLevel);

        // Initialize the smoother
        mainSmootherPtr_ = std::make_shared<gtsam::IncrementalFixedLagSmoother>(factorConfigPtr_->smootherLag); 
        mainSmootherPtr_->params().print("Core :: Factor Graph Parameters of  main graph.");

        // Initialize the buffers for the factors, values and the (key, time) map
        mainFactorsBufferPtr_ = std::make_shared<gtsam::NonlinearFactorGraph>();
        mainGraphValuesBufferPtr_ = std::make_shared<gtsam::Values>();
        mainGraphKeysTimestampsMapBufferPtr_ = std::make_shared<std::map<gtsam::Key,double>>();

        // Send Message that the Core is Constructed
        std::cout<<YELLOW<<"Core:: " << RESET << "---------------------Core is Constructed------------------" <<std::endl;

    }

    bool Core::initImuPreIntegrator(const double g, const std::string& imuGravityDirection){


        // Check whether the imu direction is up or down and create the preintegrationpointer
        if (imuGravityDirection == "up") {
            imuPreintegrationParamsPtr_ = gtsam::PreintegratedCombinedMeasurements::Params::MakeSharedU(g);  // ROS convention
        } else if (imuGravityDirection == "down") {
            imuPreintegrationParamsPtr_ = gtsam::PreintegratedCombinedMeasurements::Params::MakeSharedD(g);
        } else {
            throw std::runtime_error("Gravity direction must be either 'up' or 'down'.");
        }

        // Get the Noise Params
        gtsam::Matrix33 AccNoise = gtsam::Matrix33::Identity(3, 3);
        AccNoise(0,0) = factorConfigPtr_->accNoiseDensityx;
        AccNoise(1,1) = factorConfigPtr_->accNoiseDensityy;
        AccNoise(2,2) = factorConfigPtr_->accNoiseDensityz;

        gtsam::Matrix33 GyroNoise = gtsam::Matrix33::Identity(3, 3);
        GyroNoise(0,0) = factorConfigPtr_->gyroNoiseDensityx;
        GyroNoise(1,1) = factorConfigPtr_->gyroNoiseDensityy;
        GyroNoise(2,2) = factorConfigPtr_->gyroNoiseDensityz;


        imuPreintegrationParamsPtr_->setAccelerometerCovariance(AccNoise);
        imuPreintegrationParamsPtr_->setIntegrationCovariance(
            gtsam::Matrix33::Identity(3, 3) *
            factorConfigPtr_->integrationNoiseDensity);  

        /// Rotation
        imuPreintegrationParamsPtr_->setGyroscopeCovariance(GyroNoise);
        
        /// Bias
        imuPreintegrationParamsPtr_->setBiasAccCovariance(gtsam::Matrix33::Identity(3, 3) * factorConfigPtr_->accBiasRandomWalk);
        imuPreintegrationParamsPtr_->setBiasOmegaCovariance(gtsam::Matrix33::Identity(3, 3) * factorConfigPtr_->gyroBiasRandomWalk);
        imuPreintegrationParamsPtr_->biasAccOmegaInt = gtsam::Matrix66::Identity(6, 6) * factorConfigPtr_->biasAccOmegaPreint;  // covariance of bias used for preintegration

        // Use previously defined prior for gyro
        imuBiasPriorPtr_ = std::make_shared<gtsam::imuBias::ConstantBias>(factorConfigPtr_->accBiasPrior, factorConfigPtr_->gyroBiasPrior);

        // Init Pre-integrators for prediction and optimization
        predictionImuPreintegratorPtr_ = std::make_shared<gtsam::PreintegratedCombinedMeasurements>(imuPreintegrationParamsPtr_, *imuBiasPriorPtr_);
        optimizationImuPreintegratorPtr_ = std::make_shared<gtsam::PreintegratedCombinedMeasurements>(imuPreintegrationParamsPtr_, *imuBiasPriorPtr_);
        imuPreintegrationParamsPtr_->print("IMU Preintegration Parameters:");

        return true;
    }

    bool Core::initMainGraph(const double& TimeK, const double& velocity ,const gtsam::Pose3& initialPose)
    {
        // Set the relinearization threshold for the Graph
        gtsam::FastMap<char, gtsam::Vector> relinTh;
        relinTh['x'] = (gtsam::Vector(6) << factorConfigPtr_->rotationReLinTh, factorConfigPtr_->rotationReLinTh, factorConfigPtr_->rotationReLinTh,
                        factorConfigPtr_->positionReLinTh, factorConfigPtr_->positionReLinTh, factorConfigPtr_->positionReLinTh)
                            .finished();
        relinTh['v'] =
            (gtsam::Vector(3) << factorConfigPtr_->velocityReLinTh, factorConfigPtr_->velocityReLinTh, factorConfigPtr_->velocityReLinTh).finished();
        relinTh['b'] = (gtsam::Vector(6) << factorConfigPtr_->accBiasReLinTh, factorConfigPtr_->accBiasReLinTh, factorConfigPtr_->accBiasReLinTh,
                  factorConfigPtr_->gyroBiasReLinTh, factorConfigPtr_->gyroBiasReLinTh, factorConfigPtr_->gyroBiasReLinTh)
                     .finished();

        
        isamParams_.relinearizeThreshold = relinTh;
        isamParams_.factorization = gtsam::ISAM2Params::QR;  
        
        isamParams_.findUnusedFactorSlots = factorConfigPtr_->findUnusedFactorSlots;
        isamParams_.enableDetailedResults = factorConfigPtr_->enableDetailedResults;
        isamParams_.relinearizeSkip = factorConfigPtr_->relinearizeSkip;
        isamParams_.enableRelinearization = factorConfigPtr_->enableRelinearization;
        isamParams_.evaluateNonlinearError = factorConfigPtr_->evaluateNonlinearError;
        isamParams_.cacheLinearizedFactors = factorConfigPtr_->cacheLinearizedFactors;
        isamParams_.enablePartialRelinearizationCheck = factorConfigPtr_->enablePartialRelinearizationCheck;


        auto priorPoseNoise =
            gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(6) << 1e-3, 1e-3, 1e-3, 1e-6, 1e-6, 1e-6).finished());  // rad,rad,rad,m, m, m
        auto priorVelocityNoise = gtsam::noiseModel::Isotropic::Sigma(3, 1e-3);                                        // m/s
        auto priorBiasNoise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(6) << 1e-3, 1e-3, 1e-3, 1e-3, 1e-3, 1e-3).finished());

        // Initial estimate
        gtsam::Values valuesEstimate;
        std::cout << YELLOW << "Core:: " << RESET << " Initial Pose: " << initialPose <<" Initial Velocity: " << gtsam::Vector3(velocity, 0, 0).transpose()<<std::endl;
        valuesEstimate.insert(gtsam::symbol_shorthand::X(stateKey_), initialPose);
        valuesEstimate.insert(gtsam::symbol_shorthand::V(stateKey_), gtsam::Vector3(velocity, 0, 0));
        valuesEstimate.insert(gtsam::symbol_shorthand::B(stateKey_), *imuBiasPriorPtr_);

        std::shared_ptr<std::map<gtsam::Key, double>> priorKeyTimestampMapPtr = std::make_shared<std::map<gtsam::Key, double>>();

        writeValueKeysToKeyTimeStampMap_(valuesEstimate,TimeK, priorKeyTimestampMapPtr);

        // Initialize both graphs
        /// main Factors
        mainFactorsBufferPtr_->resize(0);
        mainFactorsBufferPtr_->emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(
            gtsam::symbol_shorthand::X(stateKey_), initialPose,
            priorPoseNoise);  // POSE - PriorFactor format is (key,value,matrix) value is same type as type of PriorFactor
        mainFactorsBufferPtr_->emplace_shared<gtsam::PriorFactor<gtsam::Vector3>>(gtsam::symbol_shorthand::V(stateKey_),
                                                                                    gtsam::Vector3(velocity, 0, 0),
                                                                                    priorVelocityNoise);  // VELOCITY
        mainFactorsBufferPtr_->emplace_shared<gtsam::PriorFactor<gtsam::imuBias::ConstantBias>>(gtsam::symbol_shorthand::B(stateKey_),
                                                                                            *imuBiasPriorPtr_,
                                                                                            priorBiasNoise);  // BIAS

        // Update Initially 
        mainSmootherPtr_->update(*mainFactorsBufferPtr_, valuesEstimate, *priorKeyTimestampMapPtr);
        

        mainFactorsBufferPtr_->resize(0);

        // TODO Find a way to initialize these values

        gtsam::Matrix initialCovX;
        // initialCovX.setZero();
        // initialCovX.diagonal() << 1e-3, 1e-3, 1e-3, 1e-6, 1e-6, 1e-6;
        gtsam::Matrix initialCovV;
        // initialCovV.setZero();
        // initialCovV.diagonal() << 1e-3, 1e-3, 1e-3;
        gtsam::Matrix initialCovB;
        // initialCovB.setZero();
        // initialCovB.diagonal() << 1e-3, 1e-3, 1e-3, 1e-6, 1e-6, 1e-6;

        graphState_.updateNavStateAndBias(stateKey_,TimeK, gtsam::NavState(initialPose, gtsam::Vector3(0, 0, 0)), *imuBiasPriorPtr_,initialCovX,initialCovV,initialCovB);
        imuPropagatedState_ = gtsam::NavState(initialPose, gtsam::Vector3(0, 0, 0));
        return true;
    }


    gtsam::NavState Core::addImuFactorAndGetState (const double imuTimeK, bool& relocalizationFlag)
    {
        gtsam::Key oldKey;
        gtsam::Key newKey;

        {
            const std::lock_guard<std::mutex> operateOnGraphDataLock(operateOnGraphDataMutex_);
            // Write current time
            stateTime_ = imuTimeK;
            

            // Get new key
            oldKey = stateKey_;
            newKey = newStateKey_();

    

            // Add to key buffer
            imuBuffer_.addToKeyBuffer(imuTimeK, newKey);

            

            // Get last two measurements from buffer to determine dt
            // Instead of Just taking just two measurements, we can define the ways to acquire the IMU measurements form the last time instances
            // to this time instance  so that the collected IMU measurements can be sent to the Integrator 
            TimeToImuMap imuMeas;
            if (factorConfigPtr_->defineStateAtFullImuRate_)
            {   
                imuBuffer_.getLastTwoMeasurements(imuMeas);
                
            }
            else
            {
                imuBuffer_.getIMUMeasurementsBetweenStamps(stateTimeKm1_,stateTime_,imuMeas);
            }
            updateImuIntegrators_(imuMeas);
            

            imuPropagatedState_ = predictionImuPreintegratorPtr_->predict(imuPropagatedState_, graphState_.get_imuBias());

            

            gtsam::CombinedImuFactor imuFactor(gtsam::symbol_shorthand::X(oldKey), gtsam::symbol_shorthand::V(oldKey),
                                       gtsam::symbol_shorthand::X(newKey), gtsam::symbol_shorthand::V(newKey),
                                       gtsam::symbol_shorthand::B(oldKey), gtsam::symbol_shorthand::B(newKey), *predictionImuPreintegratorPtr_);
            bool success = addFactorToGraph_<const gtsam::CombinedImuFactor*>(mainFactorsBufferPtr_, &imuFactor, imuTimeK);

            // Add IMU values
            gtsam::Values valuesEstimate;
            valuesEstimate.insert(gtsam::symbol_shorthand::X(newKey), imuPropagatedState_.pose());
            valuesEstimate.insert(gtsam::symbol_shorthand::V(newKey), imuPropagatedState_.velocity()); 
            valuesEstimate.insert(gtsam::symbol_shorthand::B(newKey), graphState_.get_imuBias());
            mainGraphValuesBufferPtr_->insert(valuesEstimate);

            writeValueKeysToKeyTimeStampMap_(valuesEstimate, imuTimeK, mainGraphKeysTimestampsMapBufferPtr_);

            

            // Avoid growing of buffers
            int numKeysinBuffer = factorConfigPtr_->smootherLag * factorConfigPtr_->imuRate;
            if (mainGraphValuesBufferPtr_->size() > (3 * numKeysinBuffer)) {
                long keyToDelete = newKey - numKeysinBuffer;
                gtsam::Symbol xKeyToFilter = gtsam::symbol_shorthand::X(keyToDelete);
                gtsam::Symbol vKeyToFilter = gtsam::symbol_shorthand::V(keyToDelete);
                gtsam::Symbol bKeyToFilter = gtsam::symbol_shorthand::B(keyToDelete);

                // Values
                mainGraphValuesBufferPtr_->erase(xKeyToFilter);
                mainGraphValuesBufferPtr_->erase(vKeyToFilter);
                mainGraphValuesBufferPtr_->erase(bKeyToFilter);
                // KeyTimeMaps
                mainGraphKeysTimestampsMapBufferPtr_->erase(xKeyToFilter);
                mainGraphKeysTimestampsMapBufferPtr_->erase(vKeyToFilter);
                mainGraphKeysTimestampsMapBufferPtr_->erase(bKeyToFilter);
                // Factors
                if (factorConfigPtr_->verboseLevel > 4) {
                    std::cout << YELLOW << "Core:: " << RESET << " All keys before human readable key " << xKeyToFilter.index()
                            << " have to be removed." << std::endl;
                    std::cout << YELLOW << "Core:: " << RESET
                            << " Number of Factors before erasing:  " << mainFactorsBufferPtr_->size() << std::endl;
                }
                for (auto factorIterator = mainFactorsBufferPtr_->begin(); factorIterator != mainFactorsBufferPtr_->end(); ++factorIterator) {
                    for (int i = 0; i < (*factorIterator)->keys().size(); ++i) {
                    gtsam::Symbol thisKey = (*factorIterator)->keys()[i];
                    if (thisKey.index() <= keyToDelete) {
                        mainFactorsBufferPtr_->erase(factorIterator);
                        if (factorConfigPtr_->verboseLevel > 3) {
                        std::cout << YELLOW << "Core:: " << RESET << GREEN << " Erased factor for key number " << RESET
                                    << thisKey.index() << std::endl;
                        }
                    }
                    }
                }
                if (factorConfigPtr_->verboseLevel > 4) {
                    std::cout << YELLOW << "Core:: " << RESET
                            << " Number of Factors after erasing:  " << mainFactorsBufferPtr_->size() << std::endl;
                }
            }

            // // Relocalization Command           // TODO:: define when to do the relocalization
            // if (!sentRelocalizationCommandAlready_ && relocalizationNeed_) {
            //     relocalizationFlag = true;
            //     sentRelocalizationCommandAlready_ = true;
            // } else {
            //     relocalizationFlag = false;
            // }

        }
        return imuPropagatedState_;
    }

    gtsam::Key Core::addLidarFactorToMainGraph(const double lidarTimeKm1, const double lidarTimeK, const double rate,
                                                           const Eigen::Matrix<double, 6, 1>& poseBetweenNoise, const gtsam::Pose3& pose) {
        // Find corresponding keys in graph
        double maxLidarTimestampDistance = 1.0 / rate + 2.0 * factorConfigPtr_->maxSearchDeviation;
        gtsam::Key closestLidarKeyKm1, closestLidarKeyK;

        if (!findGraphKeys_(maxLidarTimestampDistance, lidarTimeKm1, lidarTimeK, closestLidarKeyKm1, closestLidarKeyK, "lidar delta")) {
            std::cerr << YELLOW << "Core:: " << RED << " Current key: " << stateKey_
                    << " , PoseBetween factor not added to graph at key " << closestLidarKeyK << RESET << std::endl;
            return closestLidarKeyK;
        }

        // Create noise model
        assert(poseBetweenNoise.size() == 6);
        auto noise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(6) << poseBetweenNoise(0), poseBetweenNoise(1), poseBetweenNoise(2),
                                                            poseBetweenNoise(3), poseBetweenNoise(4), poseBetweenNoise(5))
                                                            .finished());  // rad,rad,rad,m,m,m
        auto errorFunction = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(1.5), noise);

        // Create pose between factor and add it
        gtsam::BetweenFactor<gtsam::Pose3> poseBetweenFactor(gtsam::symbol_shorthand::X(closestLidarKeyKm1),
                                                            gtsam::symbol_shorthand::X(closestLidarKeyK), pose, errorFunction);

        // Write to graph
        bool success =
            addFactorSafelyToGraph_<const gtsam::BetweenFactor<gtsam::Pose3>*>(mainFactorsBufferPtr_, &poseBetweenFactor, lidarTimeKm1);

        // Print summary
        if (!success) {
            std::cout << YELLOW << "Core:: " << RESET << " Current key: " << stateKey_ << "," << YELLOW
                    << " LiDAR PoseBetween factor NOT added between key " << closestLidarKeyKm1 << " and key " << closestLidarKeyK << RESET
                    << std::endl;
        } else if (factorConfigPtr_->verboseLevel > 1) {
            std::cout << YELLOW << "Core:: " << RESET << " Current key: " << stateKey_ << "," << GREEN
                    << " LiDAR PoseBetween factor added between key " << closestLidarKeyKm1 << " and key " << closestLidarKeyK << RESET
                    << std::endl;
        }

        return closestLidarKeyK;
    }

void Core::addPoseUnaryFactorToMainGraph(const double lidarTimeK, const double rate,
                                                   const Eigen::Matrix<double, 6, 1>& poseUnaryNoise, const gtsam::Pose3& unaryPose) {
        // Find closest key in existing graph
        double closestGraphTime;
        gtsam::Key closestKey;

        if (!imuBuffer_.getClosestKeyAndTimestamp(closestGraphTime, closestKey, "global lidar unary", factorConfigPtr_->maxSearchDeviation,
                                                    lidarTimeK)) {
            std::cerr << YELLOW << "GMsf-Core" << RED << " Not adding lidar unary constraint to graph." << RESET
                    << std::endl;
            return;
        }

        assert(poseUnaryNoise.size() == 6);
        auto noise = gtsam::noiseModel::Diagonal::Sigmas(
            (gtsam::Vector(6) << poseUnaryNoise(0), poseUnaryNoise(1), poseUnaryNoise(2), poseUnaryNoise(3), poseUnaryNoise(4), poseUnaryNoise(5))
                .finished());  // rad,rad,rad,x,y,z
        auto errorFunction = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(1.5), noise);

        // Unary factor
        gtsam::PriorFactor<gtsam::Pose3> poseUnaryFactor(gtsam::symbol_shorthand::X(closestKey), unaryPose, errorFunction);

        // Write to graph
        bool success = addFactorSafelyToGraph_<const gtsam::PriorFactor<gtsam::Pose3>*>(mainFactorsBufferPtr_, &poseUnaryFactor, lidarTimeK);

        // Print summary
        if (!success) {
            std::cout << YELLOW << "GMsf-Core" << RESET << " Current key " << stateKey_ << YELLOW
                    << " LiDAR unary factor NOT added to key " << closestKey << RESET << std::endl;
        } else if (factorConfigPtr_->verboseLevel > 0) {
            std::cout << YELLOW << "GMsf-Core" << RESET << " Current key " << stateKey_ << GREEN
                    << " LiDAR unary factor added to key " << closestKey << RESET << std::endl;
        }
    }

    void Core::addGnssPositionUnaryFactorToMainGraph(double gnssTimeK, const double rate, const Eigen::Vector3d& gnssPositionUnaryNoise,
                                              const gtsam::Vector3& position) {
        // Find closest key in existing graph
        double closestGraphTime;
        gtsam::Key closestKey;
        if (!imuBuffer_.getClosestKeyAndTimestamp(closestGraphTime, closestKey, "Gnss Unary", factorConfigPtr_->maxSearchDeviation, gnssTimeK)) {
            std::cerr << YELLOW << "Core:: " << RED << " Not adding gnss unary constraint to graph." << RESET
                    << std::endl;
            return;
        }

        // Create noise model
        auto noise = gtsam::noiseModel::Diagonal::Sigmas(
            (gtsam::Vector(3) << gnssPositionUnaryNoise[0], gnssPositionUnaryNoise[1], gnssPositionUnaryNoise[2])
                .finished());  // rad,rad,rad,m,m,m
        auto tukeyErrorFunction = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(0.5), noise);

        // Create unary factor and add it
        gtsam::GPSFactor gnssPositionUnaryFactor(gtsam::symbol_shorthand::X(closestKey), position, tukeyErrorFunction);

        // Write to graph
        bool success = addFactorSafelyToGraph_<const gtsam::GPSFactor*>(mainFactorsBufferPtr_, &gnssPositionUnaryFactor, gnssTimeK);

        // Print summary
        if (!success) {
            std::cout << YELLOW << "Core:: " << RESET << " Current key " << stateKey_ << YELLOW
                    << ", Gnss position factor NOT added to key " << closestKey << RESET << std::endl;
        } else if (factorConfigPtr_->verboseLevel > 1) {
            std::cout << YELLOW << "Core:: " << RESET << " Current key " << stateKey_ << GREEN
                    << ", Gnss position factor added to key " << closestKey << RESET << std::endl;
        }
    }

    void Core::addGnssHeadingFactorToMainGraph(double gnssTimeK, const double rate, const double gnssHeadingUnaryNoise,
                                             const double measuredYaw) {
        // Print information
        if (factorConfigPtr_->verboseLevel > 2) {
            std::cout << YELLOW << "Core:: " << RESET << " Current key " << stateKey_ << std::setprecision(14)
                    << ", Gnss yaw measurement at time stamp " << gnssTimeK << " is: " << measuredYaw << std::endl;
        }

        // Find closest key in existing graph
        double closestGraphTime;
        gtsam::Key closestKey;
        if (!imuBuffer_.getClosestKeyAndTimestamp(closestGraphTime, closestKey, "Gnss Heading", factorConfigPtr_->maxSearchDeviation, gnssTimeK)) {
            std::cerr << YELLOW << "Core:: " << RED << " Not adding gnss heading constraint to graph." << RESET
                    << std::endl;
            return;
        }

        auto noise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(1) << gnssHeadingUnaryNoise).finished());  // rad,rad,rad,m,m,m
        auto tukeyErrorFunction = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(0.5), noise);

        factors::HeadingFactor gnssHeadingUnaryFactor(gtsam::symbol_shorthand::X(closestKey), measuredYaw, tukeyErrorFunction);

        // Write to graph
        bool success = addFactorSafelyToGraph_<const factors::HeadingFactor*>(mainFactorsBufferPtr_, &gnssHeadingUnaryFactor, gnssTimeK);

        // Print summary
        if (!success) {
            std::cout << YELLOW << "Core:: " << RESET << " Current key " << stateKey_ << YELLOW
                    << " Gnss heading factor is NOT added to key " << closestKey << RESET << std::endl;
        } else if (factorConfigPtr_->verboseLevel > 0) {
            std::cout << YELLOW << "Core:: " << RESET << " Current key " << stateKey_ << GREEN
                    << " Gnss heading factor is added to key " << closestKey << RESET << std::endl;
        }
    }


    void Core::addDynamicVelocitiesToMainGraph(double timeK, Eigen::Vector2d velocities,Eigen::Vector2d dynaVeloNoise){

        // Print information
        if (factorConfigPtr_->verboseLevel > 2) {
            std::cout << YELLOW << "Core:: " << RESET << " Current key " << stateKey_ << std::setprecision(14)
                    << ", Dynamic Velocities at time stamp " << timeK << " is: " << velocities << std::endl;
        }

        // Find closest key in existing graph
        double closestGraphTime;
        gtsam::Key closestKey;
        if (!imuBuffer_.getClosestKeyAndTimestamp(closestGraphTime, closestKey, "Gnss Pitch", factorConfigPtr_->maxSearchDeviation, timeK)) {
            std::cerr << YELLOW << "Core:: " << RED << " Not adding gnss pitch constraint to graph." << RESET
                    << std::endl;
            return;
        }

        auto noise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(3) << dynaVeloNoise[0], dynaVeloNoise[1],dynaVeloNoise[2]).finished());
        auto tukeyErrorFunction = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(0.5), noise);

        factors::DynamicsFactorVelocities DynamicsFactor (gtsam::symbol_shorthand::V(closestKey), velocities[0],velocities[1], tukeyErrorFunction);

        // Write to graph
        bool success = addFactorSafelyToGraph_<const factors::DynamicsFactorVelocities*>(mainFactorsBufferPtr_, &DynamicsFactor, timeK);

        // Print summary
        if (!success) {
            std::cout << YELLOW << "Core:: " << RESET << " Current key " << stateKey_ << YELLOW
                    << " Gnss pitch factor is NOT added to key " << closestKey << RESET << std::endl;
        } else if (factorConfigPtr_->verboseLevel > 0) {
            std::cout << YELLOW << "Core:: " << RESET << " Current key " << stateKey_ << GREEN
                    << " Gnss pitch factor is added to key " << closestKey << RESET << std::endl;
        }

    }

    void Core::addGnssPitchFactorToMainGraph(double gnssTimeK, const double rate, const double gnssHeadingUnaryNoise,
                                                    const double measuredPitch) {
        // Print information
        if (factorConfigPtr_->verboseLevel > 2) {
            std::cout << YELLOW << "Core:: " << RESET << " Current key " << stateKey_ << std::setprecision(14)
                    << ", Gnss pitch measurement at time stamp " << gnssTimeK << " is: " << measuredPitch << std::endl;
        }

        // Find closest key in existing graph
        double closestGraphTime;
        gtsam::Key closestKey;
        if (!imuBuffer_.getClosestKeyAndTimestamp(closestGraphTime, closestKey, "Gnss Pitch", factorConfigPtr_->maxSearchDeviation, gnssTimeK)) {
            std::cerr << YELLOW << "Core:: " << RED << " Not adding gnss pitch constraint to graph." << RESET
                    << std::endl;
            return;
        }

        auto noise = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(1) << gnssHeadingUnaryNoise).finished());  // rad,rad,rad,m,m,m
        auto tukeyErrorFunction = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(0.5), noise);

        factors::PitchFactor gnssPitchUnaryFactor(gtsam::symbol_shorthand::X(closestKey), measuredPitch, tukeyErrorFunction);

        // Write to graph
        bool success = addFactorSafelyToGraph_<const factors::PitchFactor*>(mainFactorsBufferPtr_, &gnssPitchUnaryFactor, gnssTimeK);

        // Print summary
        if (!success) {
            std::cout << YELLOW << "Core:: " << RESET << " Current key " << stateKey_ << YELLOW
                    << " Gnss pitch factor is NOT added to key " << closestKey << RESET << std::endl;
        } else if (factorConfigPtr_->verboseLevel > 0) {
            std::cout << YELLOW << "Core:: " << RESET << " Current key " << stateKey_ << GREEN
                    << " Gnss pitch factor is added to key " << closestKey << RESET << std::endl;
        }
    }


    bool Core::addZeroMotionFactorToMainGraph(double timeKm1, double timeK,Eigen::Vector3d biasA, Eigen::Vector3d biasW) {
  

        double maxTimestampDistance = 1.0 / 100 + 2.0 * factorConfigPtr_->maxSearchDeviation;
        // Find corresponding keys in graph
        gtsam::Key closestKeyKm1, closestKeyK;
        if (!findGraphKeys_(maxTimestampDistance, timeKm1, timeK, closestKeyKm1, closestKeyK, "zero motion factor")) {
            return false;
        }

        // // Factors
        gtsam::BetweenFactor<gtsam::Pose3> poseBetweenFactor(gtsam::symbol_shorthand::X(closestKeyKm1), gtsam::symbol_shorthand::X(closestKeyK),
                                                             gtsam::Pose3::Identity(), gtsam::noiseModel::Isotropic::Sigma(6, 1e-3));
        gtsam::PriorFactor<gtsam::Vector3> velocityUnaryFactor(gtsam::symbol_shorthand::V(closestKeyKm1), gtsam::Vector3::Zero(),
                                                               gtsam::noiseModel::Isotropic::Sigma(3, 1e-3));

        // main
        /// Add Zero Pose Factor
        bool success = addFactorSafelyToGraph_<const gtsam::BetweenFactor<gtsam::Pose3>*>(mainFactorsBufferPtr_, &poseBetweenFactor, timeKm1);
        /// Add Zero Velocity Factor
        success =
            success && addFactorSafelyToGraph_<const gtsam::PriorFactor<gtsam::Vector3>*>(mainFactorsBufferPtr_, &velocityUnaryFactor, timeKm1);
        // Fallback
        // gtsam::imuBias::ConstantBias unaryBias(biasA, biasW); 
        
        // auto noiseBias = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(6) << 1,1,1,0.1,0.1,0.1).finished());  // rad,rad,rad,x,y,z
        // auto errorFunctionBias = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(1.5), noiseBias);

        // // Unary factor
        // gtsam::PriorFactor<gtsam::imuBias::ConstantBias> biasUnaryFactor(gtsam::symbol_shorthand::B(closestKeyK), unaryBias, errorFunctionBias);

        // // Write to graph
        // bool success = addFactorSafelyToGraph_<const gtsam::PriorFactor<gtsam::imuBias::ConstantBias>*>(mainFactorsBufferPtr_, &biasUnaryFactor, timeK);


        if (factorConfigPtr_->verboseLevel > 0) {
            std::cout << YELLOW << "GMsf-GraphManager" << RESET << " Current key " << stateKey_
                    << GREEN " Zero Motion Factor added between keys " << closestKeyKm1 << " and " << closestKeyK << RESET << std::endl;
        }
        return true;
    }

    gtsam::NavState Core::optimizeAndGetState(double& currentTime) {
        // Mutex, such s.t. the used graph is consistent
        const std::lock_guard<std::mutex> activelyUsingActiveGraphLock(activelyUsingActiveGraphMutex_);

        // Method variables
        gtsam::NonlinearFactorGraph newActiveGraphFactors;
        gtsam::Values newActiveGraphValues;
        std::map<gtsam::Key, double> newActiveGraphKeysTimestampsMap;
        gtsam::Key currentKey;
        int lastKeyInSmoother_active = (--mainSmootherPtr_->timestamps().end())->first;
        
        // Mutex Block 1 -----------------
        {
            // Lock
            const std::lock_guard<std::mutex> operateOnGraphDataLock(operateOnGraphDataMutex_);
            // Get copy of factors and values
            newActiveGraphFactors = *mainFactorsBufferPtr_;
            newActiveGraphValues = *mainGraphValuesBufferPtr_;
            newActiveGraphKeysTimestampsMap = *mainGraphKeysTimestampsMapBufferPtr_;

            mainFactorsBufferPtr_->resize(0);
            mainGraphValuesBufferPtr_->clear();
            mainGraphKeysTimestampsMapBufferPtr_->clear();
            

            // Empty Buffer Preintegrator --> everything missed during the update will be in here
            optimizationImuPreintegratorPtr_->resetIntegrationAndSetBias(graphState_.get_imuBias());
            // Get current key and time
            currentKey = stateKey_;
            currentTime = stateTime_;
        }  // end of locking

        // Graph Update (time consuming) -------------------
        addFactorsToSmootherAndOptimize(mainSmootherPtr_, newActiveGraphFactors, newActiveGraphValues, newActiveGraphKeysTimestampsMap,
                                        factorConfigPtr_);

        // Compute result
        gtsam::Matrix covx,covv,covb;

        gtsam::NavState resultNavState;
        gtsam::imuBias::ConstantBias resultBias;

        std::tie (resultNavState,resultBias) = calculateStateAtKey(mainSmootherPtr_, currentKey);
        std::tie (covx,covv,covb)= getCovarianceAtKey(mainSmootherPtr_, currentKey);
        
        // Mutex block 2 ------------------
        {
            // Lock
            const std::lock_guard<std::mutex> operateOnGraphDataLock(operateOnGraphDataMutex_);
            // Update Graph State
            graphState_.updateNavStateAndBias(currentKey, currentTime, resultNavState, resultBias,covx,covv,covb);
            // Predict from solution to obtain refined propagated state
            // Resetting is done at beginning of next optimization
            imuPropagatedState_ = optimizationImuPreintegratorPtr_->predict(graphState_.get_State(), graphState_.get_imuBias());
        }  // end of locking

        //std::cout<<GREEN_START<<"Alright Update GRaph and Get state 1"<<COLOR_END<<std::endl;

        return resultNavState;
    }


    // Private Functions -------------------------------------------------------------
    bool Core::findGraphKeys_(double maxTimestampDistance, double timeKm1, double timeK, gtsam::Key& closestKeyKm1,
                                  gtsam::Key& closestKeyK, const std::string& name) {
        // Find closest lidar keys in existing graph
        double closestGraphTimeKm1, closestGraphTimeK;
        {
            // Looking up from IMU buffer --> acquire mutex (otherwise values for key might not be set)
            const std::lock_guard<std::mutex> operateOnGraphDataLock(operateOnGraphDataMutex_);
            bool successKm1 = imuBuffer_.getClosestKeyAndTimestamp(closestGraphTimeKm1, closestKeyKm1, name + " km1",
                                                                factorConfigPtr_->maxSearchDeviation, timeKm1);
            bool successK =
                imuBuffer_.getClosestKeyAndTimestamp(closestGraphTimeK, closestKeyK, name + " k", factorConfigPtr_->maxSearchDeviation, timeK);
            if (!successKm1 || !successK) {
                return false;
            }
        }

        // Check
        if (closestGraphTimeKm1 > closestGraphTimeK) {
            std::cerr << YELLOW << "Core:: " << RED << " Time at time step k-1 must be smaller than time at time step k."
                    << RESET << std::endl;
            return false;
        }

        double keyTimestampDistance = std::abs(closestGraphTimeK - closestGraphTimeKm1);
        if (keyTimestampDistance > maxTimestampDistance) {
            std::cerr << YELLOW << "Core:: "
                    << " Distance of " << name << " timestamps is too big. Found timestamp difference is  "
                    << closestGraphTimeK - closestGraphTimeKm1 << " which is larger than the maximum admissible distance of "
                    << maxTimestampDistance << ". Still adding constraints to graph." << RESET << std::endl;
        }
        return true;
    }

    void Core::updateImuIntegrators_(const TimeToImuMap& imuMeas) {
        
        // std::cout << YELLOW << "Core:: " << " Number of IMU measurmenets used for the pre-integration " <<  imuMeas.size() <<RESET << std::endl;

        // Reset IMU Step Preintegration
        predictionImuPreintegratorPtr_->resetIntegrationAndSetBias(graphState_.get_imuBias());

        // Start integrating with imu_meas.begin()+1 meas to calculate dt, imu_meas.begin() meas was integrated before
        auto currItr = imuMeas.begin();
        auto prevItr = currItr;

        // Calculate dt and integrate IMU measurements for both preintegrators
        for (++currItr; currItr != imuMeas.end(); ++currItr, ++prevItr) {
            double dt = currItr->first - prevItr->first;
            predictionImuPreintegratorPtr_->integrateMeasurement(currItr->second.head<3>(),          // acc
                                                        currItr->second.tail<3>(),          // gyro
                                                        dt);                                // delta t
            optimizationImuPreintegratorPtr_->integrateMeasurement(currItr->second.head<3>(),  // acc
                                                                currItr->second.tail<3>(),  // gyro
                                                                dt);
        }
    }

    void Core::addFactorsToSmootherAndOptimize(std::shared_ptr<gtsam::IncrementalFixedLagSmoother> smootherPtr,
                                                   const gtsam::NonlinearFactorGraph& newGraphFactors, const gtsam::Values& newGraphValues,
                                                   const std::map<gtsam::Key, double>& newGraphKeysTimestampsMap,
                                                   const std::shared_ptr<FactorConfig> factorConfigPtr) {
        // Perform update
        try {
            smootherPtr->update(newGraphFactors, newGraphValues, newGraphKeysTimestampsMap);
            // Additional iterations
            for (size_t itr = 0; itr < factorConfigPtr->additionalIterations; ++itr) {
                smootherPtr->update();
            }
        } catch (const std::out_of_range& outOfRangeExeception) {
            std::cerr << "Out of Range exeception while optimizing graph: " << outOfRangeExeception.what() << '\n';
            std::cout << YELLOW << "GMsf-GraphManager"<< " :: While adding the Factors to Smooth and Optimize" << RED
                    << " This happens if the measurement delay is larger than the graph-smootherLag, i.e. the optimized graph instances are not "
                        "connected. Increase the lag in this case."
                    << RESET << std::endl;
            throw std::out_of_range("");
        }
    }

    
    Core::CovTuple Core::getCovarianceAtKey(std::shared_ptr<gtsam::IncrementalFixedLagSmoother> graphPtr,const gtsam::Key& key) {

        gtsam::Matrix CovarianceX;
        gtsam::Matrix CovarianceV;
        gtsam::Matrix CovarianceB;

        if (true) {
            try {
                CovarianceX = graphPtr->marginalCovariance(gtsam::symbol_shorthand::X(key));
                CovarianceV = graphPtr->marginalCovariance(gtsam::symbol_shorthand::V(key));
                CovarianceB = graphPtr->marginalCovariance(gtsam::symbol_shorthand::B(key));

                //  std::cout<<YELLOW_START<<"GraphManager:: " << GREEN_START << "Covariance for Key : " << key << " .. " << Covariance.diagonal().transpose() << COLOR_END <<std::endl;
            
            } catch (const std::out_of_range& outOfRangeExeception) {
                std::cerr << "Out of Range exeception while optimizing graph: " << outOfRangeExeception.what() << '\n';
                std::cout << YELLOW << "GMsf-GraphManager" <<" :: While Calculating the State at this key"<< RED
                            << " This happens if the measurement delay is larger than the graph-smootherLag, i.e. the optimized graph instances are "
                            "not connected. Increase the lag in this case."
                            << RESET << std::endl;
                throw std::out_of_range("");
            }
        }
        return {CovarianceX,CovarianceV,CovarianceB};
    }

    Core::NavStateBias Core::calculateStateAtKey(std::shared_ptr<gtsam::IncrementalFixedLagSmoother> graphPtr, const gtsam::Key& key) {
        gtsam::Pose3 resultPose;
        gtsam::Vector3 resultVelocity;
        gtsam::imuBias::ConstantBias resultBias;

        if (true) {
            try {
                resultPose = graphPtr->calculateEstimate<gtsam::Pose3>(gtsam::symbol_shorthand::X(key));  // auto result = mainGraphPtr_->estimate();
                resultVelocity = graphPtr->calculateEstimate<gtsam::Vector3>(gtsam::symbol_shorthand::V(key));
                resultBias = graphPtr->calculateEstimate<gtsam::imuBias::ConstantBias>(gtsam::symbol_shorthand::B(key));
            } catch (const std::out_of_range& outOfRangeExeception) {
                std::cerr << "Out of Range exeception while optimizing graph: " << outOfRangeExeception.what() << '\n';
                std::cout << YELLOW << "GMsf-GraphManager" <<" :: While Calculating the State at this key"<< RED
                            << " This happens if the measurement delay is larger than the graph-smootherLag, i.e. the optimized graph instances are "
                            "not connected. Increase the lag in this case."
                            << RESET << std::endl;
                throw std::out_of_range("");
            }
        }
        return {gtsam::NavState(resultPose, resultVelocity), resultBias};
    }

    // Private --------------------------------------------------------------------
    template <class CHILDPTR>
    bool Core::addFactorToGraph_(std::shared_ptr<gtsam::NonlinearFactorGraph> modifiedGraphPtr,
                                            const gtsam::NoiseModelFactor* noiseModelFactorPtr) {
        modifiedGraphPtr->add(*dynamic_cast<CHILDPTR>(noiseModelFactorPtr));
        return true;
    }

    template <class CHILDPTR>
    bool Core::addFactorToGraph_(std::shared_ptr<gtsam::NonlinearFactorGraph> modifiedGraphPtr,
                                        const gtsam::NoiseModelFactor* noiseModelFactorPtr, const double measurementTimestamp) {
        // Check Timestamp of Measurement on Delay
        if (imuBuffer_.getLatestTimestampInBuffer() - measurementTimestamp > factorConfigPtr_->smootherLag - factorConfigPtr_->worstCaseOptimizationTime ) {
            std::cout << YELLOW << "Core:: " << RESET
                    << " Measurement Delay is larger than the smootherLag - WORST_CASE_OPTIMIZATION_TIME, hence skipping this measurement."
                    << RESET << std::endl;
            return false;
        }
    // Add measurements
    return addFactorToGraph_<CHILDPTR>(modifiedGraphPtr, noiseModelFactorPtr);
    }


    template <class CHILDPTR>
    bool Core::addFactorSafelyToGraph_(std::shared_ptr<gtsam::NonlinearFactorGraph> modifiedGraphPtr,
                                            const gtsam::NoiseModelFactor* noiseModelFactorPtr, const double measurementTimestamp) {
        // Operating on graph data --> acquire mutex
        const std::lock_guard<std::mutex> operateOnGraphDataLock(operateOnGraphDataMutex_);
        // Add measurements
        return addFactorToGraph_<CHILDPTR>(modifiedGraphPtr, noiseModelFactorPtr, measurementTimestamp);
    }

} // namespace factor_fusion::core
