#include <chrono>
#include <fstream>
#include <sstream>
#include <string>
#include <iostream>
#include <ios> 
#include <filesystem>
#include <boost/filesystem.hpp>

// Pcd 
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/impl/search.hpp>
#include <pcl/range_image/range_image.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/common/common.h>
#include <pcl/common/transforms.h>
#include <pcl/registration/icp.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/crop_box.h> 
#include <pcl_conversions/pcl_conversions.h>

#include <sensor_msgs/PointCloud2.h>
#include "nav_msgs/Odometry.h"
#include "sensor_msgs/point_cloud2_iterator.h"

struct PointXYZIRPYT
{
    PCL_ADD_POINT4D
    PCL_ADD_INTENSITY;                  // preferred way of adding a XYZ+padding
    float roll;
    float pitch;
    float yaw;
    double time;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW   // make sure our new allocators are aligned
} EIGEN_ALIGN16;                    // enforce SSE padding for correct memory alignment

POINT_CLOUD_REGISTER_POINT_STRUCT (PointXYZIRPYT,
                                   (float, x, x) (float, y, y)
                                   (float, z, z) (float, intensity, intensity)
                                   (float, roll, roll) (float, pitch, pitch) (float, yaw, yaw)
                                   (double, time, time))

typedef PointXYZIRPYT  PointTypePose;
typedef pcl::PointXYZI PointType;

class SaveMap {

    public:
        SaveMap(){};
    private:
        
        pcl::PointCloud<PointType>::Ptr transformPointCloud(pcl::PointCloud<PointType>::Ptr cloudIn, PointTypePose* transformIn)
        {
            pcl::PointCloud<PointType>::Ptr cloudOut(new pcl::PointCloud<PointType>());

            int cloudSize = cloudIn->size();
            cloudOut->resize(cloudSize);

            Eigen::Affine3f transCur = pcl::getTransformation(transformIn->x, transformIn->y, transformIn->z, transformIn->roll, transformIn->pitch, transformIn->yaw);
            
            #pragma omp parallel for num_threads(numberOfCores)
            for (int i = 0; i < cloudSize; ++i)
            {
                const auto &pointFrom = cloudIn->points[i];
                cloudOut->points[i].x = transCur(0,0) * pointFrom.x + transCur(0,1) * pointFrom.y + transCur(0,2) * pointFrom.z + transCur(0,3);
                cloudOut->points[i].y = transCur(1,0) * pointFrom.x + transCur(1,1) * pointFrom.y + transCur(1,2) * pointFrom.z + transCur(1,3);
                cloudOut->points[i].z = transCur(2,0) * pointFrom.x + transCur(2,1) * pointFrom.y + transCur(2,2) * pointFrom.z + transCur(2,3);
            }
            return cloudOut;
        }



        bool saveMapService()
            {
            std::string saveMapDirectory;
            saveMapDirectory = "/home/pragyan/Papers_Results/Factor_Graph/Results_Easy/multi_lidar_maps";
            std::cout << "****************************************************" << std::endl;
            std::cout << "Saving map to pcd files ..." << std::endl;
            std::cout << "Save destination: " << saveMapDirectory << std::endl;
            // create directory and remove old files;
            int unused = system((std::string("exec rm -r ") + saveMapDirectory).c_str());
            unused = system((std::string("mkdir -p ") + saveMapDirectory).c_str());

            // // save key frame transformations
            // pcl::io::savePCDFileBinary(saveMapDirectory + "/transformations.pcd", *cloudKeyPoses6D);
            // extract global point cloud map
            std::string output_file = saveMapDirectory + "/poses.txt";


            // // Open the output text file for writing
            std::ofstream outfile(output_file);
            if (!outfile.is_open()) {
                std::cerr << "Failed to open output file: " << output_file << std::endl;
                return -1;
            }

            std::cout<<"Total number of clouds :: " <<surfCloudKeyFrames.size()<<std::endl;
            std::cout<<"Total number of States :: " <<cloudKeyPoses6D->size()<<std::endl;


            // Write pose information to the text file
            for (const PointTypePose& pose : cloudKeyPoses6D->points) {
                outfile <<std::setprecision(20)<< pose.time << " " << pose.x << " " << pose.y << " " << pose.z 
                            << " " << pose.roll << " " << pose.pitch << " " << pose.yaw << "\n";
            }
            outfile.close();

            pcl::PointCloud<PointType>::Ptr globalSurfCloud(new pcl::PointCloud<PointType>());

            for (int i = 0; i < (int)cloudKeyPoses6D->size(); i++) {
                *globalSurfCloud   += *transformPointCloud(surfCloudKeyFrames[i],    &cloudKeyPoses6D->points[i]);
                std::cout << "\r" << std::flush << "Processing feature cloud " << i << " of " << cloudKeyPoses6D->size() << " ...";
                std::cout <<"Odometry Server:: " <<std::setprecision(20)<<"Time:: "<<cloudKeyPoses6D->points[i].time<<std::endl;
            }

            // pcl::io::savePCDFileBinary(saveMapDirectory + "/GlobalMap.pcd", *globalSurfCloud);
            // savePCDFile(saveMapDirectory + "/GlobalMap.pcd", globalSurfCloud);
            
            std::cout << "****************************************************" << std::endl;
            std::cout << "Saving map to pcd files completed\n" << std::endl;

            return true;
        }
}
