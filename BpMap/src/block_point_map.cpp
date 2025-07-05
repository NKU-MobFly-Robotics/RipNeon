#include <PbMap/point_block_struct.h>
#include <PbMap/point_block_map.h>


void BlockPointMap::Init(ros::NodeHandle &nh, ros::NodeHandle &nh_private){
    
}

void BlockPointMap::SetOdom(const nav_msgs::OdometryConstPtr &odom){

}

void BlockPointMap::InsertPts(const sensor_msgs::PointCloud2ConstPtr &pcl){


        std::vector<int> indices;
        pcl::PointCloud<pcl::PointXYZ>::Ptr points(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(*pcl, *points);
        pcl::removeNaNFromPointCloud(*points, *points, indices);

        for(pcl::PointCloud<pcl::PointXYZ>::const_iterator pcl_it = points->begin(); pcl_it != points->end(); pcl_it++){
        }

}