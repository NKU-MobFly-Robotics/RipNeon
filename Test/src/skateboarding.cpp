#include <stdio.h>
#include <string>
#include <vector>
#include <ros/ros.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/time_synchronizer.h>
// #include <glog/logging.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PoseStamped.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/image_encodings.h>
#include <nav_msgs/Odometry.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/filter.h>
#include <cv_bridge/cv_bridge.h>
#include <pcl_conversions/pcl_conversions.h>

#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Dense>
using namespace std;
ros::Subscriber pcl_sub;
bool first_pt = true;
bool world_pt;
Eigen::Vector3d upbd, lowbd;
vector<pair<double, uint64_t>> rn;
Eigen::Vector3d sen_p;
double length = 0;

typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::PointCloud2, geometry_msgs::PoseStamped> SyncPolicyCloudPose;
typedef shared_ptr<message_filters::Synchronizer<SyncPolicyCloudPose>> SynchronizerCloudPose;
typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::PointCloud2, nav_msgs::Odometry> SyncPolicyCloudOdom;
typedef shared_ptr<message_filters::Synchronizer<SyncPolicyCloudOdom>> SynchronizerCloudOdom;

shared_ptr<message_filters::Subscriber<sensor_msgs::PointCloud2>> cloud1_sub_;
shared_ptr<message_filters::Subscriber<sensor_msgs::PointCloud2>> cloud2_sub_;
shared_ptr<message_filters::Subscriber<geometry_msgs::PoseStamped>> pose_sub_;
shared_ptr<message_filters::Subscriber<nav_msgs::Odometry>> odom_sub_;
SynchronizerCloudPose sync_cloud_pose_;
SynchronizerCloudOdom sync_cloud_odom_;


// void PclCallback(const sensor_msgs::PointCloud2ConstPtr& pcl){
//     std::vector<int> indices;
//     pcl::PointCloud<pcl::PointXYZ>::Ptr points(new pcl::PointCloud<pcl::PointXYZ>);
//     pcl::fromROSMsg(*pcl, *points);
//     pcl::removeNaNFromPointCloud(*points, *points, indices);
//     for(auto &p : points->points){
//         if(first_pt){
//             first_pt = false;
//             upbd(0) = p.x;
//             upbd(1) = p.y;
//             upbd(2) = p.z;
//             lowbd = upbd;
//         }
//         else{
//             upbd(0) = max(upbd(0), double(p.x));
//             upbd(1) = max(upbd(1), double(p.y));
//             upbd(2) = max(upbd(2), double(p.z));
//             lowbd(0) = min(lowbd(0), double(p.x));
//             lowbd(1) = min(lowbd(1), double(p.y));
//             lowbd(2) = min(lowbd(2), double(p.z));
//         }
//     }
//     cout<<"-------------------------------"<<endl;
//     cout<<"up:"<<upbd.transpose()<<endl;
//     cout<<"low:"<<lowbd.transpose()<<endl;

// }

void CloudOdomCallback(const sensor_msgs::PointCloud2ConstPtr& pcl, const nav_msgs::OdometryConstPtr &odom){
    std::vector<int> indices;
    pcl::PointCloud<pcl::PointXYZ>::Ptr points(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*pcl, *points);
    pcl::removeNaNFromPointCloud(*points, *points, indices);
    Eigen::Vector3d pt, trans, pc;
    Eigen::Quaterniond q;
    q.x() = odom->pose.pose.orientation.x;
    q.y() = odom->pose.pose.orientation.y;
    q.z() = odom->pose.pose.orientation.z;
    q.w() = odom->pose.pose.orientation.w;
    trans.x() = odom->pose.pose.position.x;
    trans.y() = odom->pose.pose.position.y;
    trans.z() = odom->pose.pose.position.z;
    double dist = 0;
    for(auto &p : points->points){
        if(world_pt){
            pt(0) = p.x;
            pt(1) = p.y;
            pt(2) = p.z;
            pc = q.toRotationMatrix().transpose() * (pt - trans);
            dist += pc.norm() / double(points->points.size());
        }
        else{
            pt(0) = p.x;
            pt(1) = p.y;
            pt(2) = p.z;
            dist += pt.norm() / double(points->points.size());
            pt = q.toRotationMatrix() * pt + trans;
        }

        if(first_pt){
            first_pt = false;
            upbd = pt;
        }
        else{
            length += (trans - sen_p).norm();
            sen_p = trans;
            upbd(0) = max(upbd(0), double(pt.x()));
            upbd(1) = max(upbd(1), double(pt.y()));
            upbd(2) = max(upbd(2), double(pt.z()));
            lowbd(0) = min(lowbd(0), double(pt.x()));
            lowbd(1) = min(lowbd(1), double(pt.y()));
            lowbd(2) = min(lowbd(2), double(pt.z()));
        }

    }
    rn.push_back({dist, points->points.size()});
    cout<<"-------------------------------"<<endl;
    cout<<"up:"<<upbd.transpose()<<endl;
    cout<<"low:"<<lowbd.transpose()<<endl;
    cout<<"dist:"<<dist<<endl;
    cout<<"num:"<<points->points.size()<<endl;

}

void CloudPoseCallback(const sensor_msgs::PointCloud2ConstPtr& pcl, const geometry_msgs::PoseStampedConstPtr &pose){
    std::vector<int> indices;
    pcl::PointCloud<pcl::PointXYZ>::Ptr points(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*pcl, *points);
    pcl::removeNaNFromPointCloud(*points, *points, indices);
    Eigen::Vector3d pt, trans, pc;
    Eigen::Quaterniond q;
    q.x() = pose->pose.orientation.x;
    q.y() = pose->pose.orientation.y;
    q.z() = pose->pose.orientation.z;
    q.w() = pose->pose.orientation.w;
    trans.x() = pose->pose.position.x;
    trans.y() = pose->pose.position.y;
    trans.z() = pose->pose.position.z;
    double dist = 0;
    double d0 = 0;
    for(auto &p : points->points){
        if(world_pt){
            pt(0) = p.x;
            pt(1) = p.y;
            pt(2) = p.z;
            pc = q.toRotationMatrix().transpose() * (pt - trans);
            dist += pc.norm() / double(points->points.size());
        }
        else{
            pt(0) = p.x;
            pt(1) = p.y;
            pt(2) = p.z;
            d0 += pt.norm();
            dist += pt.norm() / double(points->points.size());

            pt = q.toRotationMatrix() * pt + trans;
            
        }

        if(first_pt){
            first_pt = false;
            upbd = pt;
        }
        else{
            length += (trans - sen_p).norm();
            sen_p = trans;
            upbd(0) = max(upbd(0), double(pt.x()));
            upbd(1) = max(upbd(1), double(pt.y()));
            upbd(2) = max(upbd(2), double(pt.z()));
            lowbd(0) = min(lowbd(0), double(pt.x()));
            lowbd(1) = min(lowbd(1), double(pt.y()));
            lowbd(2) = min(lowbd(2), double(pt.z()));
        }
    }
    sen_p = trans;
    rn.push_back({dist, points->points.size()});
    cout<<"-------------------------------"<<endl;
    cout<<"up:"<<upbd.transpose()<<endl;
    cout<<"low:"<<lowbd.transpose()<<endl;
    cout<<"dist:"<<dist<<endl;
    cout<<"d0:"<<d0<<endl;
    cout<<"num:"<<points->points.size()<<endl;
}



int main(int argc, char** argv){

    ros::init(argc, argv, "pbmap_test_node");
    ros::NodeHandle nh, nh_private("~");

    // google::InitGoogleLogging(argv[0]);
    // google::ParseCommandLineFlags(&argc, &argv, true);
    // google::InstallFailureSignalHandler();

    // pcl_sub = nh.subscribe("/pcl", 1000, &PclCallback);

    cloud1_sub_.reset(new message_filters::Subscriber<sensor_msgs::PointCloud2>(nh, "/pcl1", 1000));
    odom_sub_.reset(new message_filters::Subscriber<nav_msgs::Odometry>(nh, "/odom", 1000));
    sync_cloud_odom_.reset(new message_filters::Synchronizer<SyncPolicyCloudOdom>(SyncPolicyCloudOdom(1000), *cloud1_sub_, *odom_sub_));
    sync_cloud_odom_->registerCallback(boost::bind(&CloudOdomCallback, _1, _2));

    cloud2_sub_.reset(new message_filters::Subscriber<sensor_msgs::PointCloud2>(nh, "/pcl2", 1000));
    pose_sub_.reset(new message_filters::Subscriber<geometry_msgs::PoseStamped>(nh, "/pose", 1000));
    sync_cloud_pose_.reset(new message_filters::Synchronizer<SyncPolicyCloudPose>(SyncPolicyCloudPose(1000), *cloud2_sub_, *pose_sub_));
    sync_cloud_pose_->registerCallback(boost::bind(&CloudPoseCallback, _1, _2));

    nh_private.param("world_pt", world_pt, false);
    ros::spin();
    cout<<"up:"<<upbd.transpose()<<endl;
    cout<<"low:"<<lowbd.transpose()<<endl;
    double dist = 0;
    uint64_t num = 0;
    uint64_t num_avg = 0;
    for(auto &n : rn){
        num += n.second;
        num_avg += n.second / rn.size();
    }
    for(auto &n : rn){
        dist += n.first * n.second/ double(num);
    }
    cout<<"dist:"<<dist<<endl;
    cout<<"length:"<<length<<endl;
    cout<<"num avg:"<<double(num) / rn.size()<<endl;
    return 0;

}