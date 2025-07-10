#include <stdio.h>
#include <string>
#include <ros/ros.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/time_synchronizer.h>
#include <glog/logging.h>
#include <PbMap/point_block_map.h>

int main(int argc, char** argv){

    ros::init(argc, argv, "pbmap_test_node");
    ros::NodeHandle nh, nh_private("~");

    google::InitGoogleLogging(argv[0]);
    google::ParseCommandLineFlags(&argc, &argv, true);
    google::InstallFailureSignalHandler();

    typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::PointCloud2, nav_msgs::Odometry>
        SyncPolicyPclOdom;
    typedef shared_ptr<message_filters::Synchronizer<SyncPolicyPclOdom>> SynchronizerPclOdom;
    shared_ptr<message_filters::Subscriber<nav_msgs::Odometry>> pcl_odom_sub_;
    shared_ptr<message_filters::Subscriber<sensor_msgs::PointCloud2>> pcl_sub_;
    SynchronizerPclOdom sync_pcl_odom_;
    pcl_sub_.reset(new message_filters::Subscriber<sensor_msgs::PointCloud2>(nh, "/pcl", 10));
    pcl_odom_sub_.reset(new message_filters::Subscriber<nav_msgs::Odometry>(nh, "/odom", 10));
    return 0;
}