#include <stdio.h>
#include <string>
#include <vector>
#include <ros/ros.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/time_synchronizer.h>
#include <glog/logging.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>

#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Dense>

ros::Subscriber odom_sub, pcl_sub;
double t1, t2, ts;
Eigen::Vector3d vel1, vel2;
std::vector<Eigen::Vector3d> pts;
Eigen::Matrix3d R;
Eigen::Quaterniond rq;

bool havev1 = false, havev2 = false;

void SetOdom(const nav_msgs::Odometry &msg){
    double t = ros::WallTime::now().toSec() - ts;
    Eigen::Quaterniond q;
    q.x() = msg.pose.pose.orientation.x;
    q.y() = msg.pose.pose.orientation.y;
    q.z() = msg.pose.pose.orientation.z;
    q.w() = msg.pose.pose.orientation.w;
    Eigen::Vector3d vel;
    vel(0) = msg.twist.twist.linear.x;
    vel(1) = msg.twist.twist.linear.y;
    vel(2) = msg.twist.twist.linear.z;
    vel = q.toRotationMatrix() * vel;
    if(t > t1 && !havev1){
        vel1 = vel;
        havev1 = true;
    }
    if(t > t1 && !havev2){
        havev2 = true;
        ROS_WARN("havev2");
        vel2 = vel;
        odom_sub.shutdown();
    }
}

void SetPcl(const nav_msgs::Odometry &msg){
    pcl_sub.shutdown();
}



int main(int argc, char** argv){

    ros::init(argc, argv, "pbmap_test_node");
    ros::NodeHandle nh, nh_private("~");

    google::InitGoogleLogging(argv[0]);
    google::ParseCommandLineFlags(&argc, &argv, true);
    google::InstallFailureSignalHandler();

    ts = ros::WallTime::now().toSec();

    ros::spin();
    return 0;

}