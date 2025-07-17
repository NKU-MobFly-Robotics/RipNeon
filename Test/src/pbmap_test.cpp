#include <stdio.h>
#include <string>
#include <ros/ros.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/time_synchronizer.h>
#include <glog/logging.h>
#include <PbMap/point_block_map.h>
#include <unistd.h>
#include <sys/resource.h>

BlockPointMap *BPM_;
ros::Publisher odom_pub_, pcl_pub_;
ros::Timer usage_timer_;
struct rusage usage;
double t_mean = 0, t_max = 0;
int t_num = 0;
void PclOdomCallback(const sensor_msgs::PointCloud2ConstPtr& pcl,
                            const nav_msgs::OdometryConstPtr& odom){
    double tc = ros::WallTime::now().toSec();
    Eigen::Vector3d p(odom->pose.pose.position.x, odom->pose.pose.position.y, odom->pose.pose.position.z);
    BPM_->ResetLocalMap(p);
    BPM_->SetPose(odom->pose.pose);
    BPM_->InsertPts(pcl);
    double tcost = ros::WallTime::now().toSec() - tc;
    cout<<"update t:"<<tcost<<endl;
    t_mean = t_mean * t_num + tcost;
    t_num++;
    t_mean = t_mean / t_num;
    t_max = max(t_max, tcost);
    cout<<"t mean:"<<t_mean<<endl;
    nav_msgs::Odometry odom_m;
    odom_m = *odom;
    odom_m.header.frame_id = "world";

    sensor_msgs::PointCloud2 pcl_m;
    pcl_m = *pcl;
    pcl_m.header.frame_id = "world";

    odom_pub_.publish(odom_m);
    pcl_pub_.publish(pcl_m);
    getrusage(RUSAGE_SELF, &usage);
    cout<<usage.ru_maxrss / 1024.0<<endl;
    cout<<"pt num:"<<pcl_m.data.size()<<endl;
}

// void DataStatistic(const ros::TimerEvent &e){

//     struct rusage usage;

//     getrusage(RUSAGE_SELF, &usage);
//     ROS_WARN("usage:");
//     cout<<usage.ru_maxrss / 1024.0<<endl;
// }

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
    pcl_sub_.reset(new message_filters::Subscriber<sensor_msgs::PointCloud2>(nh, "/pcl", 10000));
    pcl_odom_sub_.reset(new message_filters::Subscriber<nav_msgs::Odometry>(nh, "/odom", 10000));
    sync_pcl_odom_.reset(new message_filters::Synchronizer<SyncPolicyPclOdom>(
        SyncPolicyPclOdom(10000), *pcl_sub_, *pcl_odom_sub_));
    sync_pcl_odom_->registerCallback(boost::bind(&PclOdomCallback,  _1, _2));
    odom_pub_ = nh.advertise<nav_msgs::Odometry>("/world_odom", 10);
    pcl_pub_ = nh.advertise<sensor_msgs::PointCloud2>("/world_pcl", 10);
    // usage_timer_ = nh.createTimer(ros::Duration(0.5), &DataStatistic);

    BPM_ = new BlockPointMap;
    BPM_->Init(nh, nh_private);
    ros::spin();
    cout<<"t_max:"<<t_max<<endl;
    cout<<"t_mean:"<<t_mean<<endl;
    delete BPM_;
    return 0;
}