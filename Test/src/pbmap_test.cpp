#include <stdio.h>
#include <string>
#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/time_synchronizer.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2_ros/transform_broadcaster.h>
// #include <glog/logging.h>
#include <RipNeon/ripneon_map.h>
#include <unistd.h>
#include <sys/resource.h>

Ripneon *BPM_;
ros::Publisher odom_pub_, pcl_pub_;
tf2_ros::TransformBroadcaster *br_;
ros::Timer usage_timer_;
struct rusage usage;
double t_mean = 0, t_max = 0;
double t_reload_calculate = 0;
int t_num = 0, t_r_num = 0;
bool first_msg = true;
double ts_;
void PclOdomCallback(const sensor_msgs::PointCloud2ConstPtr& pcl,
                            const nav_msgs::OdometryConstPtr& odom){
    Eigen::Vector3f p(odom->pose.pose.position.x, odom->pose.pose.position.y, odom->pose.pose.position.z);
    std::vector<int> indices;
    pcl::PointCloud<pcl::PointXYZ>::Ptr points(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*pcl, *points);
    pcl::removeNaNFromPointCloud(*points, *points, indices);

    if(first_msg){
        first_msg = false;
        ts_ = odom->header.stamp.toSec();
    }
    cout<<"hieght"<<pcl->height<<"pcl weid:"<<pcl->width<<endl;

    double trcost = ros::WallTime::now().toSec();
    BPM_->SetMsgTime(odom->header.stamp.toSec() - ts_);
    if(BPM_->ResetLocalMap(p)){
        trcost = ros::WallTime::now().toSec() - trcost;
        t_reload_calculate = t_reload_calculate * t_r_num + trcost;
        t_r_num++;
        t_reload_calculate = t_reload_calculate / t_r_num;
    }
    double tc = ros::WallTime::now().toSec();
    BPM_->SetPose(odom->pose.pose);
    BPM_->InsertPts(points);
    double tcost = ros::WallTime::now().toSec() - tc;
    // cout<<"update t:"<<tcost<<endl;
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
    // getrusage(RUSAGE_SELF, &usage);
    // cout<<"memory:"<<usage.ru_maxrss / 1024.0<<endl;
    cout<<"pt num:"<<points->points.size()<<endl;


    geometry_msgs::TransformStamped transformStamped;
    transformStamped.header.stamp = ros::Time::now();
    transformStamped.header.frame_id = "world";      // 
    transformStamped.child_frame_id = "odom";  // 

    transformStamped.transform.translation.x = p.x();
    transformStamped.transform.translation.y = p.y();
    transformStamped.transform.translation.z = p.z();

    transformStamped.transform.rotation.x = 0;
    transformStamped.transform.rotation.y = 0;
    transformStamped.transform.rotation.z = 0;
    transformStamped.transform.rotation.w = 1;
    br_->sendTransform(transformStamped);
}

void PclPoseCallback(const sensor_msgs::PointCloud2ConstPtr& pcl,
                            const geometry_msgs::PoseStampedConstPtr& pose){
    Eigen::Vector3f p(pose->pose.position.x, pose->pose.position.y, pose->pose.position.z);
    std::vector<int> indices;
    pcl::PointCloud<pcl::PointXYZ>::Ptr points(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*pcl, *points);
    pcl::removeNaNFromPointCloud(*points, *points, indices);
    if(first_msg){
        first_msg = false;
        ts_ = pose->header.stamp.toSec();
    }
    cout<<"hieght"<<pcl->height<<"pcl weid:"<<pcl->width<<endl;

    double trcost = ros::WallTime::now().toSec();
    BPM_->SetMsgTime(pose->header.stamp.toSec() - ts_);
    if(BPM_->ResetLocalMap(p)){
        trcost = ros::WallTime::now().toSec() - trcost;
        t_reload_calculate = t_reload_calculate * t_r_num + trcost;
        t_r_num++;
        t_reload_calculate = t_reload_calculate / t_r_num;
    }
    double tc = ros::WallTime::now().toSec();
    BPM_->SetPose(pose->pose);
    BPM_->InsertPts(points);
    double tcost = ros::WallTime::now().toSec() - tc;
    // cout<<"update t:"<<tcost<<endl;
    t_mean = t_mean * t_num + tcost;
    t_num++;
    t_mean = t_mean / t_num;
    t_max = max(t_max, tcost);
    // cout<<"t mean:"<<t_mean<<endl;
    nav_msgs::Odometry odom_m;
    odom_m.pose.pose = pose->pose;
    odom_m.header.frame_id = "world";

    sensor_msgs::PointCloud2 pcl_m;
    pcl_m = *pcl;
    pcl_m.header.frame_id = "world";

    odom_pub_.publish(odom_m);
    pcl_pub_.publish(pcl_m);
    // getrusage(RUSAGE_SELF, &usage);
    // cout<<usage.ru_maxrss / 1024.0<<endl;
    cout<<"pt num:"<<points->points.size()<<endl;

    geometry_msgs::TransformStamped transformStamped;
    transformStamped.header.stamp = ros::Time::now();
    transformStamped.header.frame_id = "world";      // 
    transformStamped.child_frame_id = "odom";  // 

    transformStamped.transform.translation.x = p.x();
    transformStamped.transform.translation.y = p.y();
    transformStamped.transform.translation.z = p.z();

    transformStamped.transform.rotation.x = 0;
    transformStamped.transform.rotation.y = 0;
    transformStamped.transform.rotation.z = 0;
    transformStamped.transform.rotation.w = 1;
    br_->sendTransform(transformStamped);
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

    // google::InitGoogleLogging(argv[0]);
    // google::ParseCommandLineFlags(&argc, &argv, true);
    // google::InstallFailureSignalHandler();
    br_ = new tf2_ros::TransformBroadcaster;
    typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::PointCloud2, nav_msgs::Odometry>
        SyncPolicyPclOdom;

    typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::PointCloud2, geometry_msgs::PoseStamped>
        SyncPolicyPclPose;
    typedef shared_ptr<message_filters::Synchronizer<SyncPolicyPclOdom>> SynchronizerPclOdom;
    typedef shared_ptr<message_filters::Synchronizer<SyncPolicyPclPose>> SynchronizerPclPose;
    shared_ptr<message_filters::Subscriber<nav_msgs::Odometry>> pcl_odom_sub_;
    shared_ptr<message_filters::Subscriber<geometry_msgs::PoseStamped>> pcl_pose_sub_;
    shared_ptr<message_filters::Subscriber<sensor_msgs::PointCloud2>> pcl_sub_;
    shared_ptr<message_filters::Subscriber<sensor_msgs::PointCloud2>> pcl_sub2_;
    SynchronizerPclOdom sync_pcl_odom_;
    SynchronizerPclPose sync_pcl_pose_;
    pcl_sub_.reset(new message_filters::Subscriber<sensor_msgs::PointCloud2>(nh, "/pcl", 10000));
    pcl_odom_sub_.reset(new message_filters::Subscriber<nav_msgs::Odometry>(nh, "/odom", 10000));
    pcl_sub2_.reset(new message_filters::Subscriber<sensor_msgs::PointCloud2>(nh, "/pcl2", 10000));
    pcl_pose_sub_.reset(new message_filters::Subscriber<geometry_msgs::PoseStamped>(nh, "/pose", 10000));

    sync_pcl_odom_.reset(new message_filters::Synchronizer<SyncPolicyPclOdom>(
        SyncPolicyPclOdom(10000), *pcl_sub_, *pcl_odom_sub_));
    sync_pcl_odom_->registerCallback(boost::bind(&PclOdomCallback,  _1, _2));
 
    sync_pcl_pose_.reset(new message_filters::Synchronizer<SyncPolicyPclPose>(
        SyncPolicyPclPose(10000), *pcl_sub2_, *pcl_pose_sub_));
    sync_pcl_pose_->registerCallback(boost::bind(&PclPoseCallback,  _1, _2));

    odom_pub_ = nh.advertise<nav_msgs::Odometry>("/world_odom", 10);
    pcl_pub_ = nh.advertise<sensor_msgs::PointCloud2>("/world_pcl", 10);




    // usage_timer_ = nh.createTimer(ros::Duration(0.5), &DataStatistic);

    BPM_ = new Ripneon;
    BPM_->Init(nh, nh_private);
    ros::spin();
    cout<<"t update max:"<<t_max<<endl;
    cout<<"t update mean:"<<t_mean<<endl;
    cout<<"t reload mean:"<<t_reload_calculate<<endl;
    cout<<"t reload upmean:"<<t_reload_calculate * t_r_num / t_num<<endl;
    cout<<"t reload+update mean:"<<t_reload_calculate * t_r_num / t_num + t_mean<<endl;
    cout<<"reload total:"<<t_reload_calculate * t_r_num<<endl;
    cout<<"update total:"<<t_mean * t_num<<endl;
    cout<<"t_num:"<<t_num<<endl;
    cout<<"t_r_num:"<<t_r_num<<endl;
    delete br_;
    delete BPM_;
    return 0;
}