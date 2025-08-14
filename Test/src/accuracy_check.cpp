#include <stdio.h>
#include <string>
#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/time_synchronizer.h>
// #include <glog/logging.h>
#include <PbMap/point_block_map.h>
#include <unistd.h>
#include <sys/resource.h>

BlockPointMap *BPM_;

int main(int argc, char** argv){

    ros::init(argc, argv, "pbmap_test_node");
    ros::NodeHandle nh, nh_private("~");

    // google::InitGoogleLogging(argv[0]);
    // google::ParseCommandLineFlags(&argc, &argv, true);
    // google::InstallFailureSignalHandler();

    string gt_path, test_path;
    std::string ns = ros::this_node::getName();

    nh_private.param(ns + "/PointBlock/GroundTruthPath", 
        gt_path, gt_path);
    nh_private.param(ns + "/PointBlock/TestPath", 
        test_path, test_path);

    BPM_ = new BlockPointMap;
    BPM_->Init(nh, nh_private);
    BPM_->CheckAccuracy(gt_path, test_path);
    ros::spin();

    delete BPM_;
    return 0;
}