#include <PbMap/point_block_struct.h>
#include <PbMap/point_block_map.h>


void BlockPointMap::Init(ros::NodeHandle &nh, ros::NodeHandle &nh_private){
    nh_ = nh;
    nh_private_ = nh_private;
    std::string ns = ros::this_node::getName();
    
	Eigen::Vector3d robots_scale;

	/* init color */
    vector<double> CR, CB, CG;
	nh_private_.param(ns + "/point_block/HeightcolorR", 
        CR, {});
    nh_private_.param(ns + "/point_block/HeightcolorG", 
        CG, {});
    nh_private_.param(ns + "/point_block/HeightcolorB", 
        CB, {});
	nh_private_.param(ns + "/point_block/show_freq", 
        show_freq_, 2.0);
	nh_private_.param(ns + "/point_block/show_voxel", 
        show_vox_, true);
	nh_private_.param(ns + "/point_block/show_voxel", 
        show_pts_, false);

	std_msgs::ColorRGBA color;
    colorhsize_ = (map_upbd_(2) - origin_(2)) / (CG.size() - 1);
    for(int i = 0; i < CG.size(); i++){
        color.a = 1.0;
        color.r = CR[i]/255;
        color.g = CG[i]/255;
        color.b = CB[i]/255;
        color_list_.push_back(color);
    }

	vox_pub_ = nh_.advertise<visualization_msgs::MarkerArray>(ns + "/point_block/voxvis", 10);
	pts_pub_ = nh_.advertise<visualization_msgs::MarkerArray>(ns + "/point_block/points", 10);
	vis_timer_ = nh_.createTimer(ros::Duration(1.0 / show_freq_), &BlockPointMap::ShowMapCallback, this);

	/* init sensor trans */
    Eigen::Quaterniond cam2bodyrot;
    nh_private_.param(ns + "/point_block/CamtoBody_Quater_x",
        cam2bodyrot.x(), 0.0);
    nh_private_.param(ns + "/point_block/CamtoBody_Quater_y",
        cam2bodyrot.y(), 0.0);
    nh_private_.param(ns + "/point_block/CamtoBody_Quater_z",
        cam2bodyrot.z(), 0.0);
    nh_private_.param(ns + "/point_block/CamtoBody_Quater_w",
        cam2bodyrot.w(), 1.0);
    nh_private_.param(ns + "/point_block/CamtoBody_Trans_x",
        sen_tra_.x(), 0.0);
    nh_private_.param(ns + "/point_block/CamtoBody_Trans_y",
        sen_tra_.y(), 0.0);
    nh_private_.param(ns + "/point_block/CamtoBody_Trans_z",
        sen_tra_.z(), 1.0);
    sen_rot_ = cam2bodyrot.matrix();


	/* map parameters */
    nh_private_.param(ns + "/point_block/minX", 
        origin_.x(), -10.0);
    nh_private_.param(ns + "/point_block/minY", 
        origin_.y(), -10.0);
    nh_private_.param(ns + "/point_block/minZ", 
        origin_.z(), 0.0);
    nh_private_.param(ns + "/point_block/maxX", 
        map_upbd_.x(), 10.0);
    nh_private_.param(ns + "/point_block/maxY", 
        map_upbd_.y(), 10.0);
    nh_private_.param(ns + "/point_block/maxZ", 
        map_upbd_.z(), 0.0);
    nh_private_.param(ns + "/point_block/blockX", 
        block_size_.x(), 5);
    nh_private_.param(ns + "/point_block/blockY", 
        block_size_.y(), 5);
    nh_private_.param(ns + "/point_block/blockZ", 
        block_size_.z(), 3);
    nh_private_.param(ns + "/point_block/LocalBlockNumX", 
        local_block_num_.x(), 7);
    nh_private_.param(ns + "/point_block/LocalBlockNumY", 
        local_block_num_.y(), 7);
    nh_private_.param(ns + "/point_block/LocalBlockNumZ", 
        local_block_num_.z(), 3);
    nh_private_.param(ns + "/point_block/resolution", 
        resolution_, 0.2);
    nh_private_.param(ns + "/point_block/sensor_max_range", 
        max_range_, 4.5);
    nh_private_.param(ns + "/point_block/occ_max", 
        thr_max_, 0.9);
    nh_private_.param(ns + "/point_block/occ_min", 
        thr_min_, 0.1);
    nh_private_.param(ns + "/point_block/pro_miss_free", 
        pro_miss_, 0.8);    

    map_upbd_.x() = ceil((map_upbd_.x() - origin_.x())/resolution_) * resolution_;
    map_upbd_.y() = ceil((map_upbd_.y() - origin_.y())/resolution_) * resolution_;
    map_upbd_.z() = ceil((map_upbd_.z() - origin_.z())/resolution_) * resolution_;

    double dx = origin_.x() - (floor((origin_.x())/resolution_)) * resolution_;
    double dy = origin_.y() - (floor((origin_.y())/resolution_)) * resolution_;
    double dz = origin_.z() - (floor((origin_.z())/resolution_)) * resolution_;

    origin_.x() -= dx;
    origin_.y() -= dy;
    origin_.z() -= dz;

    map_upbd_.x() += resolution_;
    map_upbd_.y() += resolution_;
    map_upbd_.z() += resolution_;

    voxel_num_.x() = ceil((map_upbd_.x())/resolution_);
    voxel_num_.y() = ceil((map_upbd_.y())/resolution_);
    voxel_num_.z() = ceil((map_upbd_.z())/resolution_);

    map_upbd_ = origin_ + map_upbd_ - Eigen::Vector3d(1e-4, 1e-4, 1e-4);
    map_lowbd_ = origin_ + Eigen::Vector3d(1e-4, 1e-4, 1e-4);

    block_num_.x() = ceil(double(voxel_num_.x()) / block_size_.x());
    block_num_.y() = ceil(double(voxel_num_.y()) / block_size_.y());
    block_num_.z() = ceil(double(voxel_num_.z()) / block_size_.z());

    blockscale_.x() = resolution_*block_size_.x();
    blockscale_.y() = resolution_*block_size_.y();
    blockscale_.z() = resolution_*block_size_.z();

    cout<<"origin_:"<<origin_.transpose()<<endl;
    cout<<"block_num_:"<<block_num_.transpose()<<endl;

    thr_max_ = log(thr_max_ / (1 - thr_max_));
    thr_min_ = log(thr_min_ / (1 - thr_min_));
    pro_miss_ = log((1 - pro_miss_) / pro_miss_);



	/* statistic */
	nh_private_.param(ns + "/point_block/statistic_v", 
		stat_, false);
    nh_private_.param(ns + "/Exp/maxX", 
        stat_upbd_.x(), -10.0);
    nh_private_.param(ns + "/Exp/maxY", 
        stat_upbd_.y(), -10.0);
    nh_private_.param(ns + "/Exp/maxZ", 
        stat_upbd_.z(), 0.0);
    nh_private_.param(ns + "/Exp/minX", 
        stat_lowbd_.x(), 10.0);
    nh_private_.param(ns + "/Exp/minY", 
        stat_lowbd_.y(), 10.0);
    nh_private_.param(ns + "/Exp/minZ", 
        stat_lowbd_.z(), 0.0);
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

void BlockPointMap::ShowMapCallback(const ros::TimerEvent &e){

}

void BlockPointMap::StatisticV(const ros::TimerEvent &e){

}

