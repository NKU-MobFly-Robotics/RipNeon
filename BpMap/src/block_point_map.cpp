#include <PbMap/point_block_struct.h>
#include <PbMap/point_block_map.h>


void BlockPointMap::Init(ros::NodeHandle &nh, ros::NodeHandle &nh_private){
    nh_ = nh;
    nh_private_ = nh_private;
    std::string ns = ros::this_node::getName();
    
	Eigen::Vector3d robots_scale;

	/**** map parameters ****/
    nh_private_.param(ns + "/PointBlock/minX", 
        origin_.x(), -10.0);
    nh_private_.param(ns + "/PointBlock/minY", 
        origin_.y(), -10.0);
    nh_private_.param(ns + "/PointBlock/minZ", 
        origin_.z(), 0.0);
    nh_private_.param(ns + "/PointBlock/maxX", 
        map_upbd_.x(), 10.0);
    nh_private_.param(ns + "/PointBlock/maxY", 
        map_upbd_.y(), 10.0);
    nh_private_.param(ns + "/PointBlock/maxZ", 
        map_upbd_.z(), 0.0);
    nh_private_.param(ns + "/PointBlock/blockX", 
        block_size_.x(), 5);
    nh_private_.param(ns + "/PointBlock/blockY", 
        block_size_.y(), 5);
    nh_private_.param(ns + "/PointBlock/blockZ", 
        block_size_.z(), 3);
    nh_private_.param(ns + "/PointBlock/LocalBlockNumX", 
        local_block_num_.x(), 7);
    nh_private_.param(ns + "/PointBlock/LocalBlockNumY", 
        local_block_num_.y(), 7);
    nh_private_.param(ns + "/PointBlock/LocalBlockNumZ", 
        local_block_num_.z(), 3);
    nh_private_.param(ns + "/PointBlock/resolution", 
        resolution_, 0.2);
    nh_private_.param(ns + "/PointBlock/sensor_max_range", 
        sensor_range_, 20.5f);
    nh_private_.param(ns + "/PointBlock/rot_x", 
        sen_odom_rot_.x(), 0.0);
    nh_private_.param(ns + "/PointBlock/rot_y", 
        sen_odom_rot_.y(), 0.0);
    nh_private_.param(ns + "/PointBlock/rot_z", 
        sen_odom_rot_.z(), 0.0);
    nh_private_.param(ns + "/PointBlock/rot_w", 
        sen_odom_rot_.w(), 1.0);
    nh_private_.param(ns + "/PointBlock/world_frame_pts", 
        world_frame_pts_, false);
    nh_private_.param(ns + "/PointBlock/occ_max", 
        thr_max_, 0.9f);
    nh_private_.param(ns + "/PointBlock/occ_min", 
        thr_min_, 0.1f);
    nh_private_.param(ns + "/PointBlock/pro_miss_free", 
        pro_miss_, 0.8f);    
    nh_private_.param(ns + "/PointBlock/inflate_scale", 
        inflate_r_scale_, 0.5);



    /* create read write path */
    nh_private.param(ns + "/PointBlock/Path", 
        map_path_, map_path_);
    int tn;
    nh_private.param(ns + "/PointBlock/thread_num", 
        tn, 5);
    thread_num_ = tn;
    string command;
    time_t now = time(0);
    tm* t=localtime(&now);
    map_path_ = map_path_+"/"+to_string(t->tm_year+1900)+"_"+to_string(t->tm_mon+1)+"_"+to_string(t->tm_mday)
    +"_"+to_string(t->tm_hour)+"_"+to_string(t->tm_min)+"_"+to_string(t->tm_sec);//+"_"+to_string(SDM_->self_id_);
    command = "mkdir "+map_path_;
    cout<<"map command:"<<command<<endl;
    cout<<"map path_:"<<map_path_<<endl;
    system(command.c_str());

    /* set map data */
    sensor_range_2_ = sensor_range_ * sensor_range_;

    bs_x_(0) = block_size_(0);
    bs_x_(1) = block_size_(1) * block_size_(0);
    bs_x_(2) = block_size_(0) * block_size_(1) * block_size_(2);

    res_inv_ = 1.0 / resolution_;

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

    // map_upbd_ = origin_ + map_upbd_ - Eigen::Vector3d(1e-4, 1e-4, 1e-4);
    map_lowbd_ = origin_ + Eigen::Vector3d(1e-4, 1e-4, 1e-4);

    block_num_.x() = ceil(double(voxel_num_.x()) / block_size_.x());
    block_num_.y() = ceil(double(voxel_num_.y()) / block_size_.y());
    block_num_.z() = ceil(double(voxel_num_.z()) / block_size_.z());


    local_block_num_.x() = min(local_block_num_.x(), block_num_.x());
    local_block_num_.y() = min(local_block_num_.y(), block_num_.y());
    local_block_num_.z() = min(local_block_num_.z(), block_num_.z());

    blockscale_.x() = resolution_*block_size_.x();
    blockscale_.y() = resolution_*block_size_.y();
    blockscale_.z() = resolution_*block_size_.z();

    map_upbd_ = origin_ + block_num_.cast<double>().cwiseProduct(blockscale_) - Eigen::Vector3d(1e-4, 1e-4, 1e-4);

    bs_inv_.x() = 1.0 / blockscale_.x();
    bs_inv_.y() = 1.0 / blockscale_.y();
    bs_inv_.z() = 1.0 / blockscale_.z();

    local_scale_.x() = blockscale_.x() * local_block_num_.x();
    local_scale_.y() = blockscale_.y() * local_block_num_.y();
    local_scale_.z() = blockscale_.z() * local_block_num_.z();

    for(int dim = 0; dim < 3; dim++){
        inflate_r_size_ = ceil(max(inflate_r_scale_ * 0.5 - resolution_ * 0.5 + 1e-3, 0.0) * res_inv_) + 0.001;
        if(block_size_(dim) < inflate_r_size_){
            cout<<block_size_.transpose()<<endl;
            cout<<inflate_r_size_<<endl;
            ROS_ERROR("error: inflate_size >= block_size(%d)", dim);
            ros::shutdown();
        }
        if(block_size_(dim) < 2){
            cout<<block_size_.transpose()<<endl;
            ROS_ERROR("error: inflate_size >= 2");
            ros::shutdown();
        }
        if(inflate_r_size_ == 0){
            cout<<block_size_.transpose()<<endl;
            cout<<inflate_r_size_<<endl;
            ROS_ERROR("error: inflate_size = 0");
            ros::shutdown();
        }
        bline_margin_(dim) = resolution_ * max(inflate_r_size_, 2);
    }

    /* for quick iter */
    six_connect_vec_.emplace_back(Eigen::Vector3i(-1, 0, 0));
    six_iter_idx_.push_back({0, -1});
    six_cross_iter_idx_.push_back({-1, block_size_(0) - 1});

    six_connect_vec_.emplace_back(Eigen::Vector3i(1, 0, 0));
    six_iter_idx_.push_back({0, 1});
    six_cross_iter_idx_.push_back({1, 1 - block_size_(0)});

    six_connect_vec_.emplace_back(Eigen::Vector3i(0, -1, 0));
    six_iter_idx_.push_back({0, -block_size_(0)});
    six_cross_iter_idx_.push_back({-local_block_num_(0), block_size_(0) * (block_size_(1) - 1)});

    six_connect_vec_.emplace_back(Eigen::Vector3i(0, 1, 0));
    six_iter_idx_.push_back({0, block_size_(0)});
    six_cross_iter_idx_.push_back({local_block_num_(0), -block_size_(0) * (block_size_(1) - 1)});

    six_connect_vec_.emplace_back(Eigen::Vector3i(0, 0, -1));
    six_iter_idx_.push_back({0, -block_size_(0)*block_size_(1)});
    six_cross_iter_idx_.push_back({-local_block_num_(0) * local_block_num_(1), block_size_(0) * block_size_(1) * (block_size_(2) - 1)});

    six_connect_vec_.emplace_back(Eigen::Vector3i(0, 0, 1));
    six_iter_idx_.push_back({0, block_size_(0)*block_size_(1)});
    six_cross_iter_idx_.push_back({local_block_num_(0) * local_block_num_(1), -block_size_(0) * block_size_(1) * (block_size_(2) - 1)});

    for(int x = -inflate_r_size_; x <= inflate_r_size_; x++){
        for(int y = -inflate_r_size_; y <= inflate_r_size_; y++){
            for(int z = -inflate_r_size_; z <= inflate_r_size_; z++){
                double dx = max(0.0, abs(x) * resolution_ - 0.5 * resolution_);
                double dy = max(0.0, abs(y) * resolution_ - 0.5 * resolution_);
                double dz = max(0.0, abs(z) * resolution_ - 0.5 * resolution_);
                if(dx * dx + dy * dy + dz * dz < inflate_r_scale_ * inflate_r_scale_){
                    inflate_vec_.emplace_back(Eigen::Vector3i(x, y, z));
                }
            }
        }
    }

    local_origin_ = origin_;
    local_upbd_ = local_origin_ + local_scale_ - Eigen::Vector3d::Ones() * 1e-3;
    local_lowbd_ = local_origin_ + Eigen::Vector3d::Ones() * 1e-3;
    update_upbd_ = local_upbd_ - bline_margin_;
    update_lowbd_ = local_lowbd_ + bline_margin_;

    local_origin_idx_.setZero();
    local_up_idx_ = local_origin_idx_ + local_block_num_ - Eigen::Vector3i::Ones();
    PVBs_.resize(local_block_num_.x()*local_block_num_.y()*local_block_num_.z());
    Eigen::Vector3i it;
    for(int z = 0; z < local_block_num_.z(); z++){
        for(int y = 0; y < local_block_num_.y(); y++){
            for(int x = 0; x < local_block_num_.x(); x++){
                it = Eigen::Vector3i(x, y, z);
                int idx = x + y * local_block_num_.x() + z * local_block_num_.x() * local_block_num_.y();
                PVBs_[idx] = make_shared<PV_Block>();
                float loggodds_init = thr_min_ - 100.0;
                PVBs_[idx]->Reset(block_size_(0) * block_size_(1) * block_size_(2), loggodds_init);
                PVBs_[idx]->PvbFlags_ |= PVB_EMPTY;
                PVBs_[idx]->origin_ = Eigen::Vector3i(x * block_num_(0), y * block_num_(1), z * block_num_(2));
                PVBs_[idx]->id_ = GetBlockId(it);
            }
        }
    }

    cout<<"origin_:"<<origin_.transpose()<<endl;
    cout<<"map_lowbd_:"<<map_lowbd_.transpose()<<endl;
    cout<<"map_upbd_:"<<map_upbd_.transpose()<<endl;
    cout<<"block_num_:"<<block_num_.transpose()<<endl;
    cout<<"local_origin_:"<<local_origin_.transpose()<<endl;
    cout<<"local_upbd_:"<<local_upbd_.transpose()<<endl;
    cout<<"local_lowbd_:"<<local_lowbd_.transpose()<<endl;
    cout<<"update_upbd_:"<<update_upbd_.transpose()<<endl;
    cout<<"update_lowbd_:"<<update_lowbd_.transpose()<<endl;
    cout<<"local_up_idx_:"<<local_up_idx_.transpose()<<endl;
    cout<<"local_origin_idx_:"<<local_origin_idx_.transpose()<<endl;
    cout<<"inflate_r_size_:"<<inflate_r_size_<<endl;
    cout<<"resolution_:"<<resolution_<<endl;
    cout<<"sensor_range_:"<<sensor_range_<<endl;

    thr_max_ = log(thr_max_ / (1 - thr_max_));
    thr_min_ = log(thr_min_ / (1 - thr_min_));
    pro_miss_ = log((1 - pro_miss_) / pro_miss_);
    free_thr_ = thr_min_ - 1e-3;

    cout<<"thr_max_:"<<thr_max_<<endl;
    cout<<"pro_miss_:"<<pro_miss_<<endl;
    cout<<"thr_min_:"<<thr_min_<<endl;
    have_pose_ = false;

	/**** points lidar image ****/
    nh_private_.param(ns + "/PointBlock/Dtheta", 
        dtheta_, 0.1);
    nh_private_.param(ns + "/PointBlock/Dpsi", 
        dpsi_, 0.1);
    uint16_t h_size, v_size;
    dtheta_inv_ = 1.0 / dtheta_;
    dpsi_inv_ = 1.0 / dpsi_;
    h_size = ceil(M_PI * 2 * dtheta_inv_);
    v_size = ceil(M_PI * dpsi_inv_);
    dtheta_ = M_PI * 2 / h_size; 
    dpsi_ = M_PI / v_size; 
    dtheta_inv_ = 1.0 / dtheta_;
    dpsi_inv_ = 1.0 / dpsi_;
    cout<<"h_size:"<<h_size<<endl;
    cout<<"v_size:"<<v_size<<endl;
    cout<<"dtheta_:"<<dtheta_<<endl;
    cout<<"dpsi_:"<<dpsi_<<endl;

    InitRdImg(ray_depth_img_, h_size, v_size);


	/**** init color ****/
    vector<double> CR, CB, CG;
	nh_private_.param(ns + "/PointBlock/HeightcolorR", 
        CR, {});
    nh_private_.param(ns + "/PointBlock/HeightcolorG", 
        CG, {});
    nh_private_.param(ns + "/PointBlock/HeightcolorB", 
        CB, {});
	nh_private_.param(ns + "/PointBlock/show_freq", 
        show_freq_, 2.0);
	nh_private_.param(ns + "/PointBlock/show_voxel", 
        show_vox_, true);
	nh_private_.param(ns + "/PointBlock/show_pts", 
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

	vox_pub_ = nh_.advertise<visualization_msgs::MarkerArray>(ns + "/PointBlock/voxvis", 10);
	pts_pub_ = nh_.advertise<visualization_msgs::MarkerArray>(ns + "/PointBlock/points", 10);
	vis_timer_ = nh_.createTimer(ros::Duration(1.0 / show_freq_), &BlockPointMap::ShowMapCallback, this);

    cout<<"color_list_:"<<color_list_.size()<<endl;

	/**** statistic ****/
	nh_private_.param(ns + "/PointBlock/statistic_v", 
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
    stat_n_ = 0;
    if(stat_){
        stat_pub_ = nh.advertise<std_msgs::Float32>(ns + "/PointBlock/stat_v", 1);
        stat_timer_ = nh.createTimer(ros::Duration(0.5), &BlockPointMap::StatisticV, this);
    }

    debug_pub_ = nh_.advertise<visualization_msgs::Marker>(ns + "/PointBlock/debug", 10);

    // pair<uint16_t, uint16_t> idx;
    // Eigen::Vector3d pt_test(-5.954, 0.113, 2.243);
    // double theta, psi;
    // psi = atan2(pt_test(2), sqrt(pt_test(0) * pt_test(0) + pt_test(1) * pt_test(1)));
    // cout<<"psi1"<<psi<<endl;
    // cout<<"dpsi_inv_:"<<dpsi_inv_<<"  dpsi_:"<<dpsi_<<endl;
    // psi += M_PI_2;
    // theta = atan2(pt_test(1), pt_test(0)) + M_PI;
    // cout<<"psi2"<<psi<<endl;
    // cout<<"dpsi_inv_ * psi"<<dpsi_inv_ * psi<<endl;
    
    // idx.first = dpsi_inv_ * psi;
    // idx.second = dtheta_inv_ * theta;
    // cout<<"idx test:"<<idx.first<<"  "<<idx.second<<endl;
}

void BlockPointMap::SetPose(const geometry_msgs::Pose &pose){
    Eigen::Quaterniond q;
    q.x() = pose.orientation.x;
    q.y() = pose.orientation.y;
    q.z() = pose.orientation.z;
    q.w() = pose.orientation.w;
    q.normalize();
    sen_rot_ = q.toRotationMatrix() * sen_odom_rot_.toRotationMatrix();
    sen_rot_inv_ = sen_rot_.transpose();
    sen_tra_.x() = pose.position.x;
    sen_tra_.y() = pose.position.y;
    sen_tra_.z() = pose.position.z;
    have_pose_ = true;
}


void BlockPointMap::ResetLocalMap(const Eigen::Vector3d &p){
    Eigen::Vector3d new_origin;
    Eigen::Vector3i new_origin_idx, new_up_idx, it, diff;

    for(int dim = 0; dim < 3; dim++){
        if(p(dim) + 0.5*local_scale_(dim) >= map_upbd_(dim)) new_origin(dim) = map_upbd_(dim) - local_scale_(dim) + 1e-3;
        else if(p(dim) - 0.5*local_scale_(dim) <= map_lowbd_(dim)) new_origin(dim) = map_lowbd_(dim)+1e-3;
        else new_origin(dim) = p(dim) - local_scale_(dim) * 0.5;
    }

    if(!GetBlock3Id(new_origin, new_origin_idx)){
        cout<<"new_origin:"<<new_origin.transpose()<<endl;
        cout<<"origin_:"<<origin_.transpose()<<endl;
        cout<<"p:"<<p.transpose()<<endl;
        cout<<"local_scale_:"<<local_scale_.transpose()<<endl;
        cout<<"p - 0.5*local_scale_:"<<(p - 0.5*local_scale_).transpose()<<endl;
        cout<<"map_lowbd_:"<<map_lowbd_.transpose()<<endl;
        ROS_ERROR("error ResetLocalMap");
        ros::shutdown();
        return;
    }
    new_origin = new_origin_idx.cast<double>().cwiseProduct(blockscale_) + origin_;
    new_up_idx = new_origin_idx + local_block_num_ - Eigen::Vector3i::Ones();

    diff = new_origin_idx - local_origin_idx_;
    // cout<<"diff:"<<diff.transpose()<<endl;
    if(diff.dot(diff) < 1e-3) return;
    double t0 = ros::WallTime::now().toSec();

    // change blockids, out blockids and new blockids
    list<Eigen::Vector3i> out_idxs; // global idx3
    list<pair<int, Eigen::Vector3i>> new_idxs; // global idx, global idx3
    list<pair<int, Eigen::Vector3i>> change_idxs; // old local idx, global idx3
    for(int x = 0; x < local_block_num_(0); x++){
        for(int y = 0; y < local_block_num_(1); y++){
            for(int z = 0; z < local_block_num_(2); z++){
                it = Eigen::Vector3i(x, y, z) + local_origin_idx_;
                bool isc = true;
                for(int dim = 0; dim < 3; dim++){
                    if(it(dim) < new_origin_idx(dim) || it(dim) > new_up_idx(dim)){
                        isc = false;
                        break;
                    }
                }
                if(!isc) {
                    out_idxs.emplace_back(it);
                    it = new_up_idx - Eigen::Vector3i(x, y, z);
                    int lid = GetBlockId(it);
                    new_idxs.push_back({lid, it});

                }
                else {
                    int lid = GetLocalBlockId(it);
                    if(lid < 0 || lid >= PVBs_.size()) { //debug
                        cout<<"di:"<<(it - local_origin_idx_).transpose()<<endl;
                        cout<<"it:"<<it.transpose()<<endl;

                        ROS_ERROR("ResetLocalMap() impossible GetLocalBlockId-1");
                        ros::shutdown();
                        continue;
                    }
                    change_idxs.push_back({lid, it});
                    // it = new_up_idx - Eigen::Vector3i(x, y, z);
                    // lid = GetBlockId(it);
                    // new_idxs.push_back({lid, it});
                }
            }
        }
    }

    // add out block to list
    std::vector<std::thread> threads_w;
    // vector<int> oidx;
    for(auto &b : out_idxs){
        int id = GetBlockId(b);
        int lid = GetLocalBlockId(b);
        // cout<<"out lid:"<<lid<<endl;

        if(id < 0) { // out map, dont save
            continue;
        }
        // if(lid >= GBS_local_.size()) { //debug
        //     ROS_ERROR("ResetLocalMap() impossible GetLocalBlockId1 %d", lid);
        //     ros::shutdown();
        //     continue;
        // }
        // ROS_WARN("out_idxs");
        // cout<<"id:"<<id<<endl;
        // cout<<"bd:"<<(b - local_origin_idx_).transpose()<<endl;
        // cout<<"b:"<<(b).transpose()<<endl;

        bool flag = SaveData(id, PVBs_[lid]);

        // oidx.emplace_back(id);
        // threads_w.emplace_back(&BlockMapLite::SaveData, this, oidx.back(), std::ref(GBS_local_[lid]));
    }
    for(auto& t : threads_w){
        t.join();
    }

    // change idx
    Eigen::Vector3d lo = local_origin_; //debug
    Eigen::Vector3d lo_ub = local_upbd_; //debug
    Eigen::Vector3d lo_lb = local_lowbd_; //debug
    Eigen::Vector3i lo_oi = local_origin_idx_;
    Eigen::Vector3i lo_ui = local_up_idx_;

    local_origin_ = new_origin;
    local_origin_idx_ = new_origin_idx;
    local_up_idx_ = new_up_idx;
    local_upbd_ = local_origin_ + local_scale_ - Eigen::Vector3d::Ones() * 1e-3;
    local_lowbd_ = local_origin_ + Eigen::Vector3d::Ones() * 1e-3;
    update_upbd_ = local_upbd_ - bline_margin_;
    update_lowbd_ = local_lowbd_ + bline_margin_;

    list<pair<int, shared_ptr<PV_Block>>> change_list; // new id, block
    for(auto &bid : change_idxs){
        int lid = GetLocalBlockId(bid.second);
        if(lid < 0 || lid >= PVBs_.size()) { //debug

            ros::shutdown();
            break;
        }
        change_list.push_back({lid, PVBs_[bid.first]});
    }
    for(auto &ci : change_list){
        PVBs_[ci.first] = ci.second;
    }

    vector<Eigen::Vector3d> debug_l;
    for(auto &bid: new_idxs){
        int lid = GetLocalBlockId(bid.second);
        bool flag = ReadData(bid.first, PVBs_[lid]);
        if(flag){
            debug_l.emplace_back(PVBs_[lid]->origin_.cast<double>() * resolution_ + origin_ + blockscale_ * 0.5);
        }
    }
    DebugShow(debug_l);
    cout<<"read write cost t:"<<ros::WallTime::now().toSec() - t0<<endl;
}

bool BlockPointMap::InsertPts(const sensor_msgs::PointCloud2ConstPtr &pcl){
    // ROS_WARN("InsertPts0");
    if(!have_pose_) return false;
    // ROS_WARN("InsertPts1");

    Eigen::Vector3d up_diff = update_upbd_ - sen_tra_;
    Eigen::Vector3d low_diff = update_lowbd_ - sen_tra_;
    for(int dim = 0; dim < 3; dim++){
        if(up_diff(dim) < 0 || low_diff(dim) > 0) {
            cout<<"sen_tra_:"<<sen_tra_.transpose()<<endl;
            cout<<"update_upbd_:"<<update_upbd_.transpose()<<endl;
            cout<<"update_lowbd_:"<<update_lowbd_.transpose()<<endl;
            return false;
        }    
    }

    new_occ_.clear(), delete_occ_.clear(), new_free_.clear(), new_frontier_.clear(), delete_frontier_.clear();

    vector<Eigen::Vector3d> debug_occ;
    vector<Eigen::Vector3d> debug_free_cast;
    vector<Eigen::Vector3d> debug_free;
    vector<Eigen::Vector3d> debug_unknown;

    vector<pair<uint32_t, uint16_t>> expanded_list; // <bid, vid>
    vector<pair<uint32_t, uint16_t>> open_list; // <bid, vid>
    vector<pair<uint32_t, uint16_t>> occ_list; // occupied pts, new + old
    vector<pair<uint32_t, uint16_t>> cast_free_list; // pts out update range, update after occ pts
    vector<pair<uint32_t, uint16_t>> frontier_out_fc; // frontier out fc bbx, directly maintained
    vector<pair<uint32_t, uint16_t>> frontier_update_edge; // frontier \in (fc bbx - update bbx), must be examined  
    vector<pair<uint32_t, uint16_t>> frontier_unknown; // frontier must near these voxels
    vector<pair<uint32_t, uint16_t>> pre_frontier; // frontier may be deleted

    /*** iterate points ***/
    std::vector<int> indices;
    pcl::PointCloud<pcl::PointXYZ>::Ptr points(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*pcl, *points);
    pcl::removeNaNFromPointCloud(*points, *points, indices);

    ResetRdImg(ray_depth_img_);
    // ROS_WARN("InsertPts2");
    // ROS_WARN("occ check");
    // for(auto &blk : PVBs_){
    //     int c = 0;
    //     for(auto &v : blk->vox_){
    //         if(v.PvFlags_ & PV_BFS){
    //             StopageDebug("v.PvFlags_ & PV_BFS");
    //             return false;
    //         }
    //         if(v.log_odds_ > 0){
    //             c++;
    //         }
    //     }
    //     // if(c != blk->occ_idx_.size()){
    //     //     cout<<"blk:"<<blk->id_<<endl;
    //     //     cout<<"c:"<<c<<"  o:"<<blk->occ_idx_.size()<<endl;
    //     //     StopageDebug("c != blk->occ_idx_.size()");
    //     //     return false;
    //     // }
    // }
    // int bdub0, vdub0;
    
    // Eigen::Vector3d pdbug32(-24.4, -1.88, 12.9);
    // GetVox(bdub0, vdub0, pdbug32);
    // cout<<"lo20:"<<PVBs_[bdub0]->vox_[vdub0].log_odds_<<endl;
    // cout<<"flag20:"<<int(PVBs_[bdub0]->vox_[vdub0].PvFlags_)<<endl;
    // cout<<"bdub20:"<<bdub0<<" vdub2:"<<vdub0<<endl;

    pair<uint32_t, uint16_t> idx;
    Eigen::Vector3d pt_w, pt_c;
    PointVox *vox;
    for(pcl::PointCloud<pcl::PointXYZ>::const_iterator pcl_it = points->begin(); pcl_it != points->end(); pcl_it++){
        // cout<<"iterate points1"<<endl;
        if(world_frame_pts_){
            pt_w(0) = pcl_it->x;
            pt_w(1) = pcl_it->y;
            pt_w(2) = pcl_it->z;
            pt_c = sen_rot_inv_ * (pt_w - sen_tra_);
        }
        else{
            pt_c(0) = pcl_it->x;
            pt_c(1) = pcl_it->y;
            pt_c(2) = pcl_it->z;
            pt_w = sen_rot_ * pt_c + sen_tra_;
        }
        // cout<<"iterate points2"<<endl;

        if(LoadRdImgPt(ray_depth_img_, pt_c)){ // load lidar point in Rd image
            // cout<<"iterate points2.1"<<endl;

            if(CastPointInUpdate(idx, pt_w, up_diff, low_diff)){
                // if(idx.first >= PVBs_.size() || idx.second >= PVBs_[idx.first]->vox_.size()){
                //     StopageDebug("IP1");
                // }
                vox = &PVBs_[idx.first]->vox_[idx.second];
                if(vox->PvFlags_ & PV_FRONTIER){
                    delete_frontier_.emplace_back(idx);
                    vox->PvFlags_ &= PV_RESET_FRONTIER;
                }
                if(vox->PvFlags_ & PV_FULL){
                    vox->pts_.pop_front();
                }
                else{
                    if(vox->pts_.size() + 1 >= pts_num_){
                        vox->PvFlags_ |= PV_FULL;
                    }
                }

                if(!(vox->PvFlags_ & PV_OCC)){
                    // Eigen::Vector3d p_test;
                    // p_test = Id2LocalPos(PVBs_[idx.first]->origin_, idx.second);
                    // debug_occ.emplace_back(p_test);
                    // if(p_test(1) > 20.0){
                    //     cout<<"p_test0:"<<p_test.transpose()<<endl;
                    //     cout<<"pt_w0:"<<pt_w.transpose()<<endl;
                    // }
                    occ_list.emplace_back(idx);
                    expanded_list.emplace_back(idx);
                    BfsExpand(open_list, idx);
                    if(vox->log_odds_ < 0.0){
                        new_occ_.emplace_back(idx);
                    }
                    vox->log_odds_ = thr_max_;
                    vox->PvFlags_ |= PV_BFS_OCC;
                    PVBs_[idx.first]->PvbFlags_ &= PVB_RESET_EMPTY;
                }
                vox->pts_.emplace_back(pt_w);
            }
            else{ // update after updating all occ pts
                cast_free_list.emplace_back(idx);
            }
        }
        // cout<<"iterate points3"<<endl;
    }
    // cout<<"cast_free_list:"<<cast_free_list.size()<<endl;

    for(auto &idx_f : cast_free_list){
        // if(idx_f.first >= PVBs_.size() || idx_f.second >= PVBs_[idx_f.first]->vox_.size()){
        //     StopageDebug("IP2");
        // }
        vox = &PVBs_[idx_f.first]->vox_[idx_f.second];
        if(vox->PvFlags_ & PV_FRONTIER_BFS) continue;
        if(vox->log_odds_ > 0) continue; // pervious occ

        vox->log_odds_ += pro_miss_;
        vox->PvFlags_ |= PV_BFS;
        expanded_list.emplace_back(idx_f);
        BfsExpand(open_list, idx_f);

        // Eigen::Vector3d p_test;
        // p_test = Id2LocalPos(PVBs_[idx_f.first]->origin_, idx_f.second);
        // debug_free_cast.emplace_back(p_test);
        // if(vox->log_odds_ - pro_miss_ > 0.0){ // occ 2 free
        //     vox->log_odds_ = max(vox->log_odds_, thr_min_);
        //     vox->pts_.clear();
        //     vox->PvFlags_ &= PV_RESET_FULL;
        //     new_free_.emplace_back(idx_f);
        //     delete_occ_.emplace_back(idx_f);
        // }
        if(vox->log_odds_ < free_thr_){ // uknown 2 free
            PVBs_[idx_f.first]->PvbFlags_ &= PVB_RESET_EMPTY;
            vox->log_odds_ = thr_min_;
            new_free_.emplace_back(idx_f);
        }
    }
    // ROS_WARN("InsertPts3");
    // cout<<"open_list:"<<open_list.size()<<endl;
    // getchar();


    /*** add bfs occ and frontier ***/
    double sr2 = (sensor_range_ + resolution_*3) * (sensor_range_ + resolution_*3);
    idx.first = 0;
    Eigen::Vector3d pt;
    Eigen::Vector3d fc_upbd, fc_lowbd; // frontier check bbx
    fc_upbd = update_upbd_ + Eigen::Vector3d::Ones() * resolution_;
    fc_lowbd = update_lowbd_ - Eigen::Vector3d::Ones() * resolution_;
    for(auto &blk : PVBs_){
        if(!(blk->PvbFlags_ & PVB_OCC)){
            double r = 0.0;
            for(int dim = 0; dim < 3; dim++){
                r += pow(max(0.0, abs(sen_tra_(dim) - (blockscale_(dim) * 0.5 + blk->origin_(dim) * resolution_ + origin_(dim)))), 2);
            }
            if(r > sr2){
                idx.first++;
                continue;
            }
        }
        /** check occ pts **/
        // cout<<"blk1"<<blk->vox_.size()<<"  id:"<<blk->id_<<endl;
        // cout<<"idx.first:"<<idx.first<<endl;
        // cout<<(blk == NULL)<<endl;
        // idx.first = blk->id_;
        
        for(auto &p : blk->occ_idx_){
            // if(p >= blk->vox_.size()){
            //     StopageDebug("IP3");
            // }
            vox = &blk->vox_[p];

            if(vox->PvFlags_ & PV_BFS) {

                continue; // updated
            }
            idx.second = p;

            /* get pt */
            pt = Id2LocalPos(blk->origin_, p);
            Eigen::Vector3d p_test;
            p_test = Id2LocalPos(PVBs_[idx.first]->origin_, idx.second);
            // if(p_test(1) > 20.0){
            //     cout<<"idx:"<<idx.first<<" "<<idx.second<<"  bid:"<<PVBs_[idx.first]->id_<<endl;
            //     cout<<"p_test2:"<<p_test.transpose()<<endl;
            //     cout<<"pt:"<<pt.transpose()<<endl;
            // }

            /* pt out update bbx, directly up load occ and continue */
            if(pt(0) > update_upbd_(0) || pt(1) > update_upbd_(1) || pt(2) > update_upbd_(2) || pt(0) < update_lowbd_(0)
                     || pt(1) < update_lowbd_(1) || pt(2) < update_lowbd_(2)){
                occ_list.emplace_back(idx);
                continue;
            }

            /* occ pt update */
            if(RdImgFree(pt)){ // occ pt inside free space, expand
                vox->log_odds_ += pro_miss_;
                vox->PvFlags_ |= PV_BFS;
                expanded_list.emplace_back(idx);
                BfsExpand(open_list, idx);
                if(vox->log_odds_ < 0.0){
                    vox->log_odds_ = max(vox->log_odds_, thr_min_);
                    vox->pts_.clear();
                    vox->PvFlags_ &= PV_RESET_FULL;
                    delete_occ_.emplace_back(idx);
                    new_free_.emplace_back(idx);
                }
                else{
                    occ_list.emplace_back(idx);
                }
            }
            else{ // occ pt inside unknown space, maintain occ list
                occ_list.emplace_back(idx);
            }
        }
        blk->occ_idx_.clear();
        int c = 0;
        for(auto &v : blk->vox_){
            if(v.log_odds_ > 0){
                c++;
            }
        }

        
        /** try expand frontier **/
        for(auto &p : blk->fron_idx_){
            // if(p >= blk->vox_.size()){
            //     StopageDebug("IP4");
            // }
            vox = &blk->vox_[p];
            if(vox->PvFlags_ & PV_BFS) continue; // updated
            vox->PvFlags_ &= PV_RESET_FRONTIER;
            vox->PvFlags_ |= PV_PREFRONTIER;
            idx.second = p;
            pre_frontier.emplace_back(idx);

            /* get pt */
            pt = Id2LocalPos(blk->origin_, p);

            /* pt out update bbx or fc bbx */
            if(pt(0) > update_upbd_(0) || pt(1) > update_upbd_(1) || pt(2) > update_upbd_(2) || pt(0) < update_lowbd_(0)
                     || pt(1) < update_lowbd_(1) || pt(2) < update_lowbd_(2)){
                if(pt(0) > fc_upbd(0) || pt(1) > fc_upbd(1) || pt(2) > fc_upbd(2) || pt(0) < fc_lowbd(0)
                        || pt(1) < fc_lowbd(1) || pt(2) < fc_lowbd(2)){
                    frontier_out_fc.emplace_back(idx);
                }
                else{
                    frontier_update_edge.emplace_back(idx);
                }
                continue;
            }

            /* occ pt update */
            // if(RdImgFree(pt)){ // occ pt inside free space, expand
                vox->PvFlags_ |= PV_BFS;
                expanded_list.emplace_back(idx);
                BfsExpand(open_list, idx);
            // }
        }
        idx.first++;
        blk->fron_idx_.clear();
    }
    // ROS_WARN("InsertPts4");
    // vector<Eigen::Vector3d> exp_debug;
    // for(auto p : open_list){
    //     exp_debug.emplace_back(Id2LocalPos(PVBs_[p.first]->origin_, p.second));
    // }
    // DebugShow(exp_debug, false);
    // int bdub, vdub;
    // Eigen::Vector3d pdbug(11.8, 32.0, 0.62);
    // if(GetVox(bdub, vdub, pdbug)){
    //     cout<<"logodds"<<PVBs_[bdub]->vox_[vdub].log_odds_<<endl;
    // }
    // else {
    //     cout<<"pdbug:"<<pdbug.transpose()<<endl;
    //     cout<<"local_lowbd_:"<<local_lowbd_.transpose()<<endl;
    //     cout<<"local_upbd_:"<<local_upbd_.transpose()<<endl;
    //     cout<<"not in local:"<<endl;
    // }
    // if(RdImgFree(pdbug)){
    //     pair<uint16_t, uint16_t> idx;
    //     Eigen::Vector3d dp = sen_rot_inv_ * (pdbug - sen_tra_);
    //     if(Pos2ImgIdx(idx, dp)){
    //         float d = ray_depth_img_.depth_[idx.first][idx.second];
    //         float r = dp(0) * dp(0) + dp(1) * dp(1) + dp(2) * dp(2);
    //         // cout<<"r:"<<r<<endl;
    //         // cout<<"d:"<<d<<endl;
    //     }
    //     for(auto r : ray_depth_img_.depth_){
    //         for(auto d : r){
    //             cout<<"d:"<<d<<endl;

    //         }
    //     }
    //     StopageDebug("debug pt in rdimg");
    // }
    
    // GetVox(bdub, vdub, pdbug);
    // cout<<"lo:"<<PVBs_[bdub]->vox_[vdub].log_odds_<<endl;
    // cout<<"flag:"<<int(PVBs_[bdub]->vox_[vdub].PvFlags_)<<endl;
    // cout<<"bdub2:"<<bdub<<" vdub2:"<<vdub<<endl;
    // Eigen::Vector3d pdbug2(-24.4, -1.88, 12.9);
    // GetVox(bdub, vdub, pdbug2);
    // cout<<"lo2:"<<PVBs_[bdub]->vox_[vdub].log_odds_<<endl;
    // cout<<"flag2:"<<int(PVBs_[bdub]->vox_[vdub].PvFlags_)<<endl;
    // cout<<"bdub2:"<<bdub<<" vdub2:"<<vdub<<endl;
    // for(auto ep : open_list){
    //     if(ep.first == bdub && ep.second == vdub){
    //         ROS_WARN("Bingo");
    //     }
    // }
    // getchar();
    
    /*** BFS ***/
    while (!open_list.empty()){
        idx = open_list.back();
        expanded_list.emplace_back(idx);

        // if(idx.first >= PVBs_.size() || idx.second >= PVBs_[idx.first]->vox_.size()){
        //     StopageDebug("IP5");
        // }

        open_list.pop_back();
        pt = Id2LocalPos(PVBs_[idx.first]->origin_, idx.second);
        vox = &PVBs_[idx.first]->vox_[idx.second];

        if(pt(0) > update_upbd_(0) || pt(1) > update_upbd_(1) || pt(2) > update_upbd_(2) || pt(0) < update_lowbd_(0)
                    || pt(1) < update_lowbd_(1) || pt(2) < update_lowbd_(2)){
            if(vox->log_odds_ < free_thr_){ // voxels on the edge may cause frontier inside update bbx
                frontier_unknown.emplace_back(idx);
                // debug_unknown.emplace_back(pt);
            }
            continue;
        }
        if((vox->log_odds_ > free_thr_)){ // dont update free voxels or occ & not frontier
            // if(vox->PvFlags_ & PV_FRONTIER){
            //     BfsExpand(open_list, idx);
            // }
            // else continue;
            continue;
        }

        if(RdImgFree(pt)){
            // if((pt - sen_tra_).norm() > sensor_range_ * 1.1){
            //     pair<uint16_t, uint16_t> idx;
            //     Eigen::Vector3d dp = sen_rot_inv_ * (pt - sen_tra_);
            //     cout<<"pt:"<<pt.transpose()<<endl;
            //     if(Pos2ImgIdx(idx, dp)){
            //         float d = ray_depth_img_.depth_[idx.first][idx.second];
            //         if(ray_depth_img_.depth_[idx.first][idx.second] < -0.01){
            //             return false;
            //         }

            //         float r = dp(0) * dp(0) + dp(1) * dp(1) + dp(2) * dp(2);
            //         cout<<"r:"<<r<<endl;
            //         cout<<"d:"<<d<<endl;
            //     }
            //     StopageDebug("out pt");
            // }
            // debug_free.emplace_back(pt);

            vox->log_odds_ = thr_min_;
            new_free_.emplace_back(idx);
            PVBs_[idx.first]->PvbFlags_ &= PVB_RESET_EMPTY;
            BfsExpand(open_list, idx);
        }   
        else{
            // debug_unknown.emplace_back(pt);
            frontier_unknown.emplace_back(idx); // its neighbours are frontier
        }
    }
    // ROS_WARN("InsertPts5");

    /*** occ update ***/
    for(auto &pid : occ_list){
        PVBs_[pid.first]->occ_idx_.emplace_back(pid.second);
    }
    
    /*** frontier update ***/
    for(auto &foc : frontier_out_fc){
        // if(foc.first >= PVBs_.size() || foc.second >= PVBs_[foc.first]->vox_.size()){
        //     StopageDebug("IP6");
        // }

        PVBs_[foc.first]->fron_idx_.emplace_back(foc.second);
        PVBs_[foc.first]->vox_[foc.second].PvFlags_ |= PV_FRONTIER;
    }

    vector<pair<uint32_t, uint16_t>> neighbours;
    /* get frontiers near unknown voxels */
    for(auto &fu : frontier_unknown){
        neighbours.clear();
        BfsNeighbours(neighbours, fu);
        for(auto &n : neighbours){
            // if(n.first >= PVBs_.size() || n.second >= PVBs_[n.first]->vox_.size()){
            //     Eigen::Vector3d Pt;
            //     Pt = Id2LocalPos(PVBs_[fu.first]->origin_, fu.second);
            //     Eigen::Vector3i p;
            //     p(2) = fu.second / bs_x_(1);
            //     p(1) = (fu.second - p(2) * bs_x_(1)) / bs_x_(0);
            //     p(0) = fu.second % block_size_(0);
            //     cout<<"pi:"<<p.transpose()<<endl;
            //     pair<uint32_t, uint16_t> idx_n1, idx_n2;
            //     for(int dim = 0; dim < 3; dim++){
            //         idx_n1 = fu;
            //         idx_n2 = fu;
            //         if(p(dim) == 0){ // at block bottom edge
            //             idx_n1.first += six_cross_iter_idx_[dim*2].first;
            //             idx_n1.second += six_cross_iter_idx_[dim*2].second;
            //             idx_n2.first += six_iter_idx_[dim*2 + 1].first;
            //             idx_n2.second += six_iter_idx_[dim*2 + 1].second;
            //         }   
            //         else{
            //             if(p(dim) == block_size_(dim)){ // at block upper edge
            //                 idx_n1.first += six_iter_idx_[dim*2].first;
            //                 idx_n1.second += six_iter_idx_[dim*2].second;
            //                 idx_n2.first += six_cross_iter_idx_[dim*2 + 1].first;
            //                 idx_n2.second += six_cross_iter_idx_[dim*2 + 1].second; 
            //             }
            //             else{ // at block iner 
            //                 idx_n1.first += six_iter_idx_[dim*2].first;
            //                 idx_n1.second += six_iter_idx_[dim*2].second;
            //                 idx_n2.first += six_iter_idx_[dim*2 + 1].first;
            //                 idx_n2.second += six_iter_idx_[dim*2 + 1].second;
            //             }
            //         }
            //         cout<<"id1:"<<idx_n1.first<<" "<<idx_n1.second<<endl;
            //         cout<<"id2:"<<idx_n2.first<<" "<<idx_n2.second<<endl;
            //     }


            //     cout<<"n:"<<n.first<<"  "<<n.second<<endl;
            //     cout<<"fu:"<<fu.first<<"  "<<fu.second<<endl;
            //     cout<<"pt fu:"<<Pt.transpose()<<endl;
            //     cout<<"local_lowbd_:"<<local_lowbd_.transpose()<<endl;
            //     cout<<"local_upbd_:"<<local_upbd_.transpose()<<endl;
            //     StopageDebug("IP7");
            // }
            vox = &PVBs_[n.first]->vox_[n.second];
            if(vox->PvFlags_ & PV_FRONTIER) continue; // already been set
            if(vox->log_odds_ < 0 && vox->log_odds_ > free_thr_){
                vox->PvFlags_ |= PV_FRONTIER;
                // IsFrontier(n); //debug

                PVBs_[n.first]->fron_idx_.emplace_back(n.second);
                if(!vox->PvFlags_ & PV_PREFRONTIER){
                    new_frontier_.emplace_back(n);
                }
            }
        }
    }
    // ROS_WARN("InsertPts6");

    /* check frontier on update edges */
    bool find_unknown;
    for(auto &fue : frontier_update_edge){
        // if(fue.first >= PVBs_.size() || fue.second >= PVBs_[fue.first]->vox_.size()){
        //     StopageDebug("IP8");
        // }
        vox = &PVBs_[fue.first]->vox_[fue.second];
        if(vox->PvFlags_ & PV_FRONTIER) continue;// already been set
        neighbours.clear();
        find_unknown = false;
        BfsNeighbours(neighbours, fue);
        for(auto &n : neighbours){
            // if(n.first >= PVBs_.size() || n.second >= PVBs_[n.first]->vox_.size()){
            //     StopageDebug("IP9");
            // }
            if(PVBs_[n.first]->vox_[n.second].log_odds_ < 0 && PVBs_[n.first]->vox_[n.second].log_odds_ > free_thr_){
                vox->PvFlags_ |= PV_FRONTIER;
                // IsFrontier(fue); //debug

                PVBs_[fue.first]->fron_idx_.emplace_back(fue.second);
                find_unknown = true;
                break;
            }
        }
        if(!find_unknown) delete_frontier_.emplace_back(fue);
    }
    // ROS_WARN("InsertPts7");

    /* load deleted frontier */
    for(auto &pf : pre_frontier){
        // if(pf.first >= PVBs_.size() || pf.second >= PVBs_[pf.first]->vox_.size()){
        //     StopageDebug("IP10");
        // }
        if(!PVBs_[pf.first]->vox_[pf.second].PvFlags_ & PV_FRONTIER)
            delete_frontier_.emplace_back(pf);
    }

    /*** clear flags ***/
    for(auto &ep : expanded_list){
        // if(ep.first >= PVBs_.size() || ep.second >= PVBs_[ep.first]->vox_.size()){
        //     StopageDebug("IP11");
        // }
        PVBs_[ep.first]->vox_[ep.second].PvFlags_ &= PV_RESET_BFS_OCC_PREFRONTIER;
    }
    for(auto &b : PVBs_){
        b->PvbFlags_ &= PV_RESET_OCC;
    //     if(!PVBs_[idx.first]->PvbFlags_ & PVB_SHOW){
    //         PVBs_[idx.first]->PvbFlags_ |= PVB_SHOW;
    //         show_blocks_.emplace_back(idx.first);
    //     }
    }
    // ROS_WARN("InsertPts8");
    // cout<<"new_occ_:"<<new_occ_.size()<<endl;
    // cout<<"delete_occ_:"<<delete_occ_.size()<<endl;
    // cout<<"new_free_:"<<new_free_.size()<<endl;
    // cout<<"new_frontier_:"<<new_frontier_.size()<<endl;
    // cout<<"delete_frontier_:"<<delete_frontier_.size()<<endl;
    // cout<<"update_upbd_:"<<update_upbd_.transpose()<<endl;
    // cout<<"update_lowbd_:"<<update_lowbd_.transpose()<<endl;
    // DebugShow(debug_occ, debug_free, debug_free_cast, debug_unknown);

    // DebugShow(debug_occ_list, debug_delete_occ_list, debug_cam_occ_list);
    return true;
}

void BlockPointMap::ShowMapCallback(const ros::TimerEvent &e){
    visualization_msgs::MarkerArray mka;
    visualization_msgs::Marker mk_c, ml_p;
    mk_c.action = visualization_msgs::Marker::ADD;
    mk_c.pose.orientation.w = 1.0;
    mk_c.type = visualization_msgs::Marker::POINTS;
    mk_c.scale.x = resolution_;
    mk_c.scale.y = resolution_;
    mk_c.scale.z = resolution_;
    mk_c.color.a = 1.0;
    mk_c.header.frame_id = "world";
    mk_c.header.stamp = ros::Time::now();

    // ml_p.action = visualization_msgs::Marker::ADD;
    // ml_p.pose.orientation.w = 1.0;
    // ml_p.type = visualization_msgs::Marker::POINTS;
    // ml_p.scale.x = 0.05;
    // ml_p.scale.y = 0.05;
    // ml_p.scale.z = 0.05;
    // ml_p.color.a = 1.0;
    // ml_p.header.frame_id = "world";
    // ml_p.header.stamp = ros::Time::now();
    // mka.markers.emplace_back();
    Eigen::Vector3d Pt;
    geometry_msgs::Point pt;
    int i = 0;
    for(auto &b : PVBs_){
        /** occ voxels **/
        mka.markers.push_back(mk_c);
        mka.markers.back().id = b->id_*2;
        // for(uint16_t i = 0; i < b->vox_.size(); i++){
        //     if(b->vox_[i].log_odds_ <= 0) continue;
        //     Pt = Id2LocalPos(b->origin_, i);
        //     pt.x = Pt(0);
        //     pt.y = Pt(1);
        //     pt.z = Pt(2);
        //     mka.markers.back().points.push_back(pt);
        //     mka.markers.back().colors.push_back(Getcolor(Pt(2)));
        // }
        for(auto &p : b->occ_idx_){ 
            Pt = Id2LocalPos(b->origin_, p);
            pt.x = Pt(0);
            pt.y = Pt(1);
            pt.z = Pt(2);
            mka.markers.back().points.push_back(pt);
            mka.markers.back().colors.push_back(Getcolor(Pt(2)));
        }
        if(mka.markers.back().points.size() == 0){
            mka.markers.back().action = visualization_msgs::Marker::DELETE;
        } 

        /** frontier voxels **/
        mka.markers.push_back(mk_c);
        mka.markers.back().id = b->id_*2 + 1;
        mka.markers.back().color.a = 0.15;
        mka.markers.back().color.g = 1.0;
        // vector<pair<uint32_t, uint16_t>> neighbours;
        // for(auto &p : b->fron_idx_){
        //     Pt = Id2LocalPos(b->origin_, p);
        //     pt.x = Pt(0);
        //     pt.y = Pt(1);
        //     pt.z = Pt(2);
        //     mka.markers.back().points.push_back(pt);
            
        //     if(pt.x > update_lowbd_(0) && pt.x < update_upbd_(0) && pt.y > update_lowbd_(1) && pt.y < update_upbd_(1) &&
        //             pt.z > update_lowbd_(2) && pt.z < update_upbd_(2)){
        //         neighbours.clear();
        //         pair<uint32_t, uint16_t> ptx;
        //         ptx.first = i;
        //         ptx.second = p;
        //         BfsNeighbours(neighbours, ptx);
        //         bool find_u = false;
        //         for(auto n : neighbours){
        //             if(n.first >= PVBs_.size() || n.second >= PVBs_[n.first]->vox_.size()){
        //                 cout<<"n:"<<n.first<<" "<<n.second<<endl;
        //                 cout<<"ptx:"<<ptx.first<<" "<<ptx.second<<endl;
        //                 cout<<"Pt:"<<Pt.transpose()<<endl;
        //                 cout<<"update_upbd_:"<<update_upbd_.transpose()<<endl;
        //                 cout<<"update_lowbd_:"<<update_lowbd_.transpose()<<endl;
        //                 StopageDebug("out frontier");
        //             }
        //             if(PVBs_[n.first]->vox_[n.second].log_odds_ < free_thr_){
        //                 find_u = true;
        //                 break;
        //             }
        //         }
        //         if(!find_u){
        //             cout<<"update_upbd_:"<<update_upbd_.transpose()<<endl;
        //             cout<<"update_lowbd_:"<<update_lowbd_.transpose()<<endl;
        //             cout<<"Pt:"<<Pt.transpose()<<endl;
        //             for(auto n : neighbours){
        //                 cout<<"nei:"<<Id2LocalPos(PVBs_[n.first]->origin_, n.second).transpose()<<endl;
        //                 cout<<"logodds:"<<PVBs_[n.first]->vox_[n.second].log_odds_<<endl;
        //             }
        //             StopageDebug("invalid frontier");
        //         }
        //     }
        // }
        if(mka.markers.back().points.size() == 0){
            mka.markers.back().action = visualization_msgs::Marker::DELETE;
        }
        i++;
    }
    if(mka.markers.size() > 0) vox_pub_.publish(mka);
}

void BlockPointMap::DebugShow(){
    int i = 0;
    Eigen::Vector3d Pt;
    for(auto &b : PVBs_){
        vector<pair<uint32_t, uint16_t>> neighbours;
        for(auto &p : b->fron_idx_){
            Pt = Id2LocalPos(b->origin_, p);
            if(Pt(0) > update_lowbd_(0) && Pt(0) < update_upbd_(0) && Pt(1) > update_lowbd_(1) && Pt(1) < update_upbd_(1) &&
                    Pt(2) > update_lowbd_(2) && Pt(2) < update_upbd_(2)){
                neighbours.clear();
                pair<uint32_t, uint16_t> ptx;
                ptx.first = i;
                ptx.second = p;
                BfsNeighbours(neighbours, ptx);
                bool find_u = false;
                for(auto n : neighbours){
                    if(n.first >= PVBs_.size() || n.second >= PVBs_[n.first]->vox_.size()){
                        cout<<"n:"<<n.first<<" "<<n.second<<endl;
                        cout<<"ptx:"<<ptx.first<<" "<<ptx.second<<endl;
                        cout<<"Pt:"<<Pt.transpose()<<endl;
                        cout<<"update_upbd_:"<<update_upbd_.transpose()<<endl;
                        cout<<"update_lowbd_:"<<update_lowbd_.transpose()<<endl;
                        StopageDebug("out frontier");
                    }
                    if(PVBs_[n.first]->vox_[n.second].log_odds_ < free_thr_){
                        find_u = true;
                        break;
                    }
                }
                if(!find_u){
                    cout<<"update_upbd_:"<<update_upbd_.transpose()<<endl;
                    cout<<"update_lowbd_:"<<update_lowbd_.transpose()<<endl;
                    cout<<"Pt:"<<Pt.transpose()<<endl;
                    for(auto n : neighbours){
                        cout<<"nei:"<<Id2LocalPos(PVBs_[n.first]->origin_, n.second).transpose()<<endl;
                        cout<<"logodds:"<<PVBs_[n.first]->vox_[n.second].log_odds_<<endl;
                    }
                    StopageDebug("invalid frontier");
                }
            }
        }
    }
}

void BlockPointMap::DebugShow(vector<Eigen::Vector3d> &occ, vector<Eigen::Vector3d> &free, vector<Eigen::Vector3d> &free_cast, vector<Eigen::Vector3d> &unknown){
    visualization_msgs::Marker mk;
    mk.action = visualization_msgs::Marker::ADD;
    mk.pose.orientation.w = 1.0;
    mk.type = visualization_msgs::Marker::SPHERE_LIST;
    mk.scale.x = resolution_ * 0.15;
    mk.scale.y = resolution_ * 0.15;
    mk.scale.z = resolution_ * 0.15;
    mk.color.a = 0.5;
    mk.color.r = 1.0;
    mk.id = 1;
    mk.header.frame_id = "world";
    mk.header.stamp = ros::Time::now();

    std_msgs::ColorRGBA r;
    r.a = 1.0;
    r.r = 1.0;
    std_msgs::ColorRGBA g;
    g.a = 1.0;
    g.g = 1.0;
    std_msgs::ColorRGBA b;
    b.a = 1.0;
    b.b = 1.0;
    std_msgs::ColorRGBA rb;
    rb.a = 1.0;
    rb.r = 1.0;
    rb.b = 1.0;

    geometry_msgs::Point pt;
    for(auto p : occ){
        pt.x = p(0);
        pt.y = p(1);
        pt.z = p(2);
        mk.points.emplace_back(pt);
        mk.colors.emplace_back(r);
    }

    for(auto p : free){
        pt.x = p(0);
        pt.y = p(1);
        pt.z = p(2);
        mk.points.emplace_back(pt);
        mk.colors.emplace_back(g);
    }

    for(auto p : free_cast){
        pt.x = p(0);
        pt.y = p(1);
        pt.z = p(2);
        mk.points.emplace_back(pt);
        mk.colors.emplace_back(b);
    }

    for(auto p : unknown){
        pt.x = p(0);
        pt.y = p(1);
        pt.z = p(2);
        mk.points.emplace_back(pt);
        mk.colors.emplace_back(rb);
    }
    debug_pub_.publish(mk);
}

void BlockPointMap::DebugShow(vector<Eigen::Vector3d> &occ, vector<Eigen::Vector3d> &delete_occ, vector<Eigen::Vector3d> &cam_occ){
    visualization_msgs::Marker mk_o, ml_d;
    mk_o.action = visualization_msgs::Marker::ADD;
    mk_o.pose.orientation.w = 1.0;
    mk_o.type = visualization_msgs::Marker::SPHERE_LIST;
    mk_o.scale.x = resolution_ * 0.5;
    mk_o.scale.y = resolution_ * 0.5;
    mk_o.scale.z = resolution_ * 0.5;
    mk_o.color.a = 0.5;
    mk_o.color.r = 1.0;
    mk_o.id = 1;
    mk_o.header.frame_id = "world";
    mk_o.header.stamp = ros::Time::now();

    ml_d.action = visualization_msgs::Marker::ADD;
    ml_d.pose.orientation.w = 1.0;
    ml_d.type = visualization_msgs::Marker::SPHERE_LIST;
    ml_d.scale.x = resolution_ * 0.5;
    ml_d.scale.y = resolution_ * 0.5;
    ml_d.scale.z = resolution_ * 0.5;
    ml_d.color.a = 0.5;
    ml_d.color.g = 1.0;
    ml_d.id = 2;
    ml_d.header.frame_id = "world";
    ml_d.header.stamp = ros::Time::now();


    geometry_msgs::Point pt;
    for(auto &p : occ){
        pt.x = p(0);
        pt.y = p(1);
        pt.z = p(2);
        mk_o.points.emplace_back(pt);
    }
    // for(auto &p : cam_occ){
    //     pair<uint16_t, uint16_t> idx;
    //     if(Pos2ImgIdx(idx, p)){
    //         cout<<"idx:"<<idx.first<<"  "<<idx.second<<"  p:"<<p.transpose()<<endl;
    //     }
    //     else{
    //         cout<<"no cast IMG:"<<p.transpose()<<endl;
    //     }
    // }
    debug_pub_.publish(mk_o);
    ros::Duration(0.005).sleep();
    for(auto &p : delete_occ){
        pt.x = p(0);
        pt.y = p(1);
        pt.z = p(2);
        ml_d.points.emplace_back(pt);
        RdImgFreeDebug(p);
    }

    debug_pub_.publish(ml_d);
    if(delete_occ.size() == 1){
        pair<uint16_t, uint16_t> idx;
        Eigen::Vector3d dp = sen_rot_inv_ * (delete_occ.front() - sen_tra_);
        Pos2ImgIdx(idx, dp);
        cout<<"idx.f:"<<idx.first<<" idx.s:"<<idx.second<<endl;    
        cout<<"delete_occ:"<<delete_occ.front().transpose()<<" dp:"<<dp.transpose()<<endl;    
        mk_o.color.b = 1.0;
        mk_o.color.a = 1.0;
        mk_o.id = 10;
        mk_o.points.clear();
        
        for(int i = 0; i < cam_occ.size(); i++){
            Eigen::Vector3d p = cam_occ[i];
            pair<uint16_t, uint16_t> idx_c;
            if(Pos2ImgIdx(idx_c, p)){

                if(idx_c.first == idx.first && idx_c.second == idx.second){
                    pt.x = occ[i](0);
                    pt.y = occ[i](1);
                    pt.z = occ[i](2);
                    mk_o.points.emplace_back(pt);
                    float r = p(0) * p(0) + p(1) * p(1) + p(2) * p(2);
                    cout<<"r:"<<sqrt(r)<<"   occ p:"<<p.transpose()<<endl;                    
                }
            }
        }
        debug_pub_.publish(mk_o);
        StopageDebug("1 size");
    }
}

void BlockPointMap::DebugShow(vector<Eigen::Vector3d> &read_blk, bool blk){
    if(read_blk.size() == 0) return;
    visualization_msgs::Marker mk_o;
    mk_o.action = visualization_msgs::Marker::ADD;
    mk_o.pose.orientation.w = 1.0;
    if(blk){
        mk_o.type = visualization_msgs::Marker::CUBE_LIST;
        mk_o.scale.x = blockscale_(0);
        mk_o.scale.y = blockscale_(1);
        mk_o.scale.z = blockscale_(2);
        mk_o.color.a = 0.5;
        mk_o.color.g = 1.0;
    }
    else{
        mk_o.type = visualization_msgs::Marker::SPHERE_LIST;
        mk_o.scale.x = resolution_ * 0.5;
        mk_o.scale.y = resolution_ * 0.5;
        mk_o.scale.z = resolution_ * 0.5;
        mk_o.color.a = 1.0;
        mk_o.color.r = 1.0;
    }

    mk_o.id = 1;
    mk_o.header.frame_id = "world";
    mk_o.header.stamp = ros::Time::now();

    geometry_msgs::Point pt;
    for(auto &b : read_blk){
        pt.x = b(0);
        pt.y = b(1);
        pt.z = b(2);
        mk_o.points.emplace_back(pt);
    }
    debug_pub_.publish(mk_o);
}

void BlockPointMap::StatisticV(const ros::TimerEvent &e){

}

