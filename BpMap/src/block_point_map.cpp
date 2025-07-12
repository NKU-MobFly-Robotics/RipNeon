#include <PbMap/point_block_struct.h>
#include <PbMap/point_block_map.h>


void BlockPointMap::Init(ros::NodeHandle &nh, ros::NodeHandle &nh_private){
    nh_ = nh;
    nh_private_ = nh_private;
    std::string ns = ros::this_node::getName();
    
	Eigen::Vector3d robots_scale;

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
        max_range_, 20.5);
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

    map_upbd_ = origin_ + map_upbd_ - Eigen::Vector3d(1e-4, 1e-4, 1e-4);
    map_lowbd_ = origin_ + Eigen::Vector3d(1e-4, 1e-4, 1e-4);

    block_num_.x() = ceil(double(voxel_num_.x()) / block_size_.x());
    block_num_.y() = ceil(double(voxel_num_.y()) / block_size_.y());
    block_num_.z() = ceil(double(voxel_num_.z()) / block_size_.z());

    blockscale_.x() = resolution_*block_size_.x();
    blockscale_.y() = resolution_*block_size_.y();
    blockscale_.z() = resolution_*block_size_.z();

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
        if(inflate_r_size_ == 0){
            cout<<block_size_.transpose()<<endl;
            cout<<inflate_r_size_<<endl;
            ROS_ERROR("error: inflate_size = 0");
            ros::shutdown();
        }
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
    update_upbd_ = local_upbd_ - Eigen::Vector3d::Ones() * resolution_ * inflate_r_size_;
    update_lowbd_ = local_upbd_ + Eigen::Vector3d::Ones() * resolution_ * inflate_r_size_;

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
                PVBs_[idx]->PvbFlags_ |= PVB_EMPTY;
                PVBs_[idx]->Reset(block_size_(0) * block_size_(1) * block_size_(2));
                PVBs_[idx]->origin_ = Eigen::Vector3i(x * block_num_(0), y * block_num_(1), z * block_num_(2));
                PVBs_[idx]->id_ = GetBlockId(it);
            }
        }
    }

    cout<<"origin_:"<<origin_.transpose()<<endl;
    cout<<"block_num_:"<<block_num_.transpose()<<endl;

    thr_max_ = log(thr_max_ / (1 - thr_max_));
    thr_min_ = log(thr_min_ / (1 - thr_min_));
    pro_miss_ = log((1 - pro_miss_) / pro_miss_);

    have_pose_ = false;

	/**** points lidar image ****/
    nh_private_.param(ns + "/PointBlock/Dtheta", 
        dtheta_, 0.1);
    nh_private_.param(ns + "/PointBlock/Dpsi", 
        dpsi_, 0.1);
    dtheta_inv_ = 1.0 / dtheta_;
    dpsi_inv_ = 1.0 / dpsi_;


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
}

void BlockPointMap::SetPose(const geometry_msgs::Pose &pose){
    Eigen::Quaterniond q;
    q.x() = pose.orientation.x;
    q.y() = pose.orientation.y;
    q.z() = pose.orientation.z;
    q.w() = pose.orientation.w;
    q.normalize();
    sen_rot_ = q.toRotationMatrix();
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
        ROS_ERROR("error ResetLocalMap");
        ros::shutdown();
        return;
    }
    new_origin = new_origin_idx.cast<double>().cwiseProduct(blockscale_) + origin_;
    new_up_idx = new_origin_idx + local_block_num_ - Eigen::Vector3i::Ones();

    diff = new_origin_idx - local_origin_idx_;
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
        SaveData(id, PVBs_[lid]);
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
    update_upbd_ = local_upbd_ - Eigen::Vector3d::Ones() * resolution_ * inflate_r_size_;
    update_lowbd_ = local_upbd_ + Eigen::Vector3d::Ones() * resolution_ * inflate_r_size_;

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

    for(auto &bid: new_idxs){
        int lid = GetLocalBlockId(bid.second);
        ReadData(bid.first, PVBs_[lid]);
    }

    cout<<"read write cost t:"<<ros::WallTime::now().toSec() - t0<<endl;
}

bool BlockPointMap::InsertPts(const sensor_msgs::PointCloud2ConstPtr &pcl){
    ROS_WARN("InsertPts0");
    if(!have_pose_) return false;
    ROS_WARN("InsertPts1");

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
    ROS_WARN("InsertPts2");

    new_occ_.clear(), delete_occ_.clear(), new_free_.clear(), new_frontier_.clear(), delete_frontier_.clear();

    double free_lowbd = thr_min_ - 1e-3;

    vector<pair<uint32_t, uint16_t>> expanded_list; // <bid, vid>
    vector<pair<uint32_t, uint16_t>> open_list; // <bid, vid>
    vector<pair<uint32_t, uint16_t>> occ_list; // occupied pts, new + old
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
    pair<uint32_t, uint16_t> idx;
    Eigen::Vector3d pt_w, pt_c;
    PointVox *vox;
    for(pcl::PointCloud<pcl::PointXYZ>::const_iterator pcl_it = points->begin(); pcl_it != points->end(); pcl_it++){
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
        if(LoadRdImgPt(ray_depth_img_, pt_c)){ // load lidar point in Rd image
            if(CastPointInUpdate(idx, pt_w, up_diff, low_diff)){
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

                if(!vox->PvFlags_ & PV_OCC){
                    occ_list.emplace_back(idx);
                    expanded_list.emplace_back(idx);
                    BfsExpand(open_list, idx);
                    if(vox->log_odds_ < 0.0){
                        new_occ_.emplace_back(idx);
                    }
                    vox->log_odds_ = thr_max_;
                    vox->PvFlags_ |= PV_BFS_OCC;
                    PVBs_[idx.first]->PvbFlags_ |= PVB_EMPTY_OCC;
                }
                vox->pts_.emplace_back(pt_w);
            }
            else{
                vox = &PVBs_[idx.first]->vox_[idx.second];
                if(vox->PvFlags_ & PV_FRONTIER) continue;
                if(vox->PvFlags_ & PV_BFS) continue;

                vox->log_odds_ += pro_miss_;
                vox->PvFlags_ |= PV_BFS;
                expanded_list.emplace_back(idx);
                BfsExpand(open_list, idx);
                if(vox->log_odds_ - pro_miss_ > 0.0){ // occ 2 free
                    vox->log_odds_ = max(vox->log_odds_, thr_min_);
                    vox->pts_.clear();
                    vox->PvFlags_ &= PV_RESET_FULL;
                    new_free_.emplace_back(idx);
                    delete_occ_.emplace_back(idx);
                }
                else if(vox->log_odds_ < free_lowbd){ // uknown 2 free
                    PVBs_[idx.first]->PvbFlags_ |= PVB_EMPTY;
                    vox->log_odds_ = thr_min_;
                    new_free_.emplace_back(idx);
                }
            }
        }
    }

    /*** add bfs occ and frontier ***/
    double sr2 = sensor_range_ * sensor_range_;
    Eigen::Vector3d pt;
    Eigen::Vector3i pi;
    idx.first = 0;
    Eigen::Vector3d fc_upbd, fc_lowbd; // frontier check bbx
    fc_upbd = update_upbd_ + Eigen::Vector3d::Ones() * resolution_;
    fc_lowbd = update_lowbd_ - Eigen::Vector3d::Ones() * resolution_;
    for(auto &blk : PVBs_){
        if(!blk->PvbFlags_ & PVB_OCC){
            double r = 0.0;
            for(int dim = 0; dim < 3; dim++){
                r += pow(max(0.0, abs(sen_tra_(dim) - (blockscale_(dim) * 0.5 + blk->origin_(dim) * resolution_ - origin_(dim)))), 2);
            }
            if(r > sr2){
                idx.first++;
                continue;
            }
        }

        /** check occ pts **/
        for(auto &p : blk->occ_idx_){
            vox = &blk->vox_[p];

            if(vox->PvFlags_ & PV_BFS) continue; // updated
            idx.second = p;

            /* get pt */
            pt = Id2LocalPos(blk->origin_, p);

            /* pt out update bbx, directly up load occ and continue */
            if(pt(0) > update_upbd_(0) || pt(1) > update_upbd_(1) || pt(2) > update_upbd_(2) || pt(0) < update_lowbd_(0)
                     || pt(1) < update_lowbd_(1) || pt(2) < update_lowbd_(2)){
                occ_list.emplace_back(idx.first, p);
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
            }
            else{ // occ pt inside unknown space, maintain occ list
                occ_list.emplace_back(idx.first, p);
            }
        }
        blk->occ_idx_.clear();
         
        /** try expand frontier **/
        for(auto &p : blk->fron_idx_){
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
                    frontier_out_fc.emplace_back(idx.first, p);
                }
                else{
                    frontier_update_edge.emplace_back(idx.first, p);
                }
                continue;
            }

            /* occ pt update */
            if(RdImgFree(pt)){ // occ pt inside free space, expand
                vox->PvFlags_ |= PV_BFS;
                expanded_list.emplace_back(idx);
                BfsExpand(open_list, idx);
            }
        }
        blk->fron_idx_.clear();
        idx.first++;
    }
    
    /*** BFS ***/
    while (!open_list.empty()){
        idx = open_list.back();
        expanded_list.emplace_back(idx);

        open_list.pop_back();
        pt = Id2LocalPos(PVBs_[idx.first]->origin_, idx.second);
        vox = &PVBs_[idx.first]->vox_[idx.second];

        if(pt(0) > update_upbd_(0) || pt(1) > update_upbd_(1) || pt(2) > update_upbd_(2) || pt(0) < update_lowbd_(0)
                    || pt(1) < update_lowbd_(1) || pt(2) < update_lowbd_(2)){
            if(vox->log_odds_ < thr_min_){ // voxels on the edge may cause frontier inside update bbx
                frontier_unknown.emplace_back(idx);
            }
            continue;
        }
        if(vox->log_odds_ > thr_min_ - 1e-3){ // dont update free voxels or occ
            continue;
        }

        if(RdImgFree(pt)){
            vox->log_odds_ = thr_min_;
            new_free_.emplace_back(idx);
            PVBs_[idx.first]->PvbFlags_ |= PVB_EMPTY;
            BfsExpand(open_list, idx);
        }   
        else{
            frontier_unknown.emplace_back(idx); // its neighbours are frontier
        }
    }

    /*** occ update ***/
    for(auto &pid : occ_list){
        PVBs_[pid.first]->occ_idx_.emplace_back(pid.second);
    }
    
    /*** frontier update ***/
    for(auto &foc : frontier_out_fc){
        PVBs_[foc.first]->fron_idx_.emplace_back(foc.second);
        PVBs_[foc.first]->vox_[foc.second].PvFlags_ |= PV_FRONTIER;
    }

    vector<pair<uint32_t, uint16_t>> neighbours;
    /* get frontiers near unknown voxels */
    for(auto &fu : frontier_unknown){
        neighbours.clear();
        BfsNeighbours(neighbours, fu);
        for(auto &n : neighbours){
            vox = &PVBs_[n.first]->vox_[n.second];
            if(vox->PvFlags_ & PV_FRONTIER) continue; // already been set
            if(vox->log_odds_ < 0 && vox->log_odds_ > free_lowbd){
                vox->PvFlags_ |= PV_FRONTIER;
                PVBs_[n.first]->fron_idx_.emplace_back(n.second);
                if(!vox->PvFlags_ & PV_PREFRONTIER){
                    new_frontier_.emplace_back(n);
                }
            }
        }
    }

    /* check frontier on update edges */
    bool find_unknown;
    for(auto &fue : frontier_update_edge){
        vox = &PVBs_[fue.first]->vox_[fue.second];
        if(vox->PvFlags_ & PV_FRONTIER) continue;// already been set
        neighbours.clear();
        find_unknown = false;
        BfsNeighbours(neighbours, fue);
        for(auto &n : neighbours){
            if(PVBs_[n.first]->vox_[n.second].log_odds_ < 0 && PVBs_[n.first]->vox_[n.second].log_odds_ > free_lowbd){
                vox->PvFlags_ |= PV_FRONTIER;
                PVBs_[fue.first]->fron_idx_.emplace_back(fue.second);
                find_unknown = true;
                break;
            }
        }
        if(!find_unknown) delete_frontier_.emplace_back(fue);
    }

    /* load deleted frontier */
    for(auto &pf : pre_frontier){
        if(!PVBs_[pf.first]->vox_[pf.second].PvFlags_ & PV_FRONTIER)
            delete_frontier_.emplace_back(pf);
    }

    /*** clear flags ***/
    for(auto &ep : expanded_list){
        PVBs_[ep.first]->vox_[ep.second].PvFlags_ &= PV_RESET_BFS_OCC_PREFRONTIER;
    }
    for(auto &b : PVBs_){
        b->PvbFlags_ &= PV_RESET_OCC;
    //     if(!PVBs_[idx.first]->PvbFlags_ & PVB_SHOW){
    //         PVBs_[idx.first]->PvbFlags_ |= PVB_SHOW;
    //         show_blocks_.emplace_back(idx.first);
    //     }
    }
    ROS_WARN("InsertPts3");

    return true;
}

void BlockPointMap::ShowMapCallback(const ros::TimerEvent &e){
    visualization_msgs::MarkerArray mka;
    visualization_msgs::Marker mk_c, ml_p;
    mk_c.action = visualization_msgs::Marker::ADD;
    mk_c.pose.orientation.w = 1.0;
    mk_c.type = visualization_msgs::Marker::CUBE_LIST;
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
    for(auto &b : PVBs_){
        /** occ voxels **/
        mka.markers.push_back(mk_c);
        mka.markers.back().id = b->id_*2;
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
        mka.markers.back().color.a = 0.5;
        mka.markers.back().color.g = 1.0;
        for(auto &p : b->occ_idx_){
            Pt = Id2LocalPos(b->origin_, p);
            pt.x = Pt(0);
            pt.y = Pt(1);
            pt.z = Pt(2);
            mka.markers.back().points.push_back(pt);
        }
        if(mka.markers.back().points.size() == 0){
            mka.markers.back().action = visualization_msgs::Marker::DELETE;
        } 
    }
    if(mka.markers.size() > 0) vox_pub_.publish(mka);
}

void BlockPointMap::StatisticV(const ros::TimerEvent &e){

}

