#ifndef BLOCK_POINT_MAP_H_
#define BLOCK_POINT_MAP_H_
#define sing_ang_ 1.539 // PI * 0.49

#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Dense>
#include <vector>
#include <iostream>
#include <fstream>
#include <iomanip>
#include <ros/ros.h>
#include <list>
#include <memory>
#include <thread>
#include <mutex>
#include <math.h>
#include <tr1/unordered_map>
#include <std_msgs/Float32.h>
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
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include <PbMap/point_block_struct.h>

using namespace std;
using namespace PointBlockStruct;

class BlockPointMap{
public:
    BlockPointMap() {};
    ~BlockPointMap() {};

    void Init(ros::NodeHandle &nh, ros::NodeHandle &nh_private);

    /**
     * @brief update map
     * 
     * @param pcl lidar pts
     * @return true 
     * @return false sensor pose not in update bbx
     */
    bool InsertPts(const sensor_msgs::PointCloud2ConstPtr &pcl);

    void SetPose(const geometry_msgs::Pose &pose);

    /**
     * @brief reset the block ptr, save blocks outside local area, read or init new blocks 
     * 
     * @param p opom position
     */
    void ResetLocalMap(const Eigen::Vector3d &p);
    
    /**
     * @brief Get the Vox State: unknown/occupied/free
     * 
     * @param id 
     * @return VoxelState 
     */
    inline VoxelState GetVoxState(const int &id);

    /**
     * @brief Get the Vox State: unknown/occupied/free
     * 
     * @param id 
     * @return VoxelState 
     */
    inline VoxelState GetVoxState(const Eigen::Vector3i &id);

    /**
     * @brief Get the Vox State: unknown/occupied/free
     * 
     * @param id 
     * @return VoxelState 
     */
    inline VoxelState GetVoxState(const Eigen::Vector3d &id);

    /**
     * @brief check if the point is free in current Ray depth Image
     * 
     * @param p          check pos
     * @return true      free
     * @return false     occ
     */
    inline bool RdImgFree(const Eigen::Vector3d &p);

    /**
     * @brief check if the voxel is free in current Ray depth Image
     * 
     * @param bid       local block id
     * @param vid       voxel id
     * @return true 
     * @return false 
     */
    inline bool RdImgFree(const uint32_t &bid, const uint32_t &vid);
    inline bool RdImgFreeDebug(const Eigen::Vector3d &p);

    // void LoadRayImage();


    void Inflate();
    inline int PostoId(const Eigen::Vector3d &pos);//dont check in side map, carefully use

    vector<pair<uint32_t, uint16_t>> new_occ_, delete_occ_, new_free_, new_frontier_, delete_frontier_;
    float sensor_range_, sensor_range_2_;
    Eigen::Vector3d local_origin_, local_upbd_, local_lowbd_, local_scale_;
    Eigen::Vector3i local_block_num_, local_origin_idx_, local_up_idx_; // block idx
private:

    /* Timer */ 
    void ShowMapCallback(const ros::TimerEvent &e);
    void StatisticV(const ros::TimerEvent &e);

    /* read write */ 
    bool SaveData(const uint32_t &bid, shared_ptr<PV_Block> &GB);
    bool ReadData(const uint32_t &bid, shared_ptr<PV_Block> &GB);
    inline uint8_t EncodeVoxel(const uint8_t *c);
    inline void DecodeVoxel(const uint8_t &d, uint8_t *c);

    inline uint64_t LocalId2GlobalId(const int &lid, const shared_ptr<PV_Block> &GB);

    inline Eigen::Vector3i Id2BlockIdx3(const int &id);
    inline Eigen::Vector3i Id2BlockIdx3(const uint32_t &id);
    // inline bool GetVox(int &block_id, int &vox_id, const Eigen::Vector3i &pos);   //return true: inside map; false: outside map
    inline bool GetVox(int &block_id, int &vox_id, const Eigen::Vector3d &pos);
    inline bool CastPointInUpdate(pair<uint32_t, uint16_t> &idx, const Eigen::Vector3d &pos, // cast point in sensor range and update bbx
                                    const Eigen::Vector3d &updiff, const Eigen::Vector3d &lowdiff);

    // inline float GetVoxOdds(const Eigen::Vector3d &pos);//check if pos is in the block, dont check if pos is in the block
    // inline float GetVoxOdds(const int &id);//don't check, carefully use
    // inline float GetVoxOdds(const Eigen::Vector3d &pos, const shared_ptr<PV_Block> &GB);//don't check
    inline int IsFrontier(const pair<uint32_t, uint16_t> idx); // 0: not in update range; 1: frontier, 2: not frontier

    inline bool GetBlock3Id(const Eigen::Vector3d &pos, Eigen::Vector3i &blkid);//check
    inline int GetBlockId(const Eigen::Vector3d &pos);//check
    inline int GetBlockId(const Eigen::Vector3i &pos);//check, pos: block id/carefully use 
    inline int GetLocalBlockId(const Eigen::Vector3i &pos);//check, pos: global block id 
    inline int GetLocalBlockId(const Eigen::Vector3d &pos);//check, pos: global block id 
    
    inline uint16_t GetVoxId(const Eigen::Vector3d &pos, const shared_ptr<PV_Block> &GB);//don't check, pos of world
    inline uint16_t GetVoxId(const Eigen::Vector3i &pos, const shared_ptr<PV_Block> &GB);//don't check, pos of world
    // inline Eigen::Vector3d Id2LocalPos(const shared_ptr<PV_Block> &GB, const int &id);
    inline Eigen::Vector3d Id2LocalPos(const Eigen::Vector3i &PVB_or, const uint16_t &vid);
    inline Eigen::Vector3d Id2LocalPos(const Eigen::Vector3i &PVB_or, const uint32_t &vid);


    inline bool InsideMap(const Eigen::Vector3i &pos);//
    inline bool InsideMap(const Eigen::Vector3d &pos);//
    inline void BfsExpand(vector<pair<uint32_t, uint16_t>> &open_list, const pair<uint32_t, uint16_t> &idx);//
    inline void BfsNeighbours(vector<pair<uint32_t, uint16_t>> &open_list, const pair<uint32_t, uint16_t> &idx);//


    inline Eigen::Vector3d IdtoPos(const int &id);//
    inline Eigen::Vector3i PostoId3(const Eigen::Vector3d &pos);

    inline void InitRdImg(RdImg &img, const uint16_t &h_size, const uint16_t &v_size);
    inline void ResetRdImg(RdImg &img);
    inline bool LoadRdImgPt(RdImg &img, const Eigen::Vector3d &p);
    inline bool Pos2ImgIdx(pair<uint16_t, uint16_t> &idx, const Eigen::Vector3d &p);
    inline void StopageDebug(string c);

    inline std_msgs::ColorRGBA Getcolor(const double &z);

    /* debug */
    void DebugShow();
    void DebugShow(vector<Eigen::Vector3d> &occ, vector<Eigen::Vector3d> &delete_occ, vector<Eigen::Vector3d> &cam_occ);
    void DebugShow(vector<Eigen::Vector3d> &occ, vector<Eigen::Vector3d> &free, vector<Eigen::Vector3d> &free_cast, vector<Eigen::Vector3d> &unknown);
    void DebugShow(vector<Eigen::Vector3d> &read_blk, bool blk = true);

    ros::NodeHandle nh_, nh_private_;
    ros::Publisher vox_pub_, pts_pub_, debug_pub_, stat_pub_;
    ros::Timer vis_timer_, stat_timer_;


    /* sensor param */

    // p = s_r * (p' - s_t)
    Eigen::Quaterniond sen_odom_rot_; // cam 2 world
    Eigen::Matrix3d sen_rot_; // cam 2 world
    Eigen::Matrix3d sen_rot_inv_; // world 2 cam 
    Eigen::Vector3d sen_tra_;

    string voxel_path_;
    Eigen::Vector3d origin_, blockscale_, bs_inv_, map_upbd_, map_lowbd_;
    Eigen::Vector3d update_upbd_, update_lowbd_, bline_margin_;
    Eigen::Vector3i block_size_, bs_x_, voxel_num_, block_num_; 
    

    double inflate_r_scale_;
    int inflate_r_size_;
    vector<Eigen::Vector3i> inflate_vec_;

    /* map updating params */

    // double pro_hit_;             //log(P(hit|occupied)/P(hit|free))
    float pro_miss_;           //log(P(miss|occupied)/P(miss|free))
    float thr_max_, thr_min_, thr_occ_, free_thr_; //thr_min: min thresh of free, free_thr: for check unknown

    double resolution_, res_inv_; // voxel resolution
    bool world_frame_pts_;
    uint8_t pts_num_; // n pts per voxel
    vector<Eigen::Vector3i> six_connect_vec_;
    vector<pair<int, int>> six_cross_iter_idx_;
    vector<pair<int, int>> six_iter_idx_; 
    

    string map_path_;
    bool have_pose_;
    geometry_msgs::Pose pose_;

    /* points lidar image */
    RdImg ray_depth_img_;
    double dtheta_, dtheta_inv_, dpsi_, dpsi_inv_;

    /* map data & io*/
    vector<shared_ptr<PV_Block>> PVBs_;
    thread pts_io_thread_;
    tr1::unordered_map<uint32_t, shared_ptr<PV_Block>> pts_save_dict_; // for read write points
    mutex pts_io_mutex_, vox_io_mutex_;
    uint8_t thread_num_;

    /* visualization */
    vector<std_msgs::ColorRGBA> color_list_;
    double colorhsize_;
    double show_freq_;
    bool show_vox_, show_pts_;
    vector<uint32_t> show_blocks_;


    /* statistic */
    bool stat_;
    uint64_t stat_n_;
    Eigen::Vector3d stat_upbd_, stat_lowbd_;

};

// inline VoxelState BlockPointMap::GetVoxState(const int &id){
//     Eigen::Vector3d pos = IdtoPos(id);
    
//     int blockid = GetBlockId(pos);
//     if(blockid == -1) {
//         return VoxelState::out;
//     }
//     else{
//         float odds = GBS_[blockid]->odds_log_[GetVoxId(pos, GBS_[blockid])];
//         if(odds > 0) return VoxelState::occupied;
//         else if(odds < 0 && odds >= thr_min_) return VoxelState::free;
//         else return VoxelState::unknown;
//     } 
// }

// inline VoxelState BlockPointMap::GetVoxState(const Eigen::Vector3i &id){
//     int voxid = id(0) + id(1) * voxel_num_(0) + id(2) * voxel_num_(0) * voxel_num_(1);
//     return GetVoxState(voxid);
// }

// inline VoxelState BlockPointMap::GetVoxState(const Eigen::Vector3d &pos){
//     int blockid = GetBlockId(pos);
//     if(blockid != -1){
//         shared_ptr<Grid_Block> GB_ptr = GBS_[blockid];
//         if(GB_ptr->state_ == MIXED){
//             float odds = GBS_[blockid]->odds_log_[GetVoxId(pos, GBS_[blockid])];
//             // cout<<odds<<"  "<<thr_min_<<endl;
//             if(odds > 0) return VoxelState::occupied;
//             else if(odds < 0 && odds > thr_min_ - 1e-3) return VoxelState::free;
//             else return VoxelState::unknown;
//         }
//         else if(GBS_[blockid]->state_ == GBSTATE::FREE){
//             return VoxelState::free;
//         }
//         else if(GBS_[blockid]->state_ == GBSTATE::OCCUPIED){
//             return VoxelState::occupied;
//         }
//         else{
//             return VoxelState::unknown;
//         }
//     }
//     else{
//         return VoxelState::out;
//     }
// }
inline bool BlockPointMap::RdImgFree(const uint32_t &bid, const uint32_t &vid){
    Eigen::Vector3i pi;
    pi(0) = vid % block_size_(0);
    pi(2) = vid / bs_x_(1);
    pi(1) = (vid - bs_x_(1) * pi(2)) / bs_x_(0);
    pi += PVBs_[bid]->origin_;
    Eigen::Vector3d p = origin_;
    p(0) += (pi(0) + 0.5) * resolution_;
    p(1) += (pi(1) + 0.5) * resolution_;
    p(2) += (pi(2) + 0.5) * resolution_;

    pair<uint16_t, uint16_t> idx;
    Eigen::Vector3d dp = sen_rot_inv_ * (p - sen_tra_);

    if(Pos2ImgIdx(idx, dp)){
        float d = ray_depth_img_.depth_[idx.first][idx.second];
        if(ray_depth_img_.depth_[idx.first][idx.second] < -0.01){
            return false;
        }

        float r = dp(0) * dp(0) + dp(1) * dp(1) + dp(2) * dp(2);
        if(r < d) return true;
        else return false;
    }
    return false;
}

inline bool BlockPointMap::RdImgFree(const Eigen::Vector3d &p){
    pair<uint16_t, uint16_t> idx;
    Eigen::Vector3d dp = sen_rot_inv_ * (p - sen_tra_);
    if(Pos2ImgIdx(idx, dp)){
        float d = ray_depth_img_.depth_[idx.first][idx.second];
        if(ray_depth_img_.depth_[idx.first][idx.second] < -0.01){
            return false;
        }

        float r = dp(0) * dp(0) + dp(1) * dp(1) + dp(2) * dp(2);
        if(r < d) return true;
        else return false;
    }
    return false;
}

inline bool BlockPointMap::RdImgFreeDebug(const Eigen::Vector3d &p){
    pair<uint16_t, uint16_t> idx;
    Eigen::Vector3d dp = sen_rot_inv_ * (p - sen_tra_);
    if(Pos2ImgIdx(idx, dp)){
        float d = ray_depth_img_.depth_[idx.first][idx.second];
        if(ray_depth_img_.depth_[idx.first][idx.second] < -0.01){
            return false;
        }

        float r = dp(0) * dp(0) + dp(1) * dp(1) + dp(2) * dp(2);
        cout<<"idx.first"<<idx.first<<" idx.second:"<<int(idx.second)<<endl;
        cout<<"p:"<<p.transpose()<<" dp:"<<dp.transpose()<<endl;
        cout<<"r:"<<sqrt(r)<<" d:"<<sqrt(d)<<endl;
        if(r < d) return true;
        else return false;
    }
    return false;
}

inline uint8_t BlockPointMap::EncodeVoxel(const uint8_t *c){
    uint8_t d = 0;
    for(int i = 0; i < 4; i++){
        d = d * 4 + c[i];
    }
    return d;
}

inline void BlockPointMap::DecodeVoxel(const uint8_t &d, uint8_t *c){
    uint8_t dd = d;
    for(int i = 0; i < 4; i++){
        c[3 - i] = dd % 4;
        dd = dd / 4;
    }
}

inline uint64_t BlockPointMap::LocalId2GlobalId(const int &lid, const shared_ptr<PV_Block> &GB){
    uint64_t x = lid % block_size_(0);
    uint64_t y = ((lid - x)/block_size_(0)) % block_size_(1);
    uint64_t z = ((lid - x) - y*block_size_(0))/block_size_(1)/block_size_(0);
    x += GB->origin_(0);
    y += GB->origin_(1);
    z += GB->origin_(2);
    return x + y * voxel_num_(0) + z * voxel_num_(0) * voxel_num_(1);
}

inline Eigen::Vector3i BlockPointMap::Id2BlockIdx3(const int &id){
    Eigen::Vector3i p;
    p(0) = id % block_num_(0);
    p(1) = ((id - p(0))/block_num_(0)) % block_num_(1);
    p(2) = ((id - p(0)) - p(1)*block_num_(0))/block_num_(1)/block_num_(0);
    return p;
}

inline Eigen::Vector3i BlockPointMap::Id2BlockIdx3(const uint32_t &id){
    Eigen::Vector3i p;
    p(0) = id % block_num_(0);
    p(1) = ((id - p(0))/block_num_(0)) % block_num_(1);
    p(2) = ((id - p(0)) - p(1)*block_num_(0))/block_num_(1)/block_num_(0);
    return p;
}

// inline bool BlockPointMap::GetVox(int &block_id, int &vox_id, const Eigen::Vector3i &pos){
//     Eigen::Vector3d pos3d = pos.cast<double>() * resolution_;
//     return GetVox(block_id, vox_id, pos3d);
// }

inline bool BlockPointMap::GetVox(int &block_id, int &vox_id, const Eigen::Vector3d &pos){
    block_id = GetLocalBlockId(pos);
    if(block_id >= 0){
        if(block_id>=PVBs_.size()){

            Eigen::Vector3d dpos = pos - local_origin_;
            Eigen::Vector3i posid;
            posid.x() = floor(dpos.x() * bs_inv_.x());
            posid.y() = floor(dpos.y() * bs_inv_.y());
            posid.z() = floor(dpos.z() * bs_inv_.z());
            cout<<posid.transpose()<<endl;
            cout<<posid(2)*local_block_num_(0)*local_block_num_(1) + posid(1)*local_block_num_(0) + posid(0)<<endl;
            cout<<"size:"<<PVBs_.size()<<endl;
            ROS_ERROR("error --");
            getchar();
        }
        shared_ptr<PV_Block> GB_ptr = PVBs_[block_id];
        vox_id = GetVoxId(pos, GB_ptr);
        return true;
    }
    else{
        return false;
    }

}

inline bool BlockPointMap::CastPointInUpdate(pair<uint32_t, uint16_t> &idx, const Eigen::Vector3d &pos,
                                                const Eigen::Vector3d &updiff, const Eigen::Vector3d &lowdiff){
    double amp_ = 1.0;
    bool iner_pt = true;
    Eigen::Vector3d dp = pos - sen_tra_;
    if(dp(0) * dp(0) + dp(1) * dp(1) + dp(2) * dp(2) > sensor_range_2_){
        iner_pt = false;
        dp = dp.normalized() * (sensor_range_ - 5e-3);
    }
    for(uint8_t dim = 0; dim < 3; dim++){
        if(dp(dim) > updiff(dim)){
            amp_ = min(updiff(dim) / dp(dim), amp_);
            iner_pt = false;
            continue;
        }
        if(dp(dim) < lowdiff(dim)){
            amp_ = min(lowdiff(dim) / dp(dim), amp_);
            iner_pt = false;
        }
    }
    if(!iner_pt) {
        // cout<<"dp0:"<<dp.transpose()<<endl;
        dp = dp * amp_;
        // cout<<"dp1:"<<dp.transpose()<<endl;

        Eigen::Vector3d dpos = dp + sen_tra_ - local_origin_;
        Eigen::Vector3i posid;
        posid.x() = floor(dpos.x() * bs_inv_.x());
        posid.y() = floor(dpos.y() * bs_inv_.y());
        posid.z() = floor(dpos.z() * bs_inv_.z());
        idx.first = posid(2)*local_block_num_(0)*local_block_num_(1) + posid(1)*local_block_num_(0) + posid(0);
        shared_ptr<PV_Block> GB_ptr = PVBs_[idx.first];
        dpos += local_origin_;
        idx.second = GetVoxId(dpos, GB_ptr);
        // cout<<"idx::"<<idx.first<<"  "<<idx.second<<endl;
        // cout<<"dpos:"<<dpos.transpose()<<endl;
        // cout<<"posid:"<<posid.transpose()<<endl;
        // cout<<"update_upbd_:"<<update_upbd_.transpose()<<"  update_lowbd_:"<<update_lowbd_.transpose()<<endl;
    }
    else{
        Eigen::Vector3d dpos = pos - local_origin_;
        Eigen::Vector3i posid;
        posid.x() = floor(dpos.x() * bs_inv_.x());
        posid.y() = floor(dpos.y() * bs_inv_.y());
        posid.z() = floor(dpos.z() * bs_inv_.z());
        idx.first = posid(2)*local_block_num_(0)*local_block_num_(1) + posid(1)*local_block_num_(0) + posid(0);
        shared_ptr<PV_Block> GB_ptr = PVBs_[idx.first];
        idx.second = GetVoxId(pos, GB_ptr);
    }
    return iner_pt;
}

inline int BlockPointMap::IsFrontier(const pair<uint32_t, uint16_t> idx) // 0: not in update range; 1: frontier, 2: not frontier
{
    Eigen::Vector3d Pt = Id2LocalPos(PVBs_[idx.first]->origin_, idx.second);
    if(Pt(0) > update_upbd_(0) || Pt(0) < update_lowbd_(0) || Pt(1) > update_upbd_(1) || Pt(1) < update_lowbd_(1) 
            || Pt(2) > update_upbd_(2) || Pt(2) < update_lowbd_(2)){
        return 0;
    }
    vector<pair<uint32_t, uint16_t>> neighbours;
    BfsNeighbours(neighbours, idx);
    bool find_u = false;
    for(auto n : neighbours){
        if(n.first >= PVBs_.size() || n.second >= PVBs_[n.first]->vox_.size()){
            cout<<"n:"<<n.first<<" "<<n.second<<endl;
            cout<<"idx:"<<idx.first<<" "<<idx.second<<endl;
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
        return 2;    
    }
    return 1;    
}

inline bool BlockPointMap::GetBlock3Id(const Eigen::Vector3d &pos, Eigen::Vector3i &blkid){//check
    // Eigen::Vector3i pos3;

    // cout<<"pos:"<<pos.transpose()<<endl;
    if(InsideMap(pos)){
        Eigen::Vector3d dpos = pos - origin_;
        blkid.x() = floor(dpos.x() * bs_inv_.x());
        blkid.y() = floor(dpos.y() * bs_inv_.y());
        blkid.z() = floor(dpos.z() * bs_inv_.z());
        return true;
    }
    else{
        return false;
    }
}

inline int BlockPointMap::GetBlockId(const Eigen::Vector3d &pos){//check
    if(InsideMap(pos)){
        Eigen::Vector3d dpos = pos - origin_;
        Eigen::Vector3i posid;
        posid.x() = floor(dpos.x() * bs_inv_.x());
        posid.y() = floor(dpos.y() * bs_inv_.y());
        posid.z() = floor(dpos.z() * bs_inv_.z());
        return posid(2)*block_num_(0)*block_num_(1) + posid(1)*block_num_(0) + posid(0);
    }
    else{
        return -1;
    }
}

inline int BlockPointMap::GetBlockId(const Eigen::Vector3i &pos){//check, pos: block id/carefully use 
    if(pos(0) < 0 || pos(1) < 0 || pos(2) < 0 ||
        pos(0) >=  block_num_(0) || pos(1) >= block_num_(1) || pos(2) >= block_num_(2)){
            return -1;
        }
    else{
        return pos(2)*block_num_(0)*block_num_(1) + pos(1)*block_num_(0) + pos(0);
    }
}

inline int BlockPointMap::GetLocalBlockId(const Eigen::Vector3i &pos){
    // if(!InsideMap(pos)) return -1;
    for(int dim = 0; dim < 3; dim++){
        if(pos(dim) < local_origin_idx_(dim) || pos(dim) > local_up_idx_(dim)){
            return -2;
        }
    }
    int id;
    Eigen::Vector3i p = pos - local_origin_idx_;
    return p(2)*local_block_num_(0)*local_block_num_(1) + p(1)*local_block_num_(0) + p(0);
}

inline int BlockPointMap::GetLocalBlockId(const Eigen::Vector3d &pos){
    for(int dim = 0; dim < 3; dim++){
        if(pos(dim) < local_lowbd_(dim) || pos(dim) > local_upbd_(dim)){
            return -2;
        }
    }
    int id, x, y, z;
    x = (pos(0) - local_origin_(0)) / blockscale_(0);
    y = (pos(1) - local_origin_(1)) / blockscale_(1);
    z = (pos(2) - local_origin_(2)) / blockscale_(2);
    // cout<<x<<"  y:"<<y<<" z:"<<z<<endl;

    return z*local_block_num_(0)*local_block_num_(1) + y*local_block_num_(0) + x;
}


inline uint16_t BlockPointMap::GetVoxId(const Eigen::Vector3d &pos, const shared_ptr<PV_Block> &GB){//don't check, pos of world
    Eigen::Vector3d dpos = pos - origin_ - GB->origin_.cast<double>()*resolution_;
    Eigen::Vector3i posid;
    posid.x() = floor(dpos(0) * res_inv_);
    posid.y() = floor(dpos(1) * res_inv_);
    posid.z() = floor(dpos(2) * res_inv_);

    return posid(2) * block_size_.x() * block_size_.y() + posid(1) * block_size_.x() + posid(0);
}

inline uint16_t BlockPointMap::GetVoxId(const Eigen::Vector3i &pos, const shared_ptr<PV_Block> &GB){//don't check, pos of world
    Eigen::Vector3i dpos = pos - GB->origin_;
    return dpos(2)*(block_size_.x())*(block_size_.y()) + dpos(1)*(block_size_.x()) + dpos(0);
}

inline Eigen::Vector3d BlockPointMap::Id2LocalPos(const Eigen::Vector3i &PVB_or, const uint16_t &vid){
    uint16_t xi, yi, zi;
    xi = vid % bs_x_(0);
    zi = vid / bs_x_(1);
    yi = (vid - bs_x_(1) * zi) / bs_x_(0);
    xi += PVB_or(0);
    yi += PVB_or(1);
    zi += PVB_or(2);
    Eigen::Vector3d pt((xi + 0.5) * resolution_ + origin_(0), (yi + 0.5) * resolution_ + origin_(1), (zi + 0.5) * resolution_ + origin_(2));
    return pt;
}

inline Eigen::Vector3d BlockPointMap::Id2LocalPos(const Eigen::Vector3i &PVB_or, const uint32_t &vid){
    uint16_t xi, yi, zi;
    xi = vid % block_size_(0);
    zi = vid / bs_x_(1);
    yi = (vid - bs_x_(1) * zi) / bs_x_(0);
    xi += PVB_or(0);
    yi += PVB_or(1);
    zi += PVB_or(2);
    Eigen::Vector3d pt((xi + 0.5) * resolution_ + origin_(0), (yi + 0.5) * resolution_ + origin_(1), (zi + 0.5) * resolution_ + origin_(2));
    return pt;
}

// inline Eigen::Vector3d BlockPointMap::Id2LocalPos(const shared_ptr<PV_Block> &GB, const int &id){
//     int x = id % block_size_(0);
//     int y = ((id - x)/block_size_(0)) % block_size_(1);
//     int z = ((id - x) - y*block_size_(0))/block_size_(1)/block_size_(0);
//     return Eigen::Vector3d((double(x)+0.5)*resolution_,(double(y)+0.5)*resolution_,(double(z)+0.5)*resolution_)+origin_ + GB->origin_.cast<double>() * resolution_;
// }

inline bool BlockPointMap::InsideMap(const Eigen::Vector3i &pos){
    // cout<<"dpos:"<<dpos.transpose()<<endl;
    if(pos(0) < 0 || pos(1) < 0 || pos(2) < 0 ||
        pos(0) >=  voxel_num_(0) || pos(1) >= voxel_num_(1) || pos(2) >= voxel_num_(2))
        return false;
    return true;
}

inline bool BlockPointMap::InsideMap(const Eigen::Vector3d &pos){
    if(pos(0) < map_lowbd_(0)|| pos(1) < map_lowbd_(1)|| pos(2) < map_lowbd_(2)||
        pos(0) >  map_upbd_(0) || pos(1) > map_upbd_(1) || pos(2) > map_upbd_(2) )
        return false;
    return true;
}

inline void BlockPointMap::BfsExpand(vector<pair<uint32_t, uint16_t>> &open_list, const pair<uint32_t, uint16_t> &idx){
    Eigen::Vector3i p;
    p(2) = idx.second / bs_x_(1);
    p(1) = (idx.second - p(2) * bs_x_(1)) / bs_x_(0);
    p(0) = idx.second % block_size_(0);
    PointVox *vox;

    pair<uint32_t, uint16_t> idx_n1, idx_n2;
    for(int dim = 0; dim < 3; dim++){
        idx_n1 = idx;
        idx_n2 = idx;
        if(p(dim) == 0){ // at block bottom edge
            idx_n1.first += six_cross_iter_idx_[dim*2].first;
            idx_n1.second += six_cross_iter_idx_[dim*2].second;
            idx_n2.first += six_iter_idx_[dim*2 + 1].first;
            idx_n2.second += six_iter_idx_[dim*2 + 1].second;
        }   
        else{
            if(p(dim) + 1 == block_size_(dim)){ // at block upper edge
                idx_n1.first += six_iter_idx_[dim*2].first;
                idx_n1.second += six_iter_idx_[dim*2].second;
                idx_n2.first += six_cross_iter_idx_[dim*2 + 1].first;
                idx_n2.second += six_cross_iter_idx_[dim*2 + 1].second; 
            }
            else{ // at block inner 
                idx_n1.first += six_iter_idx_[dim*2].first;
                idx_n1.second += six_iter_idx_[dim*2].second;
                idx_n2.first += six_iter_idx_[dim*2 + 1].first;
                idx_n2.second += six_iter_idx_[dim*2 + 1].second;
            }
        }

        // if(idx_n1.first >= PVBs_.size() || idx_n1.second >= PVBs_[idx_n1.first]->vox_.size()){
        //     cout<<"p:"<<p.transpose()<<endl;
        //     cout<<"dim:"<<dim<<endl;
        //     cout<<"idx:"<<idx.first<<"  "<<idx.second<<endl;
        //     for(auto cr : six_cross_iter_idx_){
        //         cout<<"cr:"<<cr.first<<"  "<<cr.second<<endl;
        //     }
        //     cout<<"idx_n1.first:"<<int(idx_n1.first)<<" PVBs_.size():"<<PVBs_.size()<<endl;
        //     cout<<"idx_n1.second:"<<int(idx_n1.second)<<" PVBs_[idx_n1.first]->vox_.size():"<<PVBs_[idx_n1.first]->vox_.size()<<endl;
        //     StopageDebug("idx_n1.first >= PVBs_.size() || idx_n1.second >= PVBs_[idx_n1.first]->vox_.size()");
        // }

        // if(idx_n1.first >= PVBs_.size() || idx_n1.second >= PVBs_[idx_n1.first]->vox_.size()){
        //     StopageDebug("BE1");
        // }
        vox = &PVBs_[idx_n1.first]->vox_[idx_n1.second];
        if(!(vox->PvFlags_ & PV_FRONTIER_BFS) && vox->log_odds_ < free_thr_){
            open_list.emplace_back(idx_n1);
            PVBs_[idx_n1.first]->vox_[idx_n1.second].PvFlags_ |= PV_BFS;
        }

        // if(idx_n2.first >= PVBs_.size() || idx_n2.second >= PVBs_[idx_n2.first]->vox_.size()){
        //     cout<<"p:"<<p.transpose()<<endl;
        //     cout<<"dim:"<<dim<<endl;
        //     for(auto cr : six_cross_iter_idx_){
        //         cout<<"cr:"<<cr.first<<"  "<<cr.second<<endl;
        //     }
        //     cout<<"idx_n2.first:"<<int(idx_n2.first)<<" PVBs_.size():"<<PVBs_.size()<<endl;
        //     cout<<"idx_n2.second:"<<int(idx_n2.second)<<" PVBs_[idx_n2.first]->vox_.size():"<<PVBs_[idx_n2.first]->vox_.size()<<endl;
        //     StopageDebug("idx_n2.first >= PVBs_.size() || idx_n2.second >= PVBs_[idx_n2.first]->vox_.size()");
        // }
        // if(idx_n2.first >= PVBs_.size() || idx_n2.second >= PVBs_[idx_n2.first]->vox_.size()){
        //     StopageDebug("BE2");
        // }
        vox = &PVBs_[idx_n2.first]->vox_[idx_n2.second];
        if(!(vox->PvFlags_ & PV_FRONTIER_BFS) && vox->log_odds_ < free_thr_){
            open_list.emplace_back(idx_n2);
            PVBs_[idx_n2.first]->vox_[idx_n2.second].PvFlags_ |= PV_BFS;
        }
    }
}

inline void BlockPointMap::BfsNeighbours(vector<pair<uint32_t, uint16_t>> &open_list, const pair<uint32_t, uint16_t> &idx){
    Eigen::Vector3i p;
    p(2) = idx.second / bs_x_(1);
    p(1) = (idx.second - p(2) * bs_x_(1)) / bs_x_(0);
    p(0) = idx.second % block_size_(0);

    pair<uint32_t, uint16_t> idx_n1, idx_n2;
    for(int dim = 0; dim < 3; dim++){
        idx_n1 = idx;
        idx_n2 = idx;
        if(p(dim) == 0){ // at block bottom edge
            idx_n1.first += six_cross_iter_idx_[dim*2].first;
            idx_n1.second += six_cross_iter_idx_[dim*2].second;
            idx_n2.first += six_iter_idx_[dim*2 + 1].first;
            idx_n2.second += six_iter_idx_[dim*2 + 1].second;
        }   
        else{
            if(p(dim) + 1 == block_size_(dim)){ // at block upper edge
                idx_n1.first += six_iter_idx_[dim*2].first;
                idx_n1.second += six_iter_idx_[dim*2].second;
                idx_n2.first += six_cross_iter_idx_[dim*2 + 1].first;
                idx_n2.second += six_cross_iter_idx_[dim*2 + 1].second; 
            }
            else{ // at block iner 
                idx_n1.first += six_iter_idx_[dim*2].first;
                idx_n1.second += six_iter_idx_[dim*2].second;
                idx_n2.first += six_iter_idx_[dim*2 + 1].first;
                idx_n2.second += six_iter_idx_[dim*2 + 1].second;
            }
        }
        open_list.emplace_back(idx_n1);
        open_list.emplace_back(idx_n2);
    }
}

inline Eigen::Vector3d BlockPointMap::IdtoPos(const int &id){
    int x = id % voxel_num_(0);
    int y = ((id - x)/voxel_num_(0)) % voxel_num_(1);
    int z = ((id - x) - y*voxel_num_(0))/voxel_num_(1)/voxel_num_(0);
    return Eigen::Vector3d((double(x)+0.5)*resolution_,(double(y)+0.5)*resolution_,(double(z)+0.5)*resolution_)+origin_;
}

inline int BlockPointMap::PostoId(const Eigen::Vector3d &pos){
    return floor((pos(2)-origin_(2))*res_inv_)*voxel_num_(0)*voxel_num_(1)+
        floor((pos(1)-origin_(1))*res_inv_)*voxel_num_(0)+floor((pos(0)-origin_(0))*res_inv_);
}

inline Eigen::Vector3i BlockPointMap::PostoId3(const Eigen::Vector3d &pos){
    return Eigen::Vector3i((int)floor((pos(0) - origin_(0))*res_inv_), (int)floor((pos(1) - origin_(1))*res_inv_),
         (int)floor((pos(2) - origin_(2))*res_inv_)); 
}

inline void BlockPointMap::InitRdImg(RdImg &img, const uint16_t &h_size, const uint16_t &v_size){
    img.depth_.resize(v_size);
    for(uint16_t i = 0; i < v_size; i++){
        img.depth_[i].resize(h_size, -1.0);
    }
}

inline void BlockPointMap::ResetRdImg(RdImg &img){
    for (auto &occ_idx : img.points_idx_){
        img.depth_[occ_idx.first][occ_idx.second] = -1.0;
    }
    img.points_idx_.clear();
}

inline bool BlockPointMap::LoadRdImgPt(RdImg &img, const Eigen::Vector3d &p){
    pair<uint16_t, uint16_t> idx;
    if(Pos2ImgIdx(idx, p)){
        float r = p(0) * p(0) + p(1) * p(1) + p(2) * p(2);
        // if(idx.first >= img.depth_.size()){
        //     cout<<"idx.first:"<<int(idx.first)<<endl;
        //     cout<<"img.depth_.size():"<<img.depth_.size()<<endl;
        //     double theta, psi;
        //     psi = atan2(p(2), sqrt(p(0) * p(0) + p(1) * p(1)));
        //     if(abs(psi) > sing_ang_) return false; // singular point
            
        //     psi += M_PI_2;
        //     theta = atan2(p(1), p(0)) + M_PI;
        //     cout<<"p:"<<p.transpose()<<endl;
        //     cout<<"theta:"<<theta<<endl;
        //     cout<<"psi:"<<psi<<endl;
            
        //     idx.first = dtheta_inv_ * theta;
        //     idx.second = dpsi_inv_ * psi;
  
        //     StopageDebug("LoadRdImgPt, idx.first >= img.depth_");
        // }
        // if(idx.second >= img.depth_[idx.first].size()){
        //     cout<<"idx.second:"<<int(idx.second)<<endl;
        //     cout<<"img.depth_.size():"<<img.depth_[idx.first].size()<<endl;
        //     StopageDebug("LoadRdImgPt, idx.second >= img.depth_[idx.first].size()");
        // }
        float d2 = img.depth_[idx.first][idx.second];
        if(d2 < -0.01){
            img.depth_[idx.first][idx.second] = min(r, sensor_range_2_);
            img.points_idx_.emplace_back(idx.first, idx.second);
        }
        else{
            img.depth_[idx.first][idx.second] = min(r, d2);
        }        
        return true;
    }
    return false;
}

inline bool BlockPointMap::Pos2ImgIdx(pair<uint16_t, uint16_t> &idx, const Eigen::Vector3d &p){
    double theta, psi;
    psi = atan2(p(2), sqrt(p(0) * p(0) + p(1) * p(1)));
    if(abs(psi) > sing_ang_) return false; // singular point
    
    psi += M_PI_2;
    theta = atan2(p(1), p(0)) + M_PI;
    
    idx.first = dpsi_inv_ * psi;
    idx.second = dtheta_inv_ * theta;
    return true;
}

inline std_msgs::ColorRGBA BlockPointMap::Getcolor(const double &z){
    std_msgs::ColorRGBA color;
    double difz = z - origin_(2);
    color.a = 1.0;
    if(difz > map_upbd_(2)){
        return color_list_.back();
    }
    else if(difz < origin_(2)){
        return color_list_.front();
    }
    else{
        
        int hieghtf = floor(difz / colorhsize_);
        int hieghtc = hieghtf + 1;
        double gain = (difz - colorhsize_*hieghtf)/colorhsize_;
        color.r = color_list_[hieghtf].r*(1.0-gain) + color_list_[hieghtc].r*gain;
        color.g = color_list_[hieghtf].g*(1.0-gain) + color_list_[hieghtc].g*gain;
        color.b = color_list_[hieghtf].b*(1.0-gain) + color_list_[hieghtc].b*gain;
    }
    return color;
}

inline void BlockPointMap::StopageDebug(string c){
    std::cout << "\033[0;31m "<<c<<" \033[0m" << std::endl;    
    // ros::shutdown();
    getchar();
}

#endif

//                 @@@@@
//                 ##**#%@@
//           @@@@%*-:::--+%
//         @@%#*%#-::::=:.+@%
//        @#=:..-#-.:::+++#@%
//       @#:...:.:#-...:*@@%
//     @%=........-#:++=+%@%
//    @%- . =:.....+*-...:#@%
//    @%: . =#......#: ... +@%
//    @%:   -:.....:#..... :%@
//      @*: ...... -* ..... =@%
//       @%=:... . -= ..... +@%
//        @@*==--::--:...  .%@%
//        @+=++++=======--=*@%
//       @#++++==========+@@
//      @#++++====-=======*%
//     %*+++===--===----===+%
//    #*++===--=*%%%#=-=====*@
//  *++==--+%@@%%%@%*--====#@
// #*====-=#@        @#=--===%@
// #*+=--+##          @@*=--=+#@
// #*+++=*#              @%+=+++%
// #*++=+#*                #++++*#
// #*++=+#                  #=+++#
// #*+++#                   %*=++*#
// #++=*%                   #%+=++#
                            