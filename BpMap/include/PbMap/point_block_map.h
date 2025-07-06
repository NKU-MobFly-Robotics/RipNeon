#ifndef BLOCK_POINT_MAP_H_
#define BLOCK_POINT_MAP_H_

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

    void InsertPts(const sensor_msgs::PointCloud2ConstPtr &pcl);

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

    void LoadRayImage();


    void Inflate();
    inline int PostoId(const Eigen::Vector3d &pos);//dont check in side map, carefully use

    float sensor_range_;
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
    inline bool GetVox(int &block_id, int &vox_id, const Eigen::Vector3i &pos);   //return true: inside map; false: outside map
    inline bool GetVox(int &block_id, int &vox_id, const Eigen::Vector3d &pos);

    // inline float GetVoxOdds(const Eigen::Vector3d &pos);//check if pos is in the block, dont check if pos is in the block
    // inline float GetVoxOdds(const int &id);//don't check, carefully use
    // inline float GetVoxOdds(const Eigen::Vector3d &pos, const shared_ptr<PV_Block> &GB);//don't check

    inline bool GetBlock3Id(const Eigen::Vector3d &pos, Eigen::Vector3i &blkid);//check
    inline int GetBlockId(const Eigen::Vector3d &pos);//check
    inline int GetBlockId(const Eigen::Vector3i &pos);//check, pos: block id/carefully use 
    inline int GetLocalBlockId(const Eigen::Vector3i &pos);//check, pos: global block id 
    
    inline int GetVoxId(const Eigen::Vector3d &pos, const shared_ptr<PV_Block> &GB);//don't check, pos of world
    inline int GetVoxId(const Eigen::Vector3i &pos, const shared_ptr<PV_Block> &GB);//don't check, pos of world
    inline Eigen::Vector3d Id2LocalPos(const shared_ptr<PV_Block> &GB, const int &id);


    inline bool InsideMap(const Eigen::Vector3i &pos);//
    inline bool InsideMap(const Eigen::Vector3d &pos);//

    inline Eigen::Vector3d IdtoPos(const int &id);//
    inline Eigen::Vector3i PostoId3(const Eigen::Vector3d &pos);

    inline void InitRdImg(RdImg &img, const uint16_t &h_size, const uint16_t &v_size);
    inline void ResetRdImg(RdImg &img, const uint16_t &h_size, const uint16_t &v_size);

    inline std_msgs::ColorRGBA Getcolor(const double &z);


    ros::NodeHandle nh_, nh_private_;
    ros::Publisher vox_pub_, pts_pub_, debug_pub_, stat_pub_;
    ros::Timer vis_timer_, stat_timer_;


    /* sensor param */
    // p = s_r * (p' - s_t)
    Eigen::Matrix3d sen_rot_;
    Eigen::Vector3d sen_tra_;

    string voxel_path_;
    Eigen::Vector3d origin_, blockscale_, edgeblock_scale_, map_upbd_, map_lowbd_;
    Eigen::Vector3i block_size_, voxel_num_, block_num_; 

    /* map updating params */
    // double pro_hit_;             //log(P(hit|occupied)/P(hit|free))
    double pro_miss_;           //log(P(miss|occupied)/P(miss|free))
    double thr_max_, thr_min_, thr_occ_;

    double max_range_;
    double resolution_; // voxel resolution
    // uint8_t vp_num_; // max number of points in one voxel

    string map_path_;
    bool have_pose_;
    geometry_msgs::Pose pose_;

    /* points depth image */
    RdImg ray_depth_img_;
    

    /* map data */
    vector<shared_ptr<PV_Block>> PVBs_;
    thread pts_io_thread_;
    tr1::unordered_map<uint32_t, shared_ptr<PV_Block>> pts_save_dict_; // for read write points
    mutex pts_io_mutex_;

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

inline bool BlockPointMap::GetVox(int &block_id, int &vox_id, const Eigen::Vector3i &pos){
    Eigen::Vector3d pos3d = pos.cast<double>() * resolution_;
    return GetVox(block_id, vox_id, pos3d);
}

inline bool BlockPointMap::GetVox(int &block_id, int &vox_id, const Eigen::Vector3d &pos){
    block_id = GetBlockId(pos);
    if(block_id != -1){
        if(block_id>=PVBs_.size()){

            Eigen::Vector3d dpos = pos - origin_;
            Eigen::Vector3i posid;
            posid.x() = floor(dpos.x() / blockscale_.x());
            posid.y() = floor(dpos.y() / blockscale_.y());
            posid.z() = floor(dpos.z() / blockscale_.z());
            cout<<posid(2)*block_num_(0)*block_num_(1) + posid(1)*block_num_(0) + posid(0)<<endl;
            cout<<"size:"<<PVBs_.size()<<endl;
            ROS_ERROR("error");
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


inline bool BlockPointMap::GetBlock3Id(const Eigen::Vector3d &pos, Eigen::Vector3i &blkid){//check
    // Eigen::Vector3i pos3;

    // cout<<"pos:"<<pos.transpose()<<endl;
    if(InsideMap(pos)){
        Eigen::Vector3d dpos = pos - origin_;
        blkid.x() = floor(dpos.x() / blockscale_.x());
        blkid.y() = floor(dpos.y() / blockscale_.y());
        blkid.z() = floor(dpos.z() / blockscale_.z());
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
        posid.x() = floor(dpos.x() / blockscale_.x());
        posid.y() = floor(dpos.y() / blockscale_.y());
        posid.z() = floor(dpos.z() / blockscale_.z());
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

inline int BlockPointMap::GetVoxId(const Eigen::Vector3d &pos, const shared_ptr<PV_Block> &GB){//don't check, pos of world
    Eigen::Vector3d dpos = pos - origin_ - GB->origin_.cast<double>()*resolution_;
    Eigen::Vector3i posid;
    posid.x() = floor(dpos(0) / resolution_);
    posid.y() = floor(dpos(1) / resolution_);
    posid.z() = floor(dpos(2) / resolution_);

    return posid(2) * block_size_.x() * block_size_.y() + posid(1) * block_size_.x() + posid(0);
}

inline int BlockPointMap::GetVoxId(const Eigen::Vector3i &pos, const shared_ptr<PV_Block> &GB){//don't check, pos of world
    Eigen::Vector3i dpos = pos - GB->origin_;
    return dpos(2)*(block_size_.x())*(block_size_.y()) + dpos(1)*(block_size_.x()) + dpos(0);
}

inline Eigen::Vector3d BlockPointMap::Id2LocalPos(const shared_ptr<PV_Block> &GB, const int &id){
    int x = id % block_size_(0);
    int y = ((id - x)/block_size_(0)) % block_size_(1);
    int z = ((id - x) - y*block_size_(0))/block_size_(1)/block_size_(0);
    return Eigen::Vector3d((double(x)+0.5)*resolution_,(double(y)+0.5)*resolution_,(double(z)+0.5)*resolution_)+origin_ + GB->origin_.cast<double>() * resolution_;
}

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

inline Eigen::Vector3d BlockPointMap::IdtoPos(const int &id){
    int x = id % voxel_num_(0);
    int y = ((id - x)/voxel_num_(0)) % voxel_num_(1);
    int z = ((id - x) - y*voxel_num_(0))/voxel_num_(1)/voxel_num_(0);
    return Eigen::Vector3d((double(x)+0.5)*resolution_,(double(y)+0.5)*resolution_,(double(z)+0.5)*resolution_)+origin_;
}

inline int BlockPointMap::PostoId(const Eigen::Vector3d &pos){
    return floor((pos(2)-origin_(2))/resolution_)*voxel_num_(0)*voxel_num_(1)+
        floor((pos(1)-origin_(1))/resolution_)*voxel_num_(0)+floor((pos(0)-origin_(0))/resolution_);
}

inline Eigen::Vector3i BlockPointMap::PostoId3(const Eigen::Vector3d &pos){
    return Eigen::Vector3i((int)floor((pos(0) - origin_(0))/resolution_), (int)floor((pos(1) - origin_(1))/resolution_),
         (int)floor((pos(2) - origin_(2))/resolution_)); 
}

inline void BlockPointMap::InitRdImg(RdImg &img, const uint16_t &h_size, const uint16_t &v_size){
    img.depth_.resize(v_size);
    img.forntier_cheese_.resize(v_size);
    img.frontier_.resize(v_size);
    for(uint16_t i = 0; i < v_size; i++){
        img.depth_[i].resize(h_size, -1.0);
        img.forntier_cheese_[i].resize(h_size, {-1.0, -1.0});
        img.frontier_[i].resize(h_size, -1.0);
    }
}

inline void BlockPointMap::ResetRdImg(RdImg &img, const uint16_t &h_size, const uint16_t &v_size){
    for(uint16_t i = 0; i < v_size; i++){
        for(uint16_t j = 0; j < v_size; j++){
            img.depth_[i][j] = -1.0;
            img.forntier_cheese_[i][j] = {-1.0, -1.0};
            img.frontier_[i][j] = -1.0;
        }
    }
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
                            