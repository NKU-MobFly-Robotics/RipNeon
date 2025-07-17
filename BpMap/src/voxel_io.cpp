#include <PbMap/point_block_struct.h>
#include <PbMap/point_block_map.h>

bool BlockPointMap::SaveData(const uint32_t &bid, shared_ptr<PV_Block> &GB){
    if(GB->PvbFlags_ & PVB_EMPTY) return false; // dont save empty GB

    if(!GB->PvbFlags_ & PVB_SHOW) {
        // show_blocks_.emplace_back(bid);
    }
    string p = map_path_ + "/" + to_string(bid);

    int voxel_num = block_size_(0) * block_size_(1) * block_size_(2);
    int data_size = ceil(voxel_num / 4);
    uint8_t data[data_size];
    uint8_t data_seg[4]; //00 : unknown; 01: free; 10: occ; 11: frontier;

    /* open file */
    std::ofstream outfile(p.c_str(), ios::binary);
    if(!outfile.is_open()){
        ROS_ERROR("open file failed");
        ros::shutdown();
        return false;
    }
    
    uint64_t idx;
    float lo;
    int cu = 0, co = 0, cf = 0, cff = 0;
    for(int i = 0, j = 0; i < data_size; i++){
        for(int k = 0; k < 4; k++){
            if(j >= voxel_num){
                data_seg[k] = 0;
            }
            else{

                lo = GB->vox_[j].log_odds_;

                if(lo >= 0) {
                    // idx = LocalId2GlobalId(j, GB);

                    data_seg[k] = 1;
                    // co++;
                    // changed_pts_.erase(idx);
                }
                else if(lo > free_thr_) {

                    // idx = LocalId2GlobalId(j, GB);
                    // changed_pts_.erase(idx);
                    if(GB->vox_[j].PvFlags_ & PV_FRONTIER){
                        // cff++;
                        data_seg[k] = 3;
                    }
                    else {
                        // cf++;
                        data_seg[k] = 2;
                    }
                }
                else {
                    // cu++;
                    data_seg[k] = 0;
                }
            }
            j++;
        }
        data[i] = EncodeVoxel(data_seg);
    }
    // for(auto d : data){
    //     cout<<int(d)<<endl;
    // }
    // cout<<"co:"<<co<<endl;
    // cout<<"cf:"<<cf<<endl;
    // cout<<"cff:"<<cff<<endl;
    // cout<<"cu:"<<cu<<endl;
    // StopageDebug("save");
    outfile.write(reinterpret_cast<char*>(&data), sizeof(uint8_t[data_size]));
    outfile.close();
    return true;
}

bool BlockPointMap::ReadData(const uint32_t &bid, shared_ptr<PV_Block> &GB){
    // mtx_.lock();
    GB = make_shared<PV_Block>();
    if(bid < 0){
        GB = NULL;
        // mtx_.unlock();
        return false;
    }

    float thr_max = thr_max_ - 1e-3;
    string p = map_path_ + "/" + to_string(bid);
    // mtx_.unlock();
    GB->origin_ = Id2BlockIdx3(bid).cwiseProduct(block_size_);

    int voxel_num = block_size_(0) * block_size_(1) * block_size_(2);
    float loggodds_init = thr_min_ - 100.0;
    GB->Reset(voxel_num, loggodds_init);
    GB->id_ = bid;
    int data_size = ceil(voxel_num / 4);
    uint8_t data[data_size];
    std::ifstream infile(p.c_str(), ios::binary);
    if(!infile.is_open()){ // not exist, use unknown 
        GB->PvbFlags_ |= PVB_EMPTY;
        // mtx_.unlock();
        return false;
    }
    infile.read(reinterpret_cast<char*>(&data), sizeof(uint8_t[data_size]));
    infile.close();

    // int u = 0, o = 0, f = 0;
    // GB->state_ = MIXED;
    uint64_t idx;
    uint8_t data_seg[4];
    for(int i = 0, j = 0; i < data_size; i++){
        DecodeVoxel(data[i], data_seg);
        for(int k = 0; k < 4; k++){
            if(j >= voxel_num){
                // do nothing
            }
            else{
                if(data_seg[k] == 0) {
                    // idx = LocalId2GlobalId(j, GB);
                    // changed_pts_.insert({idx, {1, 0}});
                    GB->vox_[j].log_odds_ = loggodds_init;
                    // o++;
                }
                else if(data_seg[k] == 1) {
                    // idx = LocalId2GlobalId(j, GB);
                    // changed_pts_.insert({idx, {0, 0}});
                    GB->vox_[j].log_odds_ = thr_max;
                    GB->occ_idx_.emplace_back(j);
                    // StopageDebug("load occ");
                    // GB->odds_log_[j] = thr_min;
                    // f++;
                }
                else if(data_seg[k] == 3) {
                    // idx = LocalId2GlobalId(j, GB);
                    GB->vox_[j].PvFlags_ |= PV_FRONTIER;
                    GB->vox_[j].log_odds_ = thr_min_;
                    GB->fron_idx_.emplace_back(j);
                }
                else {
                    // GB->odds_log_[j] = unk;
                    GB->vox_[j].log_odds_ = thr_min_;
                    // u++;
                }
            }
            j++;
        }
    }

    GB->PvbFlags_ |= PVB_SHOW;
    // show_blocks_.emplace_back(bid);
    // GB->show_ = true;
    // mtx_.lock();
    // cout<<"reload add change:"<<bid<<endl;
    // changed_blocks_.emplace_back(bid);
    // mtx_.unlock();
    return true;
}

// bool BlockMapLite::ReadDataRaw(const int &bid, shared_ptr<Grid_Block> &GB){
//     GB = make_shared<Grid_Block>();
//     if(bid < 0){
//         GB = NULL;
//         return false;
//     }
//     mtx_.lock();
//     GB->origin_ = Id2BlockIdx3(bid).cwiseProduct(block_size_);
//     double thr_max = thr_max_ *0.01, thr_min = thr_min_ * 0.01, unk = thr_min_ - 999.0;
//     string p = map_path_ + "/" + to_string(bid);
//     mtx_.unlock();

//     int voxel_num = block_size_(0) * block_size_(1) * block_size_(2);
//     GB->Reset(0, voxel_num);
//     int data_size = ceil(voxel_num / 5);
//     uint8_t data[voxel_num];
//     std::ifstream infile(p.c_str(), ios::binary);
//     if(!infile.is_open()){ // not exist, use unknown 
//         GB->state_ = UNKNOWN;
//         return false;
//     }
//     infile.read(reinterpret_cast<char*>(&data), sizeof(uint8_t[voxel_num / 5]));
//     infile.close();
//     GB->state_ = MIXED;
//     uint8_t data_seg[5];
//     for(int i = 0, j = 0; i < data_size; i++){
//         DecodeVoxel(data[i], data_seg);
//         for(int k = 0; k < 5; k++){
//             if(j >= voxel_num){
//                 // do nothing
//             }
//             else{
//                 if(data_seg[k] == 0) GB->odds_log_[j] = thr_max;
//                 else if(data_seg[k] == 1) GB->odds_log_[j] = thr_min;
//                 else GB->odds_log_[j] = unk;
//             }
//             j++;
//         }
//     }
//     return true;
// }