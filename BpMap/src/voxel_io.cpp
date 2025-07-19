#include <PbMap/point_block_struct.h>
#include <PbMap/point_block_map.h>

void BlockPointMap::SaveData(const uint32_t &bid, shared_ptr<PV_Block> &GB){
    if(GB->PvbFlags_ & PVB_EMPTY) return; // dont save empty GB

    if(!GB->PvbFlags_ & PVB_SHOW) {
        // nothing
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
        return;
    }
    
    float lo;
    for(int i = 0, j = 0; i < data_size; i++){
        for(int k = 0; k < 4; k++){
            if(j >= voxel_num){
                data_seg[k] = 0;
            }
            else{
                lo = GB->vox_[j].log_odds_;

                if(lo >= 0) {
                    data_seg[k] = 1;
                }
                else if(lo > free_thr_) {

                    if(GB->vox_[j].PvFlags_ & PV_FRONTIER){
                        data_seg[k] = 3;
                    }
                    else {
                        data_seg[k] = 2;
                    }
                }
                else {
                    data_seg[k] = 0;
                }
            }
            j++;
        }
        data[i] = EncodeVoxel(data_seg);
    }
    outfile.write(reinterpret_cast<char*>(&data), sizeof(uint8_t[data_size]));
    outfile.close();
    return;
}

void BlockPointMap::ReadData(const uint32_t &bid, shared_ptr<PV_Block> &GB){
    GB = make_shared<PV_Block>();
    if(bid < 0){
        GB = NULL;
        return;
    }

    float thr_max = thr_max_ - 1e-3f;
    string p = map_path_ + "/" + to_string(bid);
    GB->origin_ = Id2BlockIdx3(bid).cwiseProduct(block_size_);

    int voxel_num = block_size_(0) * block_size_(1) * block_size_(2);
    float loggodds_init = thr_min_ - 100.0f;
    GB->Reset(voxel_num, loggodds_init);
    GB->id_ = bid;
    int data_size = ceil(voxel_num / 4);
    uint8_t data[data_size];
    std::ifstream infile(p.c_str(), ios::binary);
    if(!infile.is_open()){ // not exist, use unknown 
        GB->PvbFlags_ |= PVB_EMPTY;
        return;
    }
    infile.read(reinterpret_cast<char*>(&data), sizeof(uint8_t[data_size]));
    infile.close();

    uint8_t data_seg[4];
    for(int i = 0, j = 0; i < data_size; i++){
        DecodeVoxel(data[i], data_seg);
        for(int k = 0; k < 4; k++){
            if(j >= voxel_num){
                // do nothing
            }
            else{
                if(data_seg[k] == 0) {
                    GB->vox_[j].log_odds_ = loggodds_init;
                }
                else if(data_seg[k] == 1) {
                    GB->vox_[j].log_odds_ = thr_max;
                    GB->occ_idx_.emplace_back(j);
                }
                else if(data_seg[k] == 3) {
                    GB->vox_[j].PvFlags_ |= PV_FRONTIER;
                    GB->vox_[j].log_odds_ = thr_min_;
                    GB->fron_idx_.emplace_back(j);
                }
                else {
                    GB->vox_[j].log_odds_ = thr_min_;
                }
            }
            j++;
        }
    }

    GB->PvbFlags_ |= PVB_SHOW;
    return;
}

void BlockPointMap::SaveDataThread(){
    
}

void BlockPointMap::ReadDataThread(){

}