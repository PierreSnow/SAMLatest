#ifndef LAWEMG_H
#define LAWEMG_H

#include "sam/sam.h"

class LawEMG {

public:
    LawEMG();
    ~LawEMG();
    void ComputeStates(std::vector<int32_t> emg_values, std::vector<int8_t> mask_open,std::vector<int8_t> mask_close, WristMode &wrist_mode_, ElbowMode &elbow_mode_, HandAction &hand_action_);
private:
    std::vector<int32_t> emgs_rms_;
    std::vector<int8_t> MaskOpen_  = {1, 1, 1, 0, 0, 0, 0, 0}; // channels 1,2,3
    std::vector<int8_t> MaskClose_ = {0, 0, 0, 0, 1, 1, 1, 0}; // channels 5,6,7

    // Wendelins privaten und strengst geheimen Funktionen
};
#endif
