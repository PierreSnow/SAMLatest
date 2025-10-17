#ifndef LAWEMG_H
#define LAWEMG_H

#include "sam/sam.h"

class LawEMG {

public:
    LawEMG();
    ~LawEMG();
    void ComputeStates(std::vector<int32_t> emgs_values, HandAction &hand_action_, WristMode &wrist_mode_, ElbowMode &elbow_mode_, LedStrip::color &led_color);
    
    // all setters designed such that they can be used to reset to default when invalid argument
    void setEmgMaskOpen(std::string mask_open) {
        if (mask_open.size() != 8) {
            std::cerr << "Expected exactly 8 digits (e.g. 11100000)\n";
            setEmgMaskOpen("11100000"); // recursive call to set default mask if not 8 digits
            return;
        }

        MaskOpen_.clear();
        for (char c : mask_open) {
            if (c == '0' || c == '1')
                MaskOpen_.push_back(static_cast<int8_t>(c - '0'));
            else {
                std::cerr << "Invalid character in mask (must be 0 or 1)\n";
                return;
            }
        }

        std::cout << "MaskOpen updated: ";
        for (auto v : MaskOpen_) std::cout << static_cast<int>(v);
        std::cout << "\n";
        };
    void setEmgMaskClose(std::string mask_close) {
        if (mask_close.size() != 8) {
            std::cerr << "Expected exactly 8 digits (e.g. 00001110)\n";
            setEmgMaskClose("00001110"); // recursive call to set default mask if not 8 digits
            return;
        }

        MaskClose_.clear();
        for (char c : mask_close) {
            if (c == '0' || c == '1')
                MaskClose_.push_back(static_cast<int8_t>(c - '0'));
            else {
                std::cerr << "Invalid character in mask (must be 0 or 1)\n";
                return;
            }
        }

        std::cout << "MaskClose updated: ";
        for (auto v : MaskClose_) std::cout << static_cast<int>(v);
        std::cout << "\n";
        };

    void setEmgThreshOpen(int emg_thresh_open) { emgThreshOpen_ = emg_thresh_open; };
    void setEmgThreshClose(int emg_thresh_close) { emgThreshClose_ = emg_thresh_close; };
    
    void setEmgThreshCocontrShort(int emg_thresh_cocontr_short) { emgThreshCocontrShort_ = emg_thresh_cocontr_short; };
    void setEmgThreshCocontrHold(int emg_thresh_cocontr_hold) { emgThreshCocontrHold_ = emg_thresh_cocontr_hold; };
    
    // EMG thresholds work for myo band, require normalisation of EMG signal in CompputeStatesCyb class
    void setEmgThreshsToDefault(){
        emgThreshOpen_ = 20;
        emgThreshClose_ = 20;
        emgThreshCocontrShort_ = 100;
        emgThreshCocontrHold_ = 50;
    };

    void setSamplingPeriod(double samplingPeriod) { samplingPeriod_ = samplingPeriod; };
    // could (0.02/samplingPeriod_) cause a danger when being a non-natural number -> maybe test for it?!

    // cybathlon-specific:
    void ComputeStatesCyb(uint16_t emgValues[8], WristMode &wrist_mode_, ElbowMode &elbow_mode_, bool &global_switch_, LedStrip::color &led_color);

    // cybathlon gains
    void setEmgGainElbow(int emg_gain_elbow) { emgGainElbow_ = emg_gain_elbow; };
    void setEmgGainWrist(int emg_gain_wrist) { emgGainWrist_ = emg_gain_wrist; };

private:
    double samplingPeriod_ = 0.02;
    std::vector<int8_t> MaskOpen_  = {1, 1, 1, 0, 0, 0, 0, 0}; // channels 1,2,3
    std::vector<int8_t> MaskClose_ = {0, 0, 0, 0, 1, 1, 1, 0}; // channels 5,6,7
    int emgThreshOpen_ = 20;
    int emgThreshClose_ = 20;
    int emgThreshCocontrShort_ = 100;
    int emgThreshCocontrHold_ = 50;

    // Wendelins private und strengst geheime Funktionen
    std::vector<int32_t> FilterEmg(std::vector<int32_t> emgs_values);

    // Control_signal is a data type for the different individual patterns/signs/characters that can are encodable with EMG
    enum Control_signal {control_signal_idle, control_signal_short, control_signal_short_short, control_signal_hold, control_signal_short_hold};

    enum Cocontr_state {cocontr_idle, cocontr_first_high, cocontr_low_again, cocontr_second_high, cocontr_again_low_again, cocontr_hold, cocontr_short_hold};

    struct CocontrStateMachine {
        LawEMG::Cocontr_state cocontr_state = LawEMG::cocontr_idle;
        LawEMG::Control_signal control_signal = LawEMG::control_signal_idle;
        int currStateDuration = 0;
    };

    Control_signal ProcessCocontr(int currentEmg, CocontrStateMachine& state); // sets cocontr_state_ according to currentEmg

    HandAction ProcessHandAction(int currentEmgOpen, int currentEmgClose);

    // cybathlon gains
    int emgGainElbow_ = 150;
    int emgGainWrist_ = 50;

};
#endif
