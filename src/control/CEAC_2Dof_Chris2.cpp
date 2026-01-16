#include "CEAC_2Dof_Chris2.h"
#include "algo/myocontrol.h"
#include "ui/visual/ledstrip.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <filesystem>
#include <iostream>
#define samplingPeriod 0.04

CEAC_2Dof_Chris2::CEAC_2Dof_Chris2(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("CEAC_2Dof_Chris2", samplingPeriod)
    , robot_(robot)
{
    if (!check_ptr(robot_->joints.elbow_flexion, robot_->joints.wrist_pronation, robot_->joints.hand_taska) ||
        robot_->joints.elbow_flexion->address() != 0x83) {
        throw std::runtime_error("CEAC_2Dof_Chris2 prototype is missing components");
    }

    _menu->set_description("CEAC Cybathlon");
    _menu->set_code("cyb_CEAC2");
    _menu->add_item("g", "Set gain CEAC ELBOW", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setElbowControlGain(temp);});
    _menu->add_item("gs", "Set gain CEAC ELBOW", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setElbowControlSideGain(temp);});
    _menu->add_item("gw", "Set gain CEAC WRIST", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setWristControlGain(temp);});
    _menu->add_item("gws", "Set gain CEAC WRIST (torso driven)", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setWristControlSideGain(temp);});
    _menu->add_item("d", "Set deadzone CEAC ELBOW", [this](std::string arg){double temp = std::stod(arg); lawCEAC_.setElbowDeadzone(temp);});
    _menu->add_item("dw", "Set deadzone CEAC WRIST", [this](std::string arg){double temp = std::stod(arg); deadzoneWristRot_=temp;});
    _menu->add_item("f", "Set cutoff frequency for the elbow", [this](std::string arg) { double temp = std::stod(arg); lawCEAC_.setElbowCutoffFrequency(temp); });
    _menu->add_item("fw", "Set cutoff frequency for the wrist", [this](std::string arg) { double temp = std::stod(arg); cutoffFrequencyWrist_=temp; });
    _menu->add_item(robot_->joints.elbow_flexion->menu());
    _menu->add_item(robot_->joints.wrist_pronation->menu());
    _menu->add_item(robot_->joints.hand_taska->menu());
    if (robot_->joints.wrist_flexion) {
        _menu->add_item(robot_->joints.wrist_flexion->menu());
    }

    for (int i = 0; i < 8; i++) {
        emgValues_[i] = 0;
    }
    _menu->add_item("gelb3", "Set lawEMG gain for elbow 3 (vgl. 1.0)", [this](std::string arg) { double temp = std::stod(arg); gainEmgElbow3_=temp; });
    _menu->add_item("gelb5", "Set lawEMG gain for elbow 5", [this](std::string arg) { double temp = std::stod(arg); gainEmgElbow5_=temp; });
    _menu->add_item("gwr4", "Set lawEMG gain for wrist 4", [this](std::string arg) { double temp = std::stod(arg); gainEmgWrist4_=temp; });
    _menu->add_item("gwr6", "Set lawEMG gain for wrist 6", [this](std::string arg) { double temp = std::stod(arg); gainEmgWrist6_=temp; });

    _menu->add_item("remfak", "set remote factor", [this](std::string arg) {double temp = std::stod(arg); addEmgFactor_=temp;});
    _menu->add_item("rem", "connect remote and add remote signals to EMG 1-6", [this](std::string) {
        emg_flag_ = 1;
        
        int port = 45458; // Bind UDP socket to listen on dedicated port
        printf("Listening to remote on port %i\n", port);
        if (!socket_.bind("0.0.0.0", port))
        {
            critical() << "Failed to bind on port" << port;
        }
        
    });

    _menu->add_item("gainwr", "Set lawEMG gain for wrist in lawEMG (50)", [this](std::string arg) { double temp = std::stod(arg); lawEMG_.setEmgGainWrist(temp); });
    _menu->add_item("gainelb", "Set lawEMG gain for elbow in lawEMG (100)", [this](std::string arg) { double temp = std::stod(arg); lawEMG_.setEmgGainElbow(temp); });

    // adjustment of duration for switching
    _menu->add_item("contrmax", "Set maximum contract duration", [this](std::string arg) { double temp = std::stod(arg); contractMaxDuration = temp / c_period; });
    _menu->add_item("contrmin", "Set minimum contract duration", [this](std::string arg) { double temp = std::stod(arg); contractMinDuration = temp / c_period; });
    _menu->add_item("relmin", "Set minimum release duration", [this](std::string arg) { double temp = std::stod(arg); releaseMinDuration = temp / c_period; });
    _menu->add_item("relmaxbic", "Set maximum biceps release duration", [this](std::string arg) { double temp = std::stod(arg); releaseMaxDurationBic = temp / c_period; });
    _menu->add_item("relmaxtric", "Set maximum triceps release duration", [this](std::string arg) { double temp = std::stod(arg); releaseMaxDurationTric = temp / c_period; });
    _menu->add_item("print_dur", "Print all durations", [this](std::string arg) { printAllDurations(); });


}

CEAC_2Dof_Chris2::~CEAC_2Dof_Chris2()
{
    if (emg_flag_ == 1) {socket_.close();} // necessary?
    stop_and_join();
}

void CEAC_2Dof_Chris2::cleanup()
{
    robot_->joints.elbow_flexion->forward(0);
    robot_->joints.wrist_pronation->forward(0);
    if (robot_->joints.wrist_flexion) {
        robot_->joints.wrist_flexion->forward(0);
    }
    robot_->user_feedback.leds->set(LedStrip::white, 10);
    file_.close();
}

bool CEAC_2Dof_Chris2::setup()
{
    if (!robot_->joints.hand_taska->isconnected()) {
        robot_->joints.hand_taska->connect(TaskaHand::c_TaskaRight);
        if (!robot_->joints.hand_taska->isconnected())
            robot_->joints.hand_taska->connect(TaskaHand::c_TaskaLeft);
    }
    if (!robot_->joints.elbow_flexion->is_calibrated())
        robot_->joints.elbow_flexion->calibrate();
    /*if (!robot_->joints.wrist_pronation->is_calibrated()) {
        robot_->joints.wrist_pronation->calibrate();
    }*/
    if (robot_->joints.wrist_flexion && !robot_->joints.wrist_flexion->is_calibrated()) {
        robot_->joints.wrist_flexion->calibrate();
    }

    changeGripPattern(gripSeq_[0]);

    robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
    startTime_ = clock::now();
    return true;
}

void CEAC_2Dof_Chris2::loop(double dt, clock::time_point time)
{
    static uint16_t tmpEmg[c_nElectrodes][c_filterOrder + 1] = { {0} };
    static double tmpEmgFilt[c_nElectrodes] = {0.};
    static uint16_t emgFilt[c_nElectrodes] = {0};
    static bool b_isElbowMoving = false;
    static bool b_isWristMoving = false;

    double timeWithDelta = std::chrono::duration_cast<std::chrono::microseconds>(time - startTime_).count();

    // Read and filter EMG signal
    readAllADC();

    // if remote control is activated, add remote EMG signals to actual EMG signals, done before filtering as added signals regularly get lost
    if (emg_flag_ == 1) {addEMG();}

    for (int i = 0; i < c_nElectrodes; i++) {
        for (int j = c_filterOrder; j > 0; j--) {
            tmpEmg[i][j] = tmpEmg[i][j - 1];
        }
        tmpEmg[i][0] = emgValues_[i];
        tmpEmgFilt[i] = 0.;
    }
    for (int i = 0; i < c_nElectrodes; i++) {
        for (int j = 0; j < c_filterOrder + 1; j++) {
            tmpEmgFilt[i] = tmpEmgFilt[i] + static_cast<double>(tmpEmg[i][j]) * c_filterCoef[j];
        }
        emgFilt[i] = static_cast<uint16_t>(tmpEmgFilt[i]);
    }
    if (c_applyEmgFilter) {
        for (int i = 0; i < c_nElectrodes; i++) {
            emgValues_[i] = emgFilt[i];
        }
    }

    
    // change EMG values for lawEMG
    auto emgValues_lawEMG = emgValues_;
    emgValues_lawEMG[2] = emgValues_[2] * gainEmgElbow3_; // EMG3
    emgValues_lawEMG[4] = emgValues_[4] * gainEmgElbow5_; // EMG5
    emgValues_lawEMG[3] = emgValues_[3] * gainEmgWrist4_; // EMG4
    emgValues_lawEMG[5] = emgValues_[5] * gainEmgWrist6_; // EMG6

    // Publish EMG values with MQTT
    for (int i = 0; i < c_nElectrodes; i++) {
        _mqtt.publish("sam/emg/time/" + std::to_string(i), std::to_string(emgValues_[i]));
        //std::cout << emgValues_[i] << "\t";
    }
    //std::cout << std::endl;

    //if (!b_isCeacActive_) 
    lawEMG_.ComputeStatesCyb(emgValues_lawEMG, wrist_mode_, elbow_mode_, global_switch_, Led_color_);

    ///*
    if (b_toggleModeNext_) { // CEAC Mode
        b_toggleModeNext_ = false;
        b_isCeacActive_ = !b_isCeacActive_;
        if (b_isCeacActive_) {  // Toggle mode
            cntImu_ = 0;
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            robot_->user_feedback.leds->set(LedStrip::purple, 10);
        } else {
            robot_->joints.elbow_flexion->forward(0);
            robot_->joints.wrist_pronation->forward(0);
            robot_->user_feedback.leds->set(LedStrip::green, 10);
        }
    }//*/

    if (b_isCeacActive_) {
        if (cntImu_ == 0) { //equivalent to setup
            // init imu bno and ng IMU
            
            lawCEAC_.setSamplingTime(samplingPeriod);
            printf("Start init of IMUs\n");
            lawCEAC_.setElbowControlGain(4.0);
            lawCEAC_.setElbowControlSideGain(-3.0);
            lawCEAC_.setMaxElbowVel(35.0);
            lawCEAC_.setWristControlGain(-12.0);
            lawCEAC_.setWristStabGain(0.0);
            lawEMG_.setSamplingPeriod(samplingPeriod);
            lawEMG_.setEmgMaskOpen("00100000");
            //lawEMG_.setEmgMaskClose("00001000");
            //lawEMG_.setEmgThreshCocontrShort(4000);
            //lawEMG_.setEmgThreshCocontrHold(500);
            if (check_ptr(robot_->sensors.ng_imu))
            {
                robot_->sensors.ng_imu->tare();  // My new tare function just using a inverse quaternion to zero the orientation
                robot_->sensors.torso_ngimu->tare();
                robot_->sensors.torso_ngimu->getEulerZYXZeroed(euler_ref_CEAC_torso_);
            }
            else printf("\n\n\n NG IMU not connected! \n--------- \n--------- \n");
            
            lawCEAC_.setNG_IMUData(euler_ref_CEAC_torso_[0], euler_ref_CEAC_torso_[1], euler_ref_CEAC_torso_[2]);
            lawCEAC_.InitReferencePositions(); 

            if (check_ptr(robot_->sensors.ng_imu)) robot_->sensors.ng_imu->get_euler(euler_hand_);

            euler_ref_CEAC_hand_[0] = euler_hand_[0];
            euler_ref_CEAC_hand_[1] = euler_hand_[1];
            euler_ref_CEAC_hand_[2] = euler_hand_[2];
            std::cout << "Reference positions initialized successfully" << std::endl;
            startTime_ = clock::now();
        }
        else {
            if (check_ptr(robot_->sensors.ng_imu)) robot_->sensors.ng_imu->get_euler(euler_hand_); // actually not euler angles but Twist angles
            else printf("\n\n\n NG IMU not connected! \n--------- \n--------- \n");        
            // float euler_hand_temp[3];
            // robot_->sensors.ng_imu->getXYZanglesZeroed(euler_hand_); // actually not euler angles but Twist angles
            // Set forarm orientation to lawVive
            lawCEAC_.setBNO_IMUData(euler_hand_[0], euler_hand_[2], euler_hand_[1]);

            ///// NG IMU on torso /////
            if (check_ptr(robot_->sensors.ng_imu)) robot_->sensors.torso_ngimu->get_euler(euler_torso_); // actually not euler angles but Twist angles
            float euler_torso_temp[3];
            if (check_ptr(robot_->sensors.ng_imu)) robot_->sensors.torso_ngimu->getEulerZYXZeroed(euler_torso_temp);
            euler_torso_[2] = euler_torso_temp[2];
            lawCEAC_.setNG_IMUData(euler_torso_[0], euler_torso_[1], euler_torso_[2]); // twist angles: 1 0 2, euler angles zeroed: 1 0 2, euler angles : 
            std::vector<int32_t> emgValues_formatted_(c_nElectrodes);

            
            for (int i = 0; i < c_nElectrodes; i++) {
                emgValues_formatted_[i] = static_cast<int32_t>(emgValues_[i]);
            }

            //lawEMG_.ComputeStatesCyb(emgValues_lawEMG, wrist_mode_, elbow_mode_, Led_color_);

            // if(wrist_mode_ == WristMode::STOP) ? lawCEAC_.setWristRotation(robot_->joints.wrist_pronation->pos()) : lawCEAC_.setWristRotation(0); // only send if needed to avoid unnecessary communication with the roboClaw
            //lawCEAC_.setWristRotation(0);
            
            // if(previous_elbow_mode_ == ElbowMode::CECC && elbow_mode_ != ElbowMode::CECC) lawCEAC_.resetTorsoReference();

            // Wendelin's proposal:
            if (elbow_mode_ == ElbowMode::CCC) lawCEAC_.setElbowCutoffFrequency(0);
            else lawCEAC_.setElbowCutoffFrequency(0.1);

            // adjustments to lawCEAC are made here

            lawCEAC_.CEAC_control_Mode_Christophe_2Dof(elbow_mode_, wrist_mode_, elbow_vel_, wrist_vel_);

            if (previous_elbow_mode_ != elbow_mode_) robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
            if (previous_wrist_mode_ != wrist_mode_) robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            if (hand_action_==HandAction::CLOSE) robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, 4);
            if (hand_action_==HandAction::OPEN) robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, 4);
            // if (hand_action_==HandAction::STOP) robot_->joints.hand_rsl->makeContraction(RSLHand::STOP, 2, 4);
            
            lawCEAC_.setExecTime(std::chrono::duration_cast<std::chrono::microseconds>(time - startTime_).count());
            
            // Set elbow velocity (only do closed loop velocity control if necessary since elbow is not backdrivable)
            (std::abs(elbow_vel_) > 0) ? robot_->joints.elbow_flexion->set_velocity_safe(-elbow_vel_) : robot_->joints.elbow_flexion->forward(0);
            // Set wrist velocity with saturation at 127
            
            static double prev_euler_hand_0_ = 0;
            //if (wrist_mode_ == WristMode::STOP)
            //    {
            //        robot_->joints.wrist_pronation->forward(0);
            //    }
            //else
            if (wrist_mode_ == WristMode::STAB)
                {
                    double derivative_euler_hand_0_ = (euler_hand_[0] - prev_euler_hand_0_) / samplingPeriod;
                    prev_euler_hand_0_ = euler_hand_[0];
                    wrist_vel_ = -1 * derivative_euler_hand_0_;
                    (wrist_vel_ >= 0) ? robot_->joints.wrist_pronation->forward(std::min(127.0, wrist_vel_)) : robot_->joints.wrist_pronation->backward(std::min(127.0, -wrist_vel_));
                }
            else
                {
                    (wrist_vel_ >= 0) ? robot_->joints.wrist_pronation->forward(std::min(127.0, wrist_vel_)) : robot_->joints.wrist_pronation->backward(std::min(127.0, -wrist_vel_));
                }
    

            // end of Wendelin's proposal

            // Set LED color
            robot_->user_feedback.leds->set(Led_color_, 11);
            previous_elbow_mode_ = elbow_mode_;
            previous_wrist_mode_ = wrist_mode_;
            
        }
        cntImu_++;
    } else {
        // Elbow control: EMG3 and EMG5
        if (emgValues_[2] > c_emgTh[2] &&  // EMG3 activation
            emgValues_[3] < emgValues_[2] + 500 &&
            emgValues_[4] < emgValues_[2] &&
            emgValues_[5] < emgValues_[2] + 500) {
            robot_->joints.elbow_flexion->set_velocity_safe(32); // Elbow flexion
            b_isElbowMoving = true;
        } else if (emgValues_[4] > c_emgTh[4] &&  // EMG5 activation
            emgValues_[2] < emgValues_[4] &&
            emgValues_[3] < emgValues_[4] - 500 &&
            emgValues_[5] < emgValues_[4]) {
            robot_->joints.elbow_flexion->set_velocity_safe(-32); // Elbow extension
            b_isElbowMoving = true;
        } else if (b_isElbowMoving) {
            robot_->joints.elbow_flexion->set_velocity_safe(0);
            if (robot_->joints.wrist_flexion) {
                robot_->joints.wrist_flexion->set_velocity_safe(0);
            }
            b_isElbowMoving = false;
        }

        // Wrist rotator control: EMG4 and EMG6
        if (emgValues_[5] > c_emgTh[5] &&  // EMG6 activation
            emgValues_[2] < emgValues_[5] &&
            emgValues_[3] < emgValues_[5] - 500 &&
            emgValues_[4] < emgValues_[5] && !b_isElbowMoving) {
            robot_->joints.wrist_pronation->forward(127);  // ~ 100°/s
            b_isWristMoving = true;
        } else if (emgValues_[3] > c_emgTh[3] &&  // EMG4 activation
            emgValues_[2] < emgValues_[3] &&
            emgValues_[4] < emgValues_[3] &&
            emgValues_[5] < emgValues_[3] - 500 && !b_isElbowMoving) {
            robot_->joints.wrist_pronation->backward(127);
            b_isWristMoving = true;
        } else if (b_isWristMoving) {
            robot_->joints.wrist_pronation->forward(0);
            b_isWristMoving = false;
        }
    }
    
    
    int16_t wristButtonsValue = robot_->sensors.adc0->readADC_SingleEnded(0);
    processHandMotion(emgValues_[0], emgValues_[1], wristButtonsValue);

    //if (global_switch_) b_toggleModeNext_ = true;
}

void CEAC_2Dof_Chris2::processHandMotion(uint16_t emgBiceps, uint16_t emgTriceps, int16_t wristButtonsLevel)
{
    // Thresholds for analog input connected to wrist buttons
    const int16_t wristButtonsThBlue = 8000,
                  wristButtonsThWhite = 15000,
                  wristButtonsThRed = 23000;
    // N.B.: All durations are given in number of timesteps (ms divided by loop period)
    // Required duration of specific events
    const int longPressTh = 800 / c_period,   // Long button press
              gripChangeTh = 600 / c_period;  // Grip change phase
    // Valid duration ranges for contraction and release phases
    // const int contractMinDuration = 80 / c_period,
    //           contractMaxDuration = 240 / c_period,
    //           releaseMinDuration = 80 / c_period,
    //           releaseMaxDurationBic = 120 / c_period,
    //           releaseMaxDurationTric = 240 / c_period;

    // Current durations of specific events
    static int currStateDuration = 0,   // Ongoing state in contraction detection machine
               btnPressDuration = 0,    // Duration of current button press
               gripChangeDuration = 0;  // Ongoing grip change phase

    static bool prevBtnPress = false,      // Short-term memory of button binary state (pressed or released)
                b_isGripChanging = false;  // Is the hand currently ongoing a grip change
    static ButtonColor btnColor = NONE;
    // Current state in contraction detection machine
    static HandMachineState currState = NEUTRAL;

    // ### ONGOING GRIP CHANGE
    if (b_isGripChanging) {
        // Hand is not responsive to buttons nor contractions during this phase
        if (gripChangeDuration < gripChangeTh) {
            gripChangeDuration++;
        } else {
            gripChangeDuration = 0;
            b_isGripChanging = false;
        }
    } else {
        // ### WRIST BUTTONS
        if (wristButtonsLevel > wristButtonsThBlue) {
            prevBtnPress = true;
            btnPressDuration++;
            // ## BUTTON JUST PRESSED
            if (btnPressDuration == 1) {
                if (wristButtonsLevel > wristButtonsThRed) {
                    btnColor = RED;
                } else if (wristButtonsLevel > wristButtonsThWhite) {
                    btnColor = WHITE;
                } else {
                    btnColor = BLUE;
                }
                // Effects triggered by wrist buttons happen on release, not on press
            } else if (btnPressDuration == longPressTh) {
                robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
            }
        } else {
            bool b_isLooping;  // Is the grip sequence looping (forward or backward)
            // ## BUTTON JUST RELEASED
            if (prevBtnPress) {
                // # SHORT PRESS
                if (btnPressDuration < longPressTh) {
                    switch (btnColor) {
                    case RED: case WHITE:  // Go to next (white) or previous (red) grip in current sequence
                        gripSeqIndex_ = (btnColor == WHITE ?
                                        (gripSeqIndex_ + gripSeq_.size() + 1) % gripSeq_.size() :
                                        (gripSeqIndex_ + gripSeq_.size() - 1) % gripSeq_.size());
                                        // Loop over sequence if extremity is reached
                        std::cout << "Grip #" << gripSeqIndex_ << std::endl;
                        changeGripPattern(gripSeq_[gripSeqIndex_]);
                        b_isGripChanging = true;
                        // Short double buzz indicates sequence just looped
                        b_isLooping = (gripSeqIndex_ == 0 && btnColor == WHITE) || (gripSeqIndex_ == gripSeq_.size() - 1 && btnColor == RED);
                        robot_->user_feedback.buzzer->makeNoise( Buzzer::SHORT_BUZZ );
                        break;
                    default:
                        break;
                    }
                }
                // # LONG PRESS
                else {
                    switch (btnColor) {
                    case RED:  // Toggle sequences
                        gripSeq_ = (gripSeq_ == c_gripSeqFast ? c_gripSeqShow : c_gripSeqFast);
                        gripSeqIndex_ = 0;
                        changeGripPattern(gripSeq_[gripSeqIndex_]);
                        b_isGripChanging = true;
                        robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
                        break;
                    case WHITE:  // Attempt to reconnect with Taska hand
                        robot_->joints.hand_taska->connect(TaskaHand::c_TaskaRight);
                        std::this_thread::sleep_for(std::chrono::milliseconds(300));
                        if (robot_->joints.hand_taska->isconnected()) {
                            robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
                        } else {
                            robot_->user_feedback.buzzer->makeNoise(Buzzer::ERROR_BUZZ);
                        }
                        break;
                    case BLUE:
                        b_toggleModeNext_ = true;
                        break;
                    default:
                        break;
                    }
                }
                btnColor = NONE;
                btnPressDuration = 0;
            }
            // ### CONTRACTION STATE MACHINE
            else {
                uint16_t intensity;
                // ## BICEPS CONTRACTING
                if (emgBiceps > c_emgTh[0] && emgBiceps > emgTriceps) {
                    switch (currState) {
                    case NEUTRAL:
                        // Start first contraction
                        currState = BIC_FIRST_CONTRACT;
                        currStateDuration = 1;
                        break;
                    // Contraction ongoing (first, second or third)
                    case BIC_FIRST_CONTRACT:
                    case BIC_SECOND_CONTRACT:
                    case BIC_THIRD_CONTRACT:
                        if (currStateDuration > contractMaxDuration) {  // Contraction is too long
                            currState = BIC_HELD_CONTRACT;
                        } else {
                            currStateDuration++;  // Increase current contraction duration
                        }
                        break;
                    // Release just stopped (first or second)
                    case BIC_FIRST_RELEASE:
                    case BIC_SECOND_RELEASE:
                        if (currStateDuration < releaseMinDuration) {  // Release was too short
                            currState = NEUTRAL;
                            currStateDuration = 0;
                        } else {
                            currStateDuration = 1;  // Start next contraction
                            currState = (currState == BIC_FIRST_RELEASE ? BIC_SECOND_CONTRACT : BIC_THIRD_CONTRACT);
                        }
                        break;
                    // Held contraction
                    case BIC_HELD_CONTRACT:
                        // Closing speed is based on contraction intensity and grip-specific settings
                        intensity = gripSpeedBase_ + gripSpeedAdd_ * (emgBiceps > c_emgTh[0] * 2.);
                        // print intensity to debug variable speed
                        std::cout << gripSpeedBase_ <<  " / " << intensity << std::endl;
                        // grip SpeedBase, grip SpeedAdd are hand-posture dependent
                        robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 2, intensity);
                        activationStr_ += "0";
                        handState_ = SAM::Joints::PRONAT_EXTEND_CLOSE;
                        break;
                    default:
                        currState = NEUTRAL;
                        currStateDuration = 0;
                        break;
                    }
                // ## TRICEPS CONTRACTING
                } else if (emgTriceps > c_emgTh[1] && emgTriceps > emgBiceps) {
                    switch (currState) {
                    // Start first contraction
                    case 0:
                        currState = TRIC_FIRST_CONTRACT;
                        currStateDuration = 1;
                        break;
                    // Contraction ongoing (first, second or third)
                    case TRIC_FIRST_CONTRACT:
                    case TRIC_SECOND_CONTRACT:
                    case TRIC_THIRD_CONTRACT:
                        if (currStateDuration > contractMaxDuration) {
                            currState = TRIC_HELD_CONTRACT;
                        } else {
                            currStateDuration++;
                        }
                        break;
                    // Release just stopped (first or second)
                    case TRIC_FIRST_RELEASE: case TRIC_SECOND_RELEASE:
                        if (currStateDuration < releaseMinDuration) {  // Release was too short
                            currState = NEUTRAL;
                            currStateDuration = 0;
                        } else {
                            currStateDuration = 1;  // Start next contraction
                            currState = (currState == TRIC_FIRST_RELEASE ? TRIC_SECOND_CONTRACT : TRIC_THIRD_CONTRACT);
                        }
                        break;
                    // Held contraction
                    case TRIC_HELD_CONTRACT:
                        intensity = gripSpeedBase_ + gripSpeedAdd_ * (emgTriceps > c_emgTh[1] * 1.6);
                        std::cout << gripSpeedBase_ <<  " / " << intensity << std::endl;
                        robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 1, intensity);
                        activationStr_ += "1";
                        handState_ = SAM::Joints::SUPIN_FLEX_OPEN;
                        break;
                    default:
                        currState = NEUTRAL;
                        currStateDuration = 0;
                        break;
                    }
                // ## NO CONTRACTION
                } else if (emgBiceps < c_emgTh[0] && emgTriceps < c_emgTh[1]) {
                    switch (currState) {
                    // Held contraction just stopped
                    case BIC_HELD_CONTRACT:
                    case TRIC_HELD_CONTRACT:
                        currState = NEUTRAL;  // Go back to neutral state
                        currStateDuration = 0;
                        if (handState_ != SAM::Joints::STOP) {
                            robot_->joints.hand_taska->makeContraction(TaskaHand::STOP);
                            handState_ = SAM::Joints::STOP;
                        }
                        break;
                    // Contraction just stopped (first, second or third)
                    case BIC_FIRST_CONTRACT: case TRIC_FIRST_CONTRACT:
                    case BIC_SECOND_CONTRACT: case TRIC_SECOND_CONTRACT:
                    case BIC_THIRD_CONTRACT:
                    // case TRIC_THIRD_CONTRACT:   // $SM Triple disabled
                        if (currStateDuration < contractMinDuration) {  // Contraction was too short
                            currState = NEUTRAL;  // Go back to neutral state
                            currStateDuration = 0;
                        } else {
                            currStateDuration = 1;  // Start next release
                            currState = static_cast<HandMachineState>(static_cast<int>(currState) + 1);
                        }
                        break;
                    // First release ongoing
                    case BIC_FIRST_RELEASE:
                    case TRIC_FIRST_RELEASE:
                        if (currStateDuration > (currState == BIC_FIRST_RELEASE ?  // Release is too long
                                                 releaseMaxDurationBic :
                                                 releaseMaxDurationTric)) {
                            currState = NEUTRAL;
                            currStateDuration = 0;
                        } else {
                            currStateDuration++;
                        }
                        break;
                    // Second release ongoing
                    case BIC_SECOND_RELEASE:
                    case TRIC_SECOND_RELEASE:
                        if (currStateDuration > (currState == BIC_SECOND_RELEASE ?  // Not followed by third contraction
                                                 releaseMaxDurationBic :
                                                 releaseMaxDurationTric)) {
                            // Go forward (triceps) or backward (biceps) along current grip sequence
                            gripSeqIndex_ = (currState == TRIC_SECOND_RELEASE ?
                                            (gripSeqIndex_ + gripSeq_.size() + 1) % gripSeq_.size() :
                                            (gripSeqIndex_ + gripSeq_.size() - 1) % gripSeq_.size());
                            std::cout << "Grip #" << gripSeqIndex_ << std::endl;
                            changeGripPattern(gripSeq_[gripSeqIndex_]);
                            b_isGripChanging = true;
                            b_isLooping = (gripSeqIndex_ == 0 && currState == 05) || (gripSeqIndex_ == gripSeq_.size() - 1 && currState == 02);
                            robot_->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
                            currState = NEUTRAL;
                            currStateDuration = 0;
                        } else {
                            currStateDuration++;
                        }
                        break;
                    // Third release ongoing $SM Triple disabled
                    //case TRIC_THIRD_RELEASE: 
                    case BIC_THIRD_RELEASE:
                        b_toggleModeNext_ = true; // Long triceps release triggers mode toggle
                        robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
                        currState = NEUTRAL;
                        currStateDuration = 0;
                        break;
                    default:
                        currState = NEUTRAL;
                        currStateDuration = 0;
                        break;
                    }
                }
            }
            prevBtnPress = false;
        }
    }
    // std::cout << currState << " / " << currStateDuration << std::endl;
}

void CEAC_2Dof_Chris2::changeGripPattern(std::string gripCode)
{
    // Update grip settings only if code corresponds to known grip
    std::map<std::string, GripSetting>::const_iterator keyVal = c_gripMap.find(gripCode);
    if (keyVal != c_gripMap.end()) {
        // Color: disambiguate multiple occurrences of same grip in sequence by lighting only half of LEDs
        if (gripSeqIndex_ < 2 && gripSeq_ == c_gripSeqFast) {
            braceletColors_ = {keyVal->second.col, LedStrip::none,
                               keyVal->second.col, LedStrip::none,
                               keyVal->second.col, LedStrip::none,
                               keyVal->second.col, LedStrip::none,
                               keyVal->second.col, LedStrip::none} ;
        } else {
            braceletColors_ = std::vector<LedStrip::color>(10, keyVal->second.col);
        }
        // Grip motion speed: parameters of linear function converting EMG amplitude in contraction intensity
        gripSpeedBase_ = keyVal->second.moveSpeedBase;
        gripSpeedAdd_ = keyVal->second.moveSpeedAdd;
        std::cout << gripSpeedBase_ << " / " << gripSpeedAdd_ << std::endl;

        // Hand grip pattern
        if (keyVal->second.grip != currentGrip_) {
            robot_->joints.hand_taska->setGripPattern(keyVal->second.grip);
            currentGrip_ = keyVal->second.grip;
        }
    }
}


void CEAC_2Dof_Chris2::readAllADC() // Optimized function to read all 8 electrodes
{
    /* Channel allocation
       EMG1 = A0C2
       EMG2 = A0C3
       EMG3 = A2C2
       EMG4 = A2C0
       EMG5 = A3C2
       EMG6 = A3C0
       EMG7 = A1C2
       EMG8 = A1C0
       A0C0 handles the button cluster on the left side of the wrist assembly */

    // Configuration bits
    const uint16_t config_global = ADS1015_REG_CONFIG_CQUE_NONE |     // Disable comparator (default)
                                   ADS1015_REG_CONFIG_CLAT_NONLAT |   // Non-latching (default)
                                   ADS1015_REG_CONFIG_CPOL_ACTVLOW |  // Alert/Rdy active low (default)
                                   ADS1015_REG_CONFIG_CMODE_TRAD |    // Traditional comparator (default)
                                   ADS1015_REG_CONFIG_DR_3300SPS |    // 3300 samples per second (ie 860sps for ADS1115)
                                   ADS1015_REG_CONFIG_MODE_SINGLE |   // Single-shot mode (default)
                                   robot_->sensors.adc0->getGain() |  // Set PGA/voltage range
                                   ADS1015_REG_CONFIG_OS_SINGLE;      // Set 'start single-conversion' bit

    const uint16_t config_c0 = config_global | ADS1015_REG_CONFIG_MUX_SINGLE_0; // Channel 0
    // const uint16_t config_c1 = config_global | ADS1015_REG_CONFIG_MUX_SINGLE_1; // Channel 1
    const uint16_t config_c2 = config_global | ADS1015_REG_CONFIG_MUX_SINGLE_2; // Channel 2
    const uint16_t config_c3 = config_global | ADS1015_REG_CONFIG_MUX_SINGLE_3; // Channel 3

    // FIRST SALVO
    // Write config register to ADC
    robot_->sensors.adc0->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);
    robot_->sensors.adc1->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);
    robot_->sensors.adc2->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);
    robot_->sensors.adc3->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);

    // Wait for conversion to complete
    while (!(robot_->sensors.adc0->readRegister(ADS1015_REG_POINTER_CONFIG) >> 15))
        ;

    // Read the conversion results
    emgValues_[0] = robot_->sensors.adc0->readRegister(ADS1015_REG_POINTER_CONVERT);
    emgValues_[2] = robot_->sensors.adc2->readRegister(ADS1015_REG_POINTER_CONVERT);
    emgValues_[4] = robot_->sensors.adc3->readRegister(ADS1015_REG_POINTER_CONVERT);
    emgValues_[6] = robot_->sensors.adc1->readRegister(ADS1015_REG_POINTER_CONVERT);

    // SECOND SALVO
    robot_->sensors.adc0->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c3);
    robot_->sensors.adc1->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c0);
    robot_->sensors.adc2->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c0);
    robot_->sensors.adc3->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c0);

    while (!(robot_->sensors.adc0->readRegister(ADS1015_REG_POINTER_CONFIG) >> 15))
        ;

    emgValues_[1] = robot_->sensors.adc0->readRegister(ADS1015_REG_POINTER_CONVERT);
    emgValues_[3] = robot_->sensors.adc2->readRegister(ADS1015_REG_POINTER_CONVERT);
    emgValues_[5] = robot_->sensors.adc3->readRegister(ADS1015_REG_POINTER_CONVERT);
    emgValues_[7] = robot_->sensors.adc1->readRegister(ADS1015_REG_POINTER_CONVERT);

    // Apply upper threshold to raw values
    for (int i = 0; i < c_nElectrodes; i++) {
        if (emgValues_[i] > 60000) {
            emgValues_[i] = 0;
        }
    }
}

void CEAC_2Dof_Chris2::printAllDurations()
{
    printf("\n=== Current Contraction/Release Durations ===\n");
    printf("contractMinDuration:     %d ts (%d ms)\n", contractMinDuration, contractMinDuration * c_period);
    printf("contractMaxDuration:     %d ts (%d ms)\n", contractMaxDuration, contractMaxDuration * c_period);
    printf("releaseMinDuration:      %d ts (%d ms)\n", releaseMinDuration, releaseMinDuration * c_period);
    printf("releaseMaxDurationBic:   %d ts (%d ms)\n", releaseMaxDurationBic, releaseMaxDurationBic * c_period);
    printf("releaseMaxDurationTric:  %d ts (%d ms)\n", releaseMaxDurationTric, releaseMaxDurationTric * c_period);
    printf("=========================================\n\n");
} // last line of code written at ISIR.

void CEAC_2Dof_Chris2::addEMG()  // push through threshold when button pressed
{

    // print EMG values
    //std::cout << "original EMG: \t";
    //for (int i = 0; i < c_nElectrodes; i++) {
    //    std::cout << emgValues_[i] << "\t";
    //}
    //std::cout << std::endl;

    // Handle buttons:
    if (!socket_.available())
    {   
        printf("Socket not available.\n");
        return;
    }
        

    std::vector<std::byte> buf = socket_.receive();
    if (buf.size() != 6)
        return; // ignore anything else
    printf("Received: ");
    size_t elbow_extension_5 = 0;
    size_t elbow_flexion_3 = 1;
    size_t wrist_prono_4 = 2;
    size_t wrist_supna_6 = 3;
    size_t hand_open_2 = 4; 
    size_t hand_close_1 = 5;

    if (static_cast<int>(buf[elbow_extension_5]) == 0)
    {
        std::cout << "Elbow extension" << std::endl;
        emgValues_[4] += addEmgFactor_ * c_emgTh[4];
    }
    if (static_cast<int>(buf[elbow_flexion_3]) == 0)
    {
        std::cout << "Elbow flexion" << std::endl;
        emgValues_[2] += addEmgFactor_ * c_emgTh[2];
    }
    if (static_cast<int>(buf[wrist_prono_4]) == 0)
    {
        std::cout << "Wrist pronation" << std::endl;
        emgValues_[3] += addEmgFactor_ * c_emgTh[3];
    }
    if (static_cast<int>(buf[wrist_supna_6]) == 0)
    {
        std::cout << "Wrist supination" << std::endl;
        emgValues_[5] += addEmgFactor_ * c_emgTh[5];
    }
    if (static_cast<int>(buf[hand_open_2]) == 0)
    {
        std::cout << "Hand open" << std::endl;
        emgValues_[1] += addEmgFactor_ * c_emgTh[1];
    }
    if (static_cast<int>(buf[hand_close_1]) == 0)
    {
        std::cout << "Hand close" << std::endl;
        emgValues_[0] += addEmgFactor_ * c_emgTh[0];
    }
    
    /*else
    {
        std::cout << "No action" << std::endl;
    } */
    printf("\n");
}
