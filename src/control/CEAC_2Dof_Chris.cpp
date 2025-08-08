#include "CEAC_2Dof_Chris.h"
#include "algo/myocontrol.h"
#include "ui/visual/ledstrip.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <filesystem>
#include <iostream>
#define samplingPeriod 0.04

CEAC_2Dof_Chris::CEAC_2Dof_Chris(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("CEAC_2Dof_Chris", samplingPeriod), robot_(robot), lambdaW_("lambda wrist", BaseParam::ReadWrite, this, 4), thresholdW_("threshold wrist", BaseParam::ReadWrite, this, 3.)
{
    if (!check_ptr(robot_->joints.elbow_flexion, robot_->joints.wrist_pronation, robot_->joints.hand_taska) ||
        robot_->joints.elbow_flexion->address() != 0x83)
    {
        throw std::runtime_error("CEAC_2Dof_Chris prototype is missing components");
    }

    _menu->set_description("CEAC_2Dof_Chris");
    _menu->set_code("cyb_CEAC");
    _menu->add_item("init", "Initialize NG IMU", [this](std::string)
                    { this->initIMU(); });
    _menu->add_item("touch", "(De-)activate touch mode", [this](std::string)
                    { this->changeTouch(); });
    _menu->add_item("g", "Set gain CEAC ELBOW", [this](std::string arg)
                    {double temp = std::stod(arg); lawVive_.setElbowControlGain(temp); });
    _menu->add_item("gw", "Set gain CEAC WRIST", [this](std::string arg)
                    {double temp = std::stod(arg); p_prono_CEAC_=temp; });
    _menu->add_item("d", "Set deadzone CEAC ELBOW", [this](std::string arg)
                    {double temp = std::stod(arg); lawVive_.setElbowDeadzone(temp); });
    _menu->add_item("dw", "Set deadzone CEAC WRIST", [this](std::string arg)
                    {double temp = std::stod(arg); deadzoneWristRot_=temp; });
    _menu->add_item("f", "Set cutoff frequency for the elbow", [this](std::string arg)
                    { double temp = std::stod(arg); lawVive_.setElbowCutoffFrequency(temp); });
    _menu->add_item("fw", "Set cutoff frequency for the wrist", [this](std::string arg)
                    { double temp = std::stod(arg); cutoffFrequencyWrist_=temp; });
    _menu->add_item("stabgain", "Set gain for stab mode", [this](std::string arg)
                    { double temp = std::stod(arg); wrist_vel_stab_gain_=temp; });
    _menu->add_item("emgThDec", "Set difference for start value when hold", [this](std::string arg)
                    { double temp = std::stod(arg); emgTh_decay_=temp; });
    _menu->add_item("emgThMin", "Set minimum threshold when hold", [this](std::string arg)
                    { double temp = std::stod(arg); emgTh_min_=temp; });
    _menu->add_item("wristMode", "wrist_mode_CEAC vs. wrist_mode_STAB", [this](std::string arg)
                    { wrist_mode_ = static_cast<WristMode>(std::stoi(arg)); });

    _menu->add_item(robot_->joints.elbow_flexion->menu());
    _menu->add_item(robot_->joints.wrist_pronation->menu());
    _menu->add_item(robot_->joints.hand_taska->menu());
    if (robot_->joints.wrist_flexion)
    {
        _menu->add_item(robot_->joints.wrist_flexion->menu());
    }

    for (int i = 0; i < c_nElectrodes; i++)
    {
        emgValues_[i] = 0;
    }
}

CEAC_2Dof_Chris::~CEAC_2Dof_Chris()
{
    stop_and_join();
}

void CEAC_2Dof_Chris::cleanup()
{
    robot_->joints.elbow_flexion->forward(0);
    robot_->joints.wrist_pronation->forward(0);
    if (robot_->joints.wrist_flexion)
    {
        robot_->joints.wrist_flexion->forward(0);
    }
    robot_->user_feedback.leds->set(LedStrip::white, 10);
    file_.close();
}

bool CEAC_2Dof_Chris::setup()
{
    if (!robot_->joints.hand_taska->isconnected())
    {
        robot_->joints.hand_taska->connect(TaskaHand::c_TaskaRight);
        if (!robot_->joints.hand_taska->isconnected())
            robot_->joints.hand_taska->connect(TaskaHand::c_TaskaLeft);
    }
    if (!robot_->joints.elbow_flexion->is_calibrated())
        robot_->joints.elbow_flexion->calibrate();
    /*if (!robot_->joints.wrist_pronation->is_calibrated()) {
        robot_->joints.wrist_pronation->calibrate();
    }*/
    if (robot_->joints.wrist_flexion && !robot_->joints.wrist_flexion->is_calibrated())
    {
        robot_->joints.wrist_flexion->calibrate();
    }

    changeGripPattern(c_gripGlobalSet[2]);

    cntImu_ = 0.;
    robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
    startTime_ = clock::now();
    return true;
}
void CEAC_2Dof_Chris::initIMU()
{
    if (robot_->sensors.ng_imu)
        robot_->sensors.ng_imu->send_command_algorithm_init();

    debug("Wait...");

    std::this_thread::sleep_for(std::chrono::seconds(6));
    robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
}
void CEAC_2Dof_Chris::loop(double dt, clock::time_point time)
{
    static uint16_t tmpEmg[c_nElectrodes][c_filterOrder + 1] = {{0}};
    static double tmpEmgFilt[c_nElectrodes] = {0.};
    static uint16_t emgFilt[c_nElectrodes] = {0};
    static bool b_isElbowMoving = false;
    static bool b_isWristMoving = false;
    static bool b_isWristCccActive = false;

    double timeWithDelta = std::chrono::duration_cast<std::chrono::microseconds>(time - startTime_).count();

    // Read and filter EMG signal
    readAllADC();
    for (int i = 0; i < c_nElectrodes; i++)
    {
        for (int j = c_filterOrder; j > 0; j--)
        {
            tmpEmg[i][j] = tmpEmg[i][j - 1];
        }
        tmpEmg[i][0] = emgValues_[i];
        tmpEmgFilt[i] = 0.;
    }
    for (int i = 0; i < c_nElectrodes; i++)
    {
        for (int j = 0; j < c_filterOrder + 1; j++)
        {
            tmpEmgFilt[i] = tmpEmgFilt[i] + static_cast<double>(tmpEmg[i][j]) * c_filterCoef[j];
        }
        emgFilt[i] = static_cast<uint16_t>(tmpEmgFilt[i]);
    }
    if (c_applyEmgFilter)
    {
        for (int i = 0; i < c_nElectrodes; i++)
        {
            emgValues_[i] = emgFilt[i];
        }
    }

    // Publish EMG values with MQTT
    for (int i = 0; i < c_nElectrodes; i++)
    {
        _mqtt.publish("sam/emg/time/" + std::to_string(i), std::to_string(emgValues_[i]));
        // std::cout << emgValues_[i] << "\t";
    }
    std::cout << std::endl;

    // CAPACITIVE SENSORS
    if (useTouchSensor_)
        processTouch();

    // ACTUATORS
    // Notation: the channel labeled EMGn corresponds to emgValues_[n-1]
    // Hand control: EMG1 (biceps) and EMG2 (triceps)
    // wrist control: 4 and 6
    // elbow control: 3 and 5

    int16_t wristButtonsValue = robot_->sensors.adc0->readADC_SingleEnded(0);
    processHandMotion(emgValues_[0], emgValues_[1], wristButtonsValue);

    modeEvalMyoPosture(emgValues_[0], emgValues_[1], wristButtonsValue);

    // Wrist rotator control: IMU or EMG4 and EMG6
    if ((robot_->btn2))// && (myo_posture_state_ == myo_control))
    { // CEAC Mode

        processWristMotion(emgValues_[3], emgValues_[5], wristButtonsValue);

        processElbowMotion(emgValues_[2], emgValues_[4], wristButtonsValue);

        // lightshow
        if(myo_posture_state_ == posture_control)
        {
; // temp CCC red -> implement in function
        }
        if (myo_posture_state_ == posture_control)
        {
            if (wrist_mode_ == wrist_mode_CEAC)
            {
                robot_->user_feedback.leds->set(LedStrip::green, 10);
            }
            else if (wrist_mode_ == wrist_mode_STAB)
            {
                robot_->user_feedback.leds->set(LedStrip::blue, 10);
            }
        }
        else if (myo_posture_state_ == myo_control)
        {
            robot_->user_feedback.leds->set(LedStrip::white, 10);
        }
        

        if (!b_isWristCccActive)
        {                // Toggle mode
            cntImu_ = 0; // Initialize counter for CEAC
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            b_isWristCccActive = true;
            robot_->user_feedback.leds->set(LedStrip::purple, 10);
        }

        int initcntImu_ = 10;
        //float euler_torso_[3];
        //double euler_hand_[3];
        double qFA[4];
        if (robot_->sensors.torso_ngimu)
        {
            robot_->sensors.torso_ngimu->get_euler(euler_torso_);
        }
        // robot_->sensors.ng_imu->get_quat(qFA);//->get_euler(euler_hand_);
        robot_->sensors.ng_imu->get_euler(euler_hand_);
        // quat_to_euler(qFA, euler_hand_);

        if (cntImu_ == 0)
        {
            // init imu bno and ng IMU
            printf("Start init of IMUs\n");
        }
        else if (cntImu_ <= initcntImu_)
        {
            // set initial orientation of wrist and torso
            euler_ref_CEAC_torso_[0] = euler_torso_[0];
            printf("Set initial orientation of torso: %.2f, %.2f, %.2f\n", euler_ref_CEAC_torso_[0], euler_ref_CEAC_torso_[1], euler_ref_CEAC_torso_[2]);
            lawVive_.setNG_IMUData(euler_ref_CEAC_torso_[0], euler_ref_CEAC_torso_[1], euler_ref_CEAC_torso_[2]);
            bool initialized = lawVive_.InitReferencePositions(0); // 0 for Ng IMU, 1 for VIVE
            euler_ref_CEAC_hand_[0] = euler_hand_[0];
            printf("Set initial orientation of hand: %.2f, %.2f, %.2f\n", euler_ref_CEAC_hand_[0], euler_ref_CEAC_hand_[1], euler_ref_CEAC_hand_[2]);
            printf("IMUs initialised...\n");
        }
        else // actual control, no init
        {
            // elbow
            lawVive_.setNG_IMUData(euler_torso_[0], euler_torso_[1], euler_torso_[2]);
            lawVive_.CEAC_control_Mode2(0, elbow_vel_, Led_color_);

            if (lawVive_.getElbowGain() > 0)
                // robot_->user_feedback.leds->set(LedStrip::green, 10); // EDIT Wendelin

                if (CEAC_direction_ == 0)
                {
                    robot_->joints.elbow_flexion->set_velocity_safe(-elbow_vel_); // - for Cyb-prosthesis
                }
                else
                {
                    robot_->joints.elbow_flexion->set_velocity_safe(elbow_vel_); // - for Cyb-prosthesis
                }

            // printf("Orientation of torso: %.2f, %.2f, %.2f, Elbow velocity %.2f, \n", euler_torso_[0], euler_torso_[1], euler_torso_[2],-elbow_vel_);
            //  wrist
            if (p_prono_CEAC_ == 0.0)
            {
                if (emgValues_[5] > c_emgTh[5] && // EMG6 activation
                    emgValues_[2] < emgValues_[5] &&
                    emgValues_[3] < emgValues_[5] - 500 &&
                    emgValues_[4] < emgValues_[5] && !b_isElbowMoving)
                {
                    robot_->joints.wrist_pronation->forward(127); // ~ 100°/s
                    b_isWristMoving = true;
                }
                else if (emgValues_[3] > c_emgTh[3] && // EMG4 activation
                         emgValues_[2] < emgValues_[3] &&
                         emgValues_[4] < emgValues_[3] &&
                         emgValues_[5] < emgValues_[3] - 500 && !b_isElbowMoving)
                {
                    robot_->joints.wrist_pronation->backward(127);
                    b_isWristMoving = true;
                }
                else if (b_isWristMoving)
                {
                    robot_->joints.wrist_pronation->forward(0);
                    b_isWristMoving = false;
                }
            }
            else
            {
                if (wrist_mode_ == wrist_mode_CEAC)
                {
                    LowPassFilter(cutoffFrequencyWrist_, euler_hand_[0], euler_ref_CEAC_hand_[0]);
                    wrist_vel_ = p_prono_CEAC_ * ((euler_hand_[0] - euler_ref_CEAC_hand_[0]) -
                                                  copysign(deadzoneWristRot_, euler_hand_[0] - euler_ref_CEAC_hand_[0]));
                    // Apply velocity commands (forward for positive, backward for negative)
                    // printf("Orientation of hand: %.2f, %.2f, %.2f, Wrist velocity %.2f\n", euler_hand_[0], euler_hand_[1], euler_hand_[2],wrist_vel_);
                }
                else if (wrist_mode_ == wrist_mode_STAB)
                {
                    double derivative_euler_hand_0_ = (euler_hand_[0] - prev_euler_hand_0_) / samplingPeriod;
                    prev_euler_hand_0_ = euler_hand_[0];
                    wrist_vel_ = -wrist_vel_stab_gain_ * derivative_euler_hand_0_;
                }
            }
            ///* // disabled wrist
            if (wrist_vel_ > 0)
                robot_->joints.wrist_pronation->forward(std::min(127.0, abs(wrist_vel_)));
            else
                robot_->joints.wrist_pronation->backward(std::min(127.0, abs(wrist_vel_)));
            //*/
        }
        cntImu_++;
        // EMG-based
    }
    else // myocontrol mode
    {

        // Elbow control: EMG3 and EMG5
        if (emgValues_[2] > c_emgTh[2] && // EMG3 activation
            emgValues_[3] < emgValues_[2] + 500 &&
            emgValues_[4] < emgValues_[2] &&
            emgValues_[5] < emgValues_[2] + 500)
        {
            robot_->joints.elbow_flexion->set_velocity_safe(32); // Elbow flexion
            b_isElbowMoving = true;
        }
        else if (emgValues_[4] > c_emgTh[4] && // EMG5 activation
                 emgValues_[2] < emgValues_[4] &&
                 emgValues_[3] < emgValues_[4] - 500 &&
                 emgValues_[5] < emgValues_[4])
        {
            robot_->joints.elbow_flexion->set_velocity_safe(-32); // Elbow extension
            b_isElbowMoving = true;
        }
        else if (b_isElbowMoving)
        {
            robot_->joints.elbow_flexion->set_velocity_safe(0);
            if (robot_->joints.wrist_flexion)
            {
                robot_->joints.wrist_flexion->set_velocity_safe(0);
            }
            b_isElbowMoving = false;
        }

        // wrist control: EMG4 and EMG6
        if (b_isWristCccActive)
        {                                               // Toggle mode
            robot_->joints.wrist_pronation->forward(0); // Stop wrist
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            b_isWristCccActive = false;
            updateColorCode(robot_->joints.hand_taska->getGripPattern()); // Restore LED color code
        }
        if (emgValues_[5] > c_emgTh[5] && // EMG6 activation
            emgValues_[2] < emgValues_[5] &&
            emgValues_[3] < emgValues_[5] - 500 &&
            emgValues_[4] < emgValues_[5] && !b_isElbowMoving)
        {
            robot_->joints.wrist_pronation->forward(127); // ~ 100°/s
            b_isWristMoving = true;
        }
        else if (emgValues_[3] > c_emgTh[3] && // EMG4 activation
                 emgValues_[2] < emgValues_[3] &&
                 emgValues_[4] < emgValues_[3] &&
                 emgValues_[5] < emgValues_[3] - 500 && !b_isElbowMoving)
        {
            robot_->joints.wrist_pronation->backward(127);
            b_isWristMoving = true;
        }
        else if (b_isWristMoving)
        {
            robot_->joints.wrist_pronation->forward(0);
            b_isWristMoving = false;
        }
    }

    /*/ ADDITIONAL EMG
    if (emgValues_[6] > c_emgTh[6] &&  // EMG7 activation
        emgValues_[7] < emgValues_[6] - 500 &&
        emgValues_[0] < emgValues_[6] - 500 &&
        emgValues_[1] < emgValues_[6] - 500) {
        int level = (emgValues_[6] - c_emgTh[6] + 1000) / 1500;
        robot_->user_feedback.leds->set(LedStrip::getCenteredGauge(level, LedStrip::yellow));
    } else if (emgValues_[7] > c_emgTh[7] &&  // EMG8 activation
               emgValues_[6] < emgValues_[7] - 500 &&
               emgValues_[0] < emgValues_[7] - 500 &&
               emgValues_[1] < emgValues_[7] - 500) {
        int level = (emgValues_[7] - c_emgTh[7] + 1000) / 1500;
        robot_->user_feedback.leds->set(LedStrip::getCenteredGauge(level, LedStrip::purple));
    } else {
        robot_->user_feedback.leds->set(LedStrip::none, 11);
    }*/
}

void CEAC_2Dof_Chris::modeEvalMyoPosture(int16_t emgWrs4, int16_t emgWrs6, int16_t wristButtonsLevel)
{
    // evaluates EMG signals and wrist button (btn2) to determine whether myo or posture based control is active
    // highest level state machine for switching between myo and posture based control
    // contains a state machine similar to other switches
    // declaration of local variables

    // Valid duration ranges for contraction and release phases
    const int contractMinDuration = 80 / 40;  // 50 / 25
    const int contractMaxDuration = 240 / 40; // 200 / 25
    const int releaseMinDuration = 80 / 40;   // 50 / 25
    const int releaseMaxDuration = 320 / 40;  // 200 / 25
    // Current state in state machine detecting multiple contractions
    static int currState = 0;
    static int currStateDuration = 0; // Duration of current state
    
    //////////////////////////////////////////////////////
    // CONTRACTION STATE MACHINE

    // current states to be switched:
    // wrist (wristState): (CEAC <-> STAB) via

    if (robot_->btn2)
    { // CEAC Mode
        // emgWrs4 is contracting
        int sum4_6 = emgWrs4 + emgWrs6;
        printf("EMG4: %i      EMG6: %i      EMG4_6 %i", emgWrs4, emgWrs6, sum4_6);

        switch (cocontr_state_)
        {
        case cocontr_idle:
            if (sum4_6 < temp_c_emgTh_[3] + temp_c_emgTh_[5])
            {
                currStateDuration++; // stay idle
            }
            else if (sum4_6 >= temp_c_emgTh_[3] + temp_c_emgTh_[5])
            {
                cocontr_state_ = cocontr_first_high; // Start first contraction
                printf("state switch: cocontr_idle -> cocontr_first_high\n\n");
                currStateDuration = 0;
            }
            break;

        case cocontr_first_high:
            if (sum4_6 < temp_c_emgTh_[3] + temp_c_emgTh_[5])
            {
                if (currStateDuration < contractMinDuration) // Contraction was too short
                {
                    cocontr_state_ = cocontr_idle; // Go back to neutral state
                    currStateDuration = 0;
                    printf("state switch: cocontr_first_high -> cocontr_idle, contraction too short\n\n");
                }
                else if (currStateDuration >= contractMinDuration)
                {
                    cocontr_state_ = cocontr_low_again; // Start first release
                    currStateDuration = 0;
                    printf("state switch: cocontr_first_high -> cocontr_low_again\n\n");
                }
            }
            else if (sum4_6 >= temp_c_emgTh_[3] + temp_c_emgTh_[5])
            {

                if (currStateDuration > contractMaxDuration) // Contraction is too long for short signal
                {
                    cocontr_state_ = cocontr_hold; // Go to "held contraction" state
                    currStateDuration = 0;
                    printf("state switch: cocontr_first_high -> cocontr_hold\n\n");
                    printf("----\ncocontr_hold detected\n\n");
                    robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
                    temp_c_emgTh_[3] -= emgTh_decay_;    // make sure that holding is easier for user
                    temp_c_emgTh_[5] -= emgTh_decay_;
                }
                else if (currStateDuration <= contractMaxDuration)
                {
                    currStateDuration++;
                }
            }
            break;

        case cocontr_hold:
            if (sum4_6 < temp_c_emgTh_[3] + temp_c_emgTh_[5])
            {
                // Go back to neutral state, reset all necessary parameters
                cocontr_state_ = cocontr_idle;
                currStateDuration = 0;
                printf("state switch: cocontr_hold -> cocontr_idle\n\n");
                printf("----\ndetected: cocontr_hold released\n\n");
                temp_c_emgTh_ = c_emgTh;
                // 
            }
            else if (sum4_6 >= temp_c_emgTh_[3] + temp_c_emgTh_[5])
            {
                printf("no state switch, keep holding tight\n\n");
                // you could also set fc to zero here again every loop cycle
                // emg_threshold_= emg_threshold_* emg_threshold_decay_;
                temp_c_emgTh_[2] = (temp_c_emgTh_[2] - emgTh_min_) * 0.93 + emgTh_min_; // make sure that holding is easier for user
                currStateDuration++;
            }
            break;

        case cocontr_low_again:
            if (sum4_6 < temp_c_emgTh_[3] + temp_c_emgTh_[5])
            {
                if (currStateDuration > releaseMaxDuration)
                {                                  // Release is long enough not to expect short-short
                    cocontr_state_ = cocontr_idle; // Go back to neutral state
                    currStateDuration = 0;
                    printf("state switch: cocontr_low_again -> cocontr_idle\n\n");
                    printf("----\ndetected: cocontr short\n\n");
                    robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
                    // switch wrist mode
                    if (myo_posture_state_== posture_control)
                    {
                        myo_posture_state_ = myo_control;
                    }
                    else if (myo_posture_state_ == myo_control)
                    {
                        myo_posture_state_= posture_control;
                        
                    }
                }
                else if (currStateDuration <= releaseMaxDuration)
                {
                    currStateDuration++;
                }
            }
        else if (sum4_6 >= temp_c_emgTh_[3] + temp_c_emgTh_[5])
        {
            if (currStateDuration > releaseMinDuration)
            {
                cocontr_state_ = cocontr_second_high; // We have spent enough time in the low to let us be lifted up by a high EMG signal.
                printf("state switch: cocontr_low_again -> cocontr_second_high\n\n");
                currStateDuration = 0;
            }
            else // confusion, noisy signal
            {
                cocontr_state_ = cocontr_idle; // maybe go back to first_high?!
                currStateDuration = 0;
            }
        }
        break;

    case cocontr_second_high:
        if (sum4_6 < temp_c_emgTh_[3] + temp_c_emgTh_[5])
        {
            if (currStateDuration < contractMinDuration) // Contraction was too shortconfusion, noisy signal?! ie duration of second_high
            {
                cocontr_state_ = cocontr_idle;           // Go back to neutral state?! Maybe go back to low_again?
                printf("state switch: cocontr_second_high -> cocontr_idle\n\n");
                currStateDuration = 0;
            }
            else if (currStateDuration >= contractMinDuration) 
            {
                cocontr_state_ = cocontr_again_low_again;
                currStateDuration = 0; // Start second release
                printf("state switch: cocontr_second_high -> cocontr_again_low_again\n\n");
                printf("----\ndetected: cocontr short-short\n\n");
                robot_->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
            }
        }
        else if (sum4_6 >= temp_c_emgTh_[3] + temp_c_emgTh_[5])
        {
            if (currStateDuration > contractMaxDuration) // Contraction is too long for short-short
            {
                cocontr_state_ = cocontr_short_hold;
                currStateDuration = 0;
                printf("state switch: cocontr_second_high -> cocontr_short_hold\n\n");
                printf("----\ndetected: cocontr_short_hold\n\n");
                temp_c_emgTh_[3] -= emgTh_decay_;
                temp_c_emgTh_[5] -= emgTh_decay_; // make sure that holding is easier for user
                robot_->user_feedback.buzzer->makeNoise(Buzzer::QUADRUPLE_BUZZ);
            }
            else if (currStateDuration <= contractMaxDuration)
            {
                currStateDuration++; // Increase current contraction duration
            }
        }
        break;

    case cocontr_short_hold:
        if (sum4_6 < temp_c_emgTh_[3] + temp_c_emgTh_[5]) // cocontr short-hold isch over
        {
            cocontr_state_ = cocontr_idle; // Go back to neutral state
            currStateDuration = 0;
            printf("state switch: cocontr_short_hold -> cocontr_idle\n\n");
            printf("----\ndetected: cocontr_short_hold released\n\n");
            temp_c_emgTh_ = c_emgTh;;
        }
        else if (sum4_6 >= temp_c_emgTh_[3] + temp_c_emgTh_[5])
        {
            printf("no state switch, keep holding tight\n\n");
            temp_c_emgTh_[3] = (temp_c_emgTh_[3] -emgTh_min_)* 0.93 + emgTh_min_; // make sure that holding is easier for user
            temp_c_emgTh_[5] = (temp_c_emgTh_[5] -emgTh_min_)* 0.93 + emgTh_min_; 
            currStateDuration++; // Increase current contraction duration
        }
        break;

    case cocontr_again_low_again:
        if (sum4_6 < temp_c_emgTh_[3] + temp_c_emgTh_[5])
        {
            if (currStateDuration > releaseMinDuration)
            {
                cocontr_state_ = cocontr_idle;
                currStateDuration = 0;
            }
            else
            {
                currStateDuration++;
            }
        }
        else if (sum4_6 >= temp_c_emgTh_[3] + temp_c_emgTh_[5]) // stay where we are to avoid triggering another single short contraction
        {
            if (currStateDuration > releaseMinDuration) // maybe go back to second_high?! // could be relevant in case of triple contraction
            {
                currStateDuration++;
            }
            else if (currStateDuration <= releaseMinDuration)
            cocontr_state_ = cocontr_idle; 
            currStateDuration = 0;
        }
        break;
        default:
            cocontr_state_ = cocontr_idle;
            currStateDuration = 0;
            temp_c_emgTh_ = c_emgTh;
            break;
        }
    }
}

void CEAC_2Dof_Chris::processElbowMotion(int16_t emgElb3, int16_t emgElb5, int16_t wristButtonsLevel)
{
    // This function contains a state machine to switch between different modes when controlling the prosthesis with posture
    // inputs are EMG signals (emgElb3, emgElb5) for elbow state switch.
    // contrary to processHandMotion, this state machine uses states on highest level and EMG signals on the level below.
    
    // declaration of local variables

    // Valid duration ranges for contraction and release phases
    const int contractMinDuration = 80 / 40;  // 50 / 25
    const int contractMaxDuration = 240 / 40; // 200 / 25
    const int releaseMinDuration = 80 / 40;   // 50 / 25
    const int releaseMaxDuration = 320 / 40;  // 200 / 25
    // Current state in state machine detecting multiple contractions
    static int currState = 0;
    static int currStateDuration = 0; // Duration of current state
    
    // this state machine used to replace the one in processHandMotion, but is moved here for better overview
    //////////////////////////////////////////////////////
    // CONTRACTION STATE MACHINE

    // current states to be switched:
    // elbow (elbowState): CEAC, temporary CCC when ... tbd

    if (robot_->btn2)
    { // CEAC Mode
        // emgElb3 is contracting
        int sum3_5 = emgElb3 + emgElb5;
        printf("EMG3: %i      EMG5: %i      EMG3_5 %i", emgElb3, emgElb5, sum3_5);

        // the following part controls temporary CCC when <hold> signal is detected
        ///*

        switch (cocontr_state_)
        {
        case cocontr_idle:
            lawVive_.setElbowCutoffFrequency(0.1); // hardcoded
            if (emgElb3 < temp_c_emgTh_[2])
            {
                currStateDuration++; // stay idle
            }
            else if (emgElb3 >= temp_c_emgTh_[2])
            {
                cocontr_state_ = cocontr_first_high; // Start first contraction
                printf("state switch: cocontr_idle -> cocontr_first_high\n\n");
                currStateDuration = 0;
            }
            break;

        case cocontr_first_high:
            if (emgElb3 < temp_c_emgTh_[2])
            {
                if (currStateDuration < contractMinDuration) // Contraction was too short
                {
                    cocontr_state_ = cocontr_idle; // Go back to neutral state
                    currStateDuration = 0;
                    printf("state switch: cocontr_first_high -> cocontr_idle, contraction too short\n\n");
                }
                else if (currStateDuration >= contractMinDuration)
                {
                    cocontr_state_ = cocontr_low_again; // Start first release
                    currStateDuration = 0;
                    printf("state switch: cocontr_first_high -> cocontr_low_again\n\n");
                }
            }
            else if (emgElb3 >= temp_c_emgTh_[2])
            {

                if (currStateDuration > contractMaxDuration) // Contraction is too long for short signal
                {
                    cocontr_state_ = cocontr_hold; // Go to "held contraction" state
                    currStateDuration = 0;
                    printf("state switch: cocontr_first_high -> cocontr_hold\n\n");
                    printf("----\ncocontr_hold detected\n\n");
                    temp_c_emgTh_[2] -= emgTh_decay_;    // make sure that holding is easier for user
                    lawVive_.setElbowCutoffFrequency(0); // turn control into CCC
                    // lawVive_.setElbowControlGain(-lawVive_.getElbowGain()); // switch to CECC

                    robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
                }
                else if (currStateDuration <= contractMaxDuration)
                {
                    currStateDuration++;
                }
            }
            break;

        case cocontr_hold:
            if (emgElb3 < temp_c_emgTh_[2])
            {
                // Go back to neutral state, reset all necessary parameters
                cocontr_state_ = cocontr_idle;
                currStateDuration = 0;
                printf("state switch: cocontr_hold -> cocontr_idle\n\n");
                printf("----\ndetected: cocontr_hold released\n\n");
                temp_c_emgTh_ = c_emgTh;
                lawVive_.setElbowCutoffFrequency(0.1);
                // you could furthermore update the reference position of the elbow joint to immediately stop movement
                // see setinitialrollreference() in lawvive.cpp (not yet implemented)
                // no update of reference position here is totally fine in practice, as CCC for small movements
                // and even leading to a smother movement when stopping
            }
            else if (emgElb3 >= temp_c_emgTh_[2])
            {
                printf("no state switch, keep holding tight\n\n");
                // you could also set fc to zero here again every loop cycle
                // emg_threshold_= emg_threshold_* emg_threshold_decay_;
                temp_c_emgTh_[2] = (temp_c_emgTh_[2] - emgTh_min_) * 0.93 + emgTh_min_; // make sure that holding is easier for user
                currStateDuration++;
            }
            break;

        case cocontr_low_again:
            if (emgElb3 < temp_c_emgTh_[2])
            {
                if (currStateDuration > releaseMaxDuration)
                {                                  // Release is long enough not to expect short-short
                    cocontr_state_ = cocontr_idle; // Go back to neutral state
                    currStateDuration = 0;
                    printf("state switch: cocontr_low_again -> cocontr_idle\n\n");
                    printf("----\ndetected: cocontr short\n\n");
                    // robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
                    // muted to avoid confusing christophe
                }
                else if (currStateDuration <= releaseMaxDuration)
                {
                    currStateDuration++;
                }
            }
            break;
        default:
            cocontr_state_ = cocontr_idle;
            currStateDuration = 0;
            temp_c_emgTh_ = c_emgTh;
            break;
        }
    }
}

void CEAC_2Dof_Chris::processWristMotion(int16_t emgWrs4, int16_t emgWrs6, int16_t wristButtonsLevel)
{
    // This function contains a state machine to switch between different modes when controlling the prosthesis with posture
    // inputs are EMG signals (emgWrs4, emgWrs6) for wrist state switch.
    // contrary to processHandMotion, this state machine uses states on highest level and EMG signals on the level below.
    
    // declaration of local variables

    // Valid duration ranges for contraction and release phases
    const int contractMinDuration = 80 / 40;  // 50 / 25
    const int contractMaxDuration = 240 / 40; // 200 / 25
    const int releaseMinDuration = 80 / 40;   // 50 / 25
    const int releaseMaxDuration = 320 / 40;  // 200 / 25
    // Current state in state machine detecting multiple contractions
    static int currState = 0;
    static int currStateDuration = 0; // Duration of current state
    
    //////////////////////////////////////////////////////
    // CONTRACTION STATE MACHINE

    // current states to be switched:
    // wrist (wristState): (CEAC <-> STAB) via

    if (robot_->btn2)
    { // CEAC Mode
        // emgWrs4 is contracting
        int sum4_6 = emgWrs4 + emgWrs6;
        printf("EMG4: %i      EMG6: %i      EMG4_6 %i", emgWrs4, emgWrs6, sum4_6);

        // the following part controls temporary CCC when <hold> signal is detected
        ///*

        switch (cocontr_state_)
        {
        case cocontr_idle:
            if (emgWrs4 < temp_c_emgTh_[3])
            {
                currStateDuration++; // stay idle
            }
            else if (emgWrs4 >= temp_c_emgTh_[3])
            {
                cocontr_state_ = cocontr_first_high; // Start first contraction
                printf("state switch: cocontr_idle -> cocontr_first_high\n\n");
                currStateDuration = 0;
            }
            break;

        case cocontr_first_high:
            if (emgWrs4 < temp_c_emgTh_[3])
            {
                if (currStateDuration < contractMinDuration) // Contraction was too short
                {
                    cocontr_state_ = cocontr_idle; // Go back to neutral state
                    currStateDuration = 0;
                    printf("state switch: cocontr_first_high -> cocontr_idle, contraction too short\n\n");
                }
                else if (currStateDuration >= contractMinDuration)
                {
                    cocontr_state_ = cocontr_low_again; // Start first release
                    currStateDuration = 0;
                    printf("state switch: cocontr_first_high -> cocontr_low_again\n\n");
                }
            }
            else if (emgWrs4 >= temp_c_emgTh_[3])
            {

                if (currStateDuration > contractMaxDuration) // Contraction is too long for short signal
                {
                    cocontr_state_ = cocontr_hold; // Go to "held contraction" state
                    currStateDuration = 0;
                    printf("state switch: cocontr_first_high -> cocontr_hold\n\n");
                    printf("----\ncocontr_hold detected\n\n");
                    robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
                    temp_c_emgTh_[3] -= emgTh_decay_;    // make sure that holding is easier for user
                }
                else if (currStateDuration <= contractMaxDuration)
                {
                    currStateDuration++;
                }
            }
            break;

        case cocontr_hold:
            if (emgWrs4 < temp_c_emgTh_[3])
            {
                // Go back to neutral state, reset all necessary parameters
                cocontr_state_ = cocontr_idle;
                currStateDuration = 0;
                printf("state switch: cocontr_hold -> cocontr_idle\n\n");
                printf("----\ndetected: cocontr_hold released\n\n");
                temp_c_emgTh_ = c_emgTh;
                // 
            }
            else if (emgWrs4 >= temp_c_emgTh_[3])
            {
                printf("no state switch, keep holding tight\n\n");
                // you could also set fc to zero here again every loop cycle
                // emg_threshold_= emg_threshold_* emg_threshold_decay_;
                temp_c_emgTh_[2] = (temp_c_emgTh_[2] - emgTh_min_) * 0.93 + emgTh_min_; // make sure that holding is easier for user
                currStateDuration++;
            }
            break;

        case cocontr_low_again:
            if (emgWrs4 < temp_c_emgTh_[3])
            {
                if (currStateDuration > releaseMaxDuration)
                {                                  // Release is long enough not to expect short-short
                    cocontr_state_ = cocontr_idle; // Go back to neutral state
                    currStateDuration = 0;
                    printf("state switch: cocontr_low_again -> cocontr_idle\n\n");
                    printf("----\ndetected: cocontr short\n\n");
                    robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
                    // switch wrist mode
                    if (wrist_mode_ == wrist_mode_CEAC)
                    {
                        wrist_mode_ = wrist_mode_STAB;
                    }
                    else if (wrist_mode_ == wrist_mode_STAB)
                    {
                        wrist_mode_ = wrist_mode_CEAC;
                        // set new reference
                        euler_ref_CEAC_hand_[0] = euler_hand_[0];
                        printf("Set new ref orientation of hand: %.2f \n", euler_ref_CEAC_hand_[0]);
                    }
                }
                else if (currStateDuration <= releaseMaxDuration)
                {
                    currStateDuration++;
                }
            }
            break;
        default:
            cocontr_state_ = cocontr_idle;
            currStateDuration = 0;
            temp_c_emgTh_ = c_emgTh;
            break;
        }
    }
}

void CEAC_2Dof_Chris::processHandMotion(uint16_t emgBiceps, uint16_t emgTriceps, int16_t wristButtonsLevel)
{
    // Thresholds for analog output corresponding to wrist buttons
    const int16_t wristButtonsTh1 = 9000;  // Blue
    const int16_t wristButtonsTh2 = 17000; // White
    const int16_t wristButtonsTh3 = 25000; // Red
    // N.B.: All durations are given in number of timesteps (ms divided by loop period)
    // Required duration of grip change phase
    const int gripChangeTh = 600 / 40;
    // Required duration of button press to stop loop
    const int loopStopTh = 800 / 40;

    // Valid duration ranges for contraction and release phases
    const int contractMinDuration = 80 / 40;  // 50 / 25
    const int contractMaxDuration = 240 / 40; // 200 / 25
    const int releaseMinDuration = 80 / 40;   // 50 / 25
    const int releaseMaxDuration = 320 / 40;  // 200 / 25
    // Current state in state machine detecting multiple contractions
    static int currState = 0;
    static int currStateDuration = 0; // Duration of current state

    // Index of current grip pattern
    static int globalCurrentGrip = 2;   // 0-3: which element in the global set of four grips. -1: current grip is from a profile
    static int profileCurrentGrip = -1; // 0-1: which element in the grip profile. -1: current grip is from global set
    // Currently active task-specific grip profile, among three available
    static std::array<TaskaHand::GRIP, 2> gripProfile = c_gripProfileBottle;
    // CEAC_2Dof_Chris program begins with hand grip pattern set to TriAlt, ready for bottle task

    static bool b_isGripChanging = false; // Is the hand currently moving to change grip pattern
    static int gripChangeDuration = 0;    // Duration of current grip change phase
    static bool prevBtnPress = false;     // Short-term memory of button binary state (pressed or released)
    static int btnPressDuration = 0;      // Duration of current button press

    if (b_isGripChanging)
    { // Grip change phase ongoing
        // Hand is not responsive to buttons nor contractions during this phase
        if (gripChangeDuration < gripChangeTh)
        {
            gripChangeDuration++;
        }
        else
        {
            gripChangeDuration = 0;
            b_isGripChanging = false;
        }
    }
    else
    {
        // WRIST BUTTONS
        if (wristButtonsLevel > wristButtonsTh1)
        {
            prevBtnPress = true;
            btnPressDuration++;
            if (btnPressDuration == 1)
            { // Button press just starting
                if (wristButtonsLevel > wristButtonsTh3)
                { // Red: carry bottles
                    gripProfile = c_gripProfileBottle;
                    robot_->user_feedback.leds->set(LedStrip::red, 10);
                }
                else if (wristButtonsLevel > wristButtonsTh2)
                { // White: stack cups
                    gripProfile = c_gripProfileCup;
                    robot_->user_feedback.leds->set(LedStrip::white, 10);
                }
                else
                { // Blue: clean sweep
                    gripProfile = c_gripProfileSweep;
                    robot_->user_feedback.leds->set(LedStrip::blue, 10);
                }
                // Grip profile is updated but grip will not change until button release
            }
            else if (btnPressDuration == loopStopTh)
            {
                robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
            }
        }
        else
        {
            if (prevBtnPress)
            { // Button just released
                // Effects triggered by wrist buttons happen on release, not on press
                if (btnPressDuration < loopStopTh)
                {
                    // Change grip pattern to current profile's first item
                    profileCurrentGrip = 0;
                    globalCurrentGrip = -1;
                    robot_->joints.hand_taska->setGripPattern(gripProfile[0]);
                    b_isGripChanging = true;
                    robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
                }
                else
                {
                    std::cout << "Stopped by long button press" << std::endl;
                    MenuBackend::broker.handle_input("stop");
                }
                btnPressDuration = 0;
            }
            else
            {
                //////////////////////////////////////////////////////
                // CONTRACTION STATE MACHINE
                // Biceps is contracting
                if (emgBiceps > c_emgTh[0] && emgBiceps > emgTriceps) {
                    switch (currState) {
                    case 0:  // Neutral state
                        currState = 11;  // Start first contraction
                        currStateDuration = 1;
                        break;
                    case 11: case 12: case 13:  // Contraction ongoing (first, second or third)
                        if (currStateDuration > contractMaxDuration) {  // Contraction is too long
                            currState = 19;  // Go to "held contraction" state
                        } else {
                            currStateDuration++;  // Increase current contraction duration
                        }
                        break;
                    case 01: case 02:  // Release just stopped (first or second)
                        if (currStateDuration < releaseMinDuration) {  // Release was too short
                            currState = 0;  // Go back to neutral state
                            currStateDuration = 0;
                        } else {
                            currStateDuration = 1;  // Start next contraction
                            currState = (currState == 01 ? 12 : 13);
                        }
                        break;
                    case 19:  // Held contraction
                        // Hand closes more slowly for accuracy-oriented grip patterns
                        if (globalCurrentGrip > 1 || gripProfile == c_gripProfileSweep) {
                            // Medium or low closing speed depending on EMG intensity
                            uint16_t intensity = 1 + 4 * (emgBiceps > c_emgTh[0] * 2);
                            robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 2, intensity);
                        } else {
                            // Close as fast as possible
                            robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 2, 9);
                        }
                        break;
                    default:
                        currState = 0;
                        currStateDuration = 0;
                        break;
                    }
                // Triceps is contracting
                }else if (emgTriceps > c_emgTh[1] && emgTriceps > emgBiceps) {
                    switch (currState) {
                    case 0:  // Neutral state
                        currState = 21;  // Start first contraction
                        currStateDuration = 1;
                        break;
                    case 21: case 22: case 23:  // Contraction ongoing (first, second or third)
                        if (currStateDuration > contractMaxDuration) {
                            currState = 29;  // Go to "held contraction" state
                        } else {
                            currStateDuration++;
                        }
                        break;
                    case 04: case 05:  // Release just stopped (first or second)
                        if (currStateDuration < releaseMinDuration) {  // Release was too short
                            currState = 0;  // Go back to neutral state
                            currStateDuration = 0;
                        } else {
                            currStateDuration = 1;  // Start next contraction
                            currState = (currState == 04 ? 22 : 23);
                        }
                        break;
                    case 29:  // Held contraction
                        // Hand opens more slowly for accuracy-oriented grip patterns
                        if (globalCurrentGrip > 1 || gripProfile == c_gripProfileSweep) {
                            uint16_t intensity = 1 + 4 * (emgTriceps > c_emgTh[1] * 2);
                            robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 1, intensity);
                        } else {
                            robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 1, 9);
                        }
                        break;
                    default:
                        currState = 0;
                        currStateDuration = 0;
                        break;
                    }
                // No contraction
                }else if (emgTriceps > c_emgTh[1] && emgTriceps > emgBiceps) {
                    switch (currState) {
                    case 0:  // Neutral state
                        currState = 21;  // Start first contraction
                        currStateDuration = 1;
                        break;
                    case 21: case 22: case 23:  // Contraction ongoing (first, second or third)
                        if (currStateDuration > contractMaxDuration) {
                            currState = 29;  // Go to "held contraction" state
                        } else {
                            currStateDuration++;
                        }
                        break;
                    case 04: case 05:  // Release just stopped (first or second)
                        if (currStateDuration < releaseMinDuration) {  // Release was too short
                            currState = 0;  // Go back to neutral state
                            currStateDuration = 0;
                        } else {
                            currStateDuration = 1;  // Start next contraction
                            currState = (currState == 04 ? 22 : 23);
                        }
                        break;
                    case 29:  // Held contraction
                        // Hand opens more slowly for accuracy-oriented grip patterns
                        if (globalCurrentGrip > 1 || gripProfile == c_gripProfileSweep) {
                            uint16_t intensity = 1 + 4 * (emgTriceps > c_emgTh[1] * 2);
                            robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 1, intensity);
                        } else {
                            robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 1, 9);
                        }
                        break;
                    default:
                        currState = 0;
                        currStateDuration = 0;
                        break;
                    }
                // No contraction
                } else if (emgBiceps < c_emgTh[0] && emgTriceps < c_emgTh[1]) {
                    switch (currState) {
                    case 19: case 29:  // Held contraction just stopped
                        currState = 0;  // Go back to neutral state
                        currStateDuration = 0;
                        robot_->joints.hand_taska->makeContraction(TaskaHand::STOP);
                        break;
                    case 11: case 12: case 21: case 22:  // case 13: case 23:  // Contraction just stopped (first, second or third)
                        // $SM Triple disabled
                        if (currStateDuration < contractMinDuration) {  // Contraction was too short
                            currState = 0;  // Go back to neutral state
                            currStateDuration = 0;
                        } else {
                            currStateDuration = 1;  // Start first release
                            // Transition rule: 11-12-13 => 01, 02, 03 and 21-22-23 => 04, 05, 06
                            currState -= (currState > 20 ? 17 : 10);
                        }
                        break;
                    case 01: case 04:  // First release ongoing
                        if (currStateDuration > releaseMaxDuration) {  // Release is too long
                            currState = 0;  // Go back to neutral state
                            currStateDuration = 0;
                        } else {
                            currStateDuration++;
                        }
                        break;
                    case 02: case 05:  // Second release ongoing
                        if (currStateDuration > releaseMaxDuration) {  // Not followed by third contraction
                            int defaultGrip = (2 * currState - 4) / 3;  // Grip 0 for biceps (02), grip 2 for triceps (05)
                            globalCurrentGrip = (globalCurrentGrip == defaultGrip) ? (defaultGrip + 1) : defaultGrip;
                            profileCurrentGrip = -1;
                            changeGripPattern(c_gripGlobalSet[globalCurrentGrip]);
                            b_isGripChanging = true;
                            robot_->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
                            currState = 0;
                            currStateDuration = 0;
                        } else {
                            currStateDuration++;
                        }
                        break;
                    // $SM disabled triple
                    /* case 03: case 06:  // Third release ongoing (03 biceps, 06 triceps)
                        // 0 becomes 1; -1 and 1 become 0
                        profileCurrentGrip = 1 - profileCurrentGrip * profileCurrentGrip;
                        globalCurrentGrip = -1;
                        robot_->joints.hand_taska->setGripPattern(gripProfile[profileCurrentGrip]));
                        b_isGripChanging = true;
                        robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
                        currState = 0;
                        currStateDuration = 0;
                        break;*/
                    default:
                        currState = 0;
                        currStateDuration = 0;
                        break;
                    }
                }

                //////////////////////////////////////////////////////
            }
            prevBtnPress = false;
        }
    }
}

void CEAC_2Dof_Chris::changeGripPattern(TaskaHand::GRIP grip)
{
    updateColorCode(grip);
    robot_->joints.hand_taska->setGripPattern(grip);
}

void CEAC_2Dof_Chris::updateColorCode(TaskaHand::GRIP grip)
{
    std::map<TaskaHand::GRIP, LedStrip::color>::const_iterator keyVal = c_gripColorMap.find(grip);
    // White is default color if grip is not in global set
    LedStrip::color col = (keyVal == c_gripColorMap.end() ? LedStrip::white : keyVal->second);
    robot_->user_feedback.leds->set(col, 10);
}

void CEAC_2Dof_Chris::readAllADC() // Optimized function to read all 8 electrodes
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
    const uint16_t config_global = ADS1015_REG_CONFIG_CQUE_NONE |    // Disable comparator (default)
                                   ADS1015_REG_CONFIG_CLAT_NONLAT |  // Non-latching (default)
                                   ADS1015_REG_CONFIG_CPOL_ACTVLOW | // Alert/Rdy active low (default)
                                   ADS1015_REG_CONFIG_CMODE_TRAD |   // Traditional comparator (default)
                                   ADS1015_REG_CONFIG_DR_3300SPS |   // 3300 samples per second (ie 860sps for ADS1115)
                                   ADS1015_REG_CONFIG_MODE_SINGLE |  // Single-shot mode (default)
                                   robot_->sensors.adc0->getGain() | // Set PGA/voltage range
                                   ADS1015_REG_CONFIG_OS_SINGLE;     // Set 'start single-conversion' bit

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
    for (int i = 0; i < c_nElectrodes; i++)
    {
        if (emgValues_[i] > 60000)
        {
            emgValues_[i] = 0;
        }
    }
}

void CEAC_2Dof_Chris::processTouch() // Try to use capacitive sensors to trigger actions
{
    static int etatCourant = 0;
    static int cntTouch_ = 0;
    static int previous = 0;
    int keyStatus = robot_->sensors.touchsensor->readKeyStatus();

    switch (etatCourant)
    {
    case 0:
        cntTouch_ = 0;
        previous = 0;
        if (keyStatus == 8)
            etatCourant = 1;
        else if (keyStatus == 2)
            etatCourant = 5;
        else if (keyStatus == 1)
            etatCourant = 9;
        else if (keyStatus == 4)
            etatCourant = 13;
        break;
    case 1:
        if (keyStatus == 10)
            etatCourant = 2;
        else if (keyStatus != 8)
            etatCourant = 17;
        previous = 8;
        break;
    case 2:
        if (keyStatus == 2)
            etatCourant = 3;
        else if (keyStatus != 10)
            etatCourant = 0;
        break;
    case 3:
        if (keyStatus == 0)
        {
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            robot_->joints.hand_quantum->makeContraction(QuantumHand::CO_CONTRACTION);
            etatCourant = 0;
        }
        else if (keyStatus != 2)
            etatCourant = 0;
        break;
    case 4:
        if (keyStatus == 0)
        {
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            etatCourant = 0;
        }
        else if (keyStatus != 4)
            etatCourant = 0;
        break;
    case 5:
        if (keyStatus == 10)
            etatCourant = 6;
        else if (keyStatus != 2)
            etatCourant = 17;
        previous = 2;
        break;
    case 6:
        if (keyStatus == 8)
            etatCourant = 7;
        else if (keyStatus != 10)
            etatCourant = 0;
        break;
    case 7:
        if (keyStatus == 0)
        {
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            robot_->joints.hand_quantum->makeContraction(QuantumHand::DOUBLE_CONTRACTION);
            etatCourant = 0;
        }
        else if (keyStatus != 8)
            etatCourant = 0;
        break;
    case 8:
        if (keyStatus == 0)
        {
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            etatCourant = 0;
        }
        else if (keyStatus != 1)
            etatCourant = 0;
        break;
    case 9:
        if (keyStatus == 5)
            etatCourant = 10;
        else if (keyStatus != 1)
            etatCourant = 17;
        previous = 1;
        break;
    case 10:
        if (keyStatus == 4)
            etatCourant = 11;
        else if (keyStatus != 5)
            etatCourant = 0;
        break;
    case 11:
        if (keyStatus == 0)
        {
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            robot_->joints.hand_quantum->makeContraction(QuantumHand::TRIPLE_CONTRACTION);
            etatCourant = 0;
        }
        else if (keyStatus != 4)
            etatCourant = 0;
        break;
    case 12:
        if (keyStatus == 0)
        {
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            etatCourant = 0;
        }
        else if (keyStatus != 2)
            etatCourant = 0;
        break;
    case 13:
        if (keyStatus == 5)
            etatCourant = 14;
        else if (keyStatus != 4)
            etatCourant = 17;
        previous = 4;
        break;
    case 14:
        if (keyStatus == 1)
            etatCourant = 15;
        else if (keyStatus != 5)
            etatCourant = 0;
        break;
    case 15:
        if (keyStatus == 0)
        {
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            etatCourant = 0;
        }
        else if (keyStatus != 1)
            etatCourant = 0;
        break;
    case 16:
        if (keyStatus == 0)
        {
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            etatCourant = 0;
        }
        else if (keyStatus != 8)
            etatCourant = 0;
        break;
    case 17:
        if (cntTouch_ > 15)
        {
            etatCourant = 0;
        }
        else
        {
            if (keyStatus == 1 && previous == 2)
            {
                etatCourant = 8;
            }
            else if (keyStatus == 2 && previous == 1)
            {
                etatCourant = 12;
            }
            else if (keyStatus == 4 && previous == 8)
            {
                etatCourant = 4;
            }
            else if (keyStatus == 8 && previous == 4)
            {
                etatCourant = 16;
            }
            else if (keyStatus == 0)
            {
                cntTouch_++;
            }
            else
            {
                etatCourant = 0;
            }
        }
        break;
    }
}

void CEAC_2Dof_Chris::changeTouch() // Activate or deactivate the use of capacitive sensors
{
    useTouchSensor_ = !useTouchSensor_;
    if (useTouchSensor_)
    {
        std::cout << "Tactile mode is now activated" << std::endl;
    }
    else
    {
        std::cout << "Tactile mode is now de-activated" << std::endl;
    }
}
void CEAC_2Dof_Chris::LowPassFilter(double cutoffFrequency, double input, double &output)
{
    // Ensure exec_time is in seconds
    // exec_time is set constant, dangerous...
    // Simple first-order low-pass filter
    const double tau = 1.0 / (2.0 * M_PI * cutoffFrequency); // Time constant
    const double alpha = samplingPeriod / (tau + samplingPeriod);
    output = alpha * input + (1.0 - alpha) * output;
}
void CEAC_2Dof_Chris::quat_to_euler(const double *quat, double *euler)
{
    euler[0] = (180.0 / M_PI) * atan2(2.0 * (quat[0] * quat[1] + quat[2] * quat[3]), 1.0 - 2.0 * (quat[1] * quat[1] + quat[2] * quat[2]));
    euler[1] = (180.0 / M_PI) * asin(2.0 * (quat[0] * quat[2] - quat[3] * quat[1]));
    euler[2] = (180.0 / M_PI) * atan2(2.0 * (quat[0] * quat[3] + quat[1] * quat[2]), 1.0 - 2.0 * (quat[2] * quat[2] + quat[3] * quat[3]));
}