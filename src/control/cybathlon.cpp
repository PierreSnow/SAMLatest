#include "cybathlon.h"
#include "ui/visual/ledstrip.h"
#include "utils/check_ptr.h"
#include <filesystem>

Cybathlon::Cybathlon(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Cybathlon", c_period / 1000.)
    , robot_(robot)
{
    if (!(check_ptr(robot_->joints.elbow_flexion, robot_->joints.hand_taska, robot_->sensors.ng_imu) &&
          check_ptr(robot_->joints.wrist_pronation)) ||
        robot_->joints.elbow_flexion->address() != 0x83) {
        throw std::runtime_error("Cybathlon prototype is missing components");
    }

    _menu->set_description("Cybathlon");
    _menu->set_code("cyb");
    _menu->add_item(robot_->joints.elbow_flexion->menu());
    _menu->add_item(robot_->joints.wrist_pronation->menu());
    _menu->add_item(robot_->joints.hand_taska->menu());
    _menu->add_item("short", "Set threshold gain for shortcut", [this](std::string arg) { shortcutGain_ = std::stod(arg); });
    _menu->add_item("seq", "Toggle grip sequence", [this](std::string arg) { gripSeq_ = (gripSeq_ == c_gripSeqFast ? c_gripSeqShow : c_gripSeqFast); });
    _menu->add_item("init", "Initialize NG IMU", [this](std::string) { this->initIMU(); });

    lawImu_.setParams(4., 3.);

    if (c_useLedMatrix) {
        // 8x4 matrix + 10-LED bracelet + 1 "mock" Led to avoid edge effects
        robot_->user_feedback.leds->setLedCount(32 + 10 + 1);
        robot_->user_feedback.leds->set(LedStrip::none);
    }

    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        emgValues_[i] = 0;
    }
}

Cybathlon::~Cybathlon()
{   
    stop_and_join();
}

void Cybathlon::cleanup()
{
    robot_->joints.elbow_flexion->forward(0);
    elbowState_ = SAM::Joints::STOP;

    robot_->joints.wrist_pronation->forward(0);
    pronosupState_ = SAM::Joints::STOP;

    robot_->joints.hand_taska->makeContraction(TaskaHand::STOP);
    handState_ = SAM::Joints::STOP;

    if (c_useLedMatrix) {
        robot_->user_feedback.leds->setRange(LedStrip::none, 0, 32);  // Turn off matrix
    }
    robot_->user_feedback.leds->setBracelet(LedStrip::white);  // Restore default bracelet color
    file_.close();
}

bool Cybathlon::setup()
{
    if (!robot_->joints.hand_taska->isConnected()) {
        robot_->joints.hand_taska->connect(TaskaHand::c_TaskaRight);
    }

    if (!robot_->joints.elbow_flexion->is_calibrated())
        robot_->joints.elbow_flexion->calibrate();

    // Cybathlon program begins at start of "fast tactic" grip sequence,
    // with grip ready for first task
    gripSeqIndex_ = 0;
    changeGripPattern(gripSeq_[0]);

    // Record myo data in txt file
    std::string filename = "myo_cybathlon_",
                extension = ".txt",
                suffix, path;
    int cntfile_ = 0;
    do {
        ++cntfile_;
        suffix = "_" + std::to_string(cntfile_);
        path = filename + suffix + extension;
    } while (std::filesystem::exists(path));
    file_ = std::ofstream(path);
    if (!file_.good()) {
        critical() << "Failed to open" << (path);
        return false;
    }

    robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
    startTime_ = clock::now();
    return true;
}

void Cybathlon::loop(double dt, clock::time_point time)
{
    static double tmpEmgFilt[SAM::Sensors::c_nElectrodes] = {0.};
    static uint16_t tmpEmg[SAM::Sensors::c_nElectrodes][c_filterOrder + 1] = { {0} },
                    emgFilt[SAM::Sensors::c_nElectrodes] = {0};
    static bool b_isWristLocked = false;

    double timeWithDelta = std::chrono::duration_cast<std::chrono::milliseconds>(time - startTime_).count();

    // #### PROCESS EMG
    // Update short-term memory
    prevEmgBicTric_[0] = emgValues_[0];
    prevEmgBicTric_[1] = emgValues_[1];
    // Read from ADCs
    std::vector<uint32_t> emgLevels(SAM::Sensors::c_nElectrodes, 0);
    robot_->sensors.readEmgChannels(emgValues_);
    // Apply filtering
    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        for (int j = c_filterOrder; j > 0; j--) {
            tmpEmg[i][j] = tmpEmg[i][j - 1];
        }
        tmpEmg[i][0] = emgValues_[i];

        tmpEmgFilt[i] = 0.;
    }
    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        for (int j = 0; j < c_filterOrder + 1; j++) {
            tmpEmgFilt[i] = tmpEmgFilt[i] + static_cast<double>(tmpEmg[i][j]) * c_filterCoef[j];
        }
        emgFilt[i] = static_cast<uint16_t>(tmpEmgFilt[i]);
    }
    if (c_applyEmgFilter) {
        for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
            emgValues_[i] = emgFilt[i];
            // 4-level scale relative to corresponding threshold
            emgLevels[i] = std::min(4, (4 * emgValues_[i]) / c_emgTh[i]); 
        }
    }

    // #### ACTUATORS
    activationStr_ = "";
    // The channel labeled "EMGn" corresponds to emgValues_[n-1]
    // Hand control: EMG1 (biceps) and EMG2 (triceps)
    int16_t wristButtonsValue = robot_->sensors.adc0->readADC_SingleEnded(0);
    // ### HAND CONTROL
    processHandMotion(emgValues_[0], emgValues_[1], wristButtonsValue);

    // ### ELBOW CONTROL: EMG3 & EMG5
    // ## EMG3
    if (emgValues_[2] > c_emgTh[2] &&               // Threshold
        emgValues_[4] < emgValues_[2] &&            // Margin to antagonist site
        !(b_elbowPriority_ &&
          !(emgValues_[3] < emgValues_[2] + 500 &&  // Margins to nearby sites
            emgValues_[5] < emgValues_[2] + 500))) {
        activationStr_ += "2";
        if (elbowState_ != SAM::Joints::SUPIN_FLEX_OPEN) {  // Flexion
            robot_->joints.elbow_flexion->set_velocity_safe(32.);
            elbowState_ = SAM::Joints::SUPIN_FLEX_OPEN;
            if (b_elbowPriority_) {
                b_isWristLocked = true;
            }
        }
    }
    // ## EMG5
    else if (emgValues_[4] > c_emgTh[4] &&
             emgValues_[2] < emgValues_[4] &&
             !(b_elbowPriority_ &&
               !(emgValues_[3] < emgValues_[4] - 500 &&
                 emgValues_[5] < emgValues_[4]))) {
        activationStr_ += "4";
        if (elbowState_ != SAM::Joints::PRONAT_EXTEND_CLOSE) {  // Extension
            robot_->joints.elbow_flexion->set_velocity_safe(-32.);
            elbowState_ = SAM::Joints::PRONAT_EXTEND_CLOSE;
            if (b_elbowPriority_) {
                b_isWristLocked = true;
            }
        }
    }
    // ## Stop elbow
    else if (elbowState_ != SAM::Joints::STOP) {
        robot_->joints.elbow_flexion->set_velocity_safe(0);
        elbowState_ = SAM::Joints::STOP;
        b_isWristLocked = false;
    }

    // ### WRIST CONTROL: IMU-based (CCC) OR EMG-based (channels 4 & 6)
    // Toggle mode
    if (b_toggleCccNext_) {
        b_toggleCccNext_ = false;
        if (b_isWristCccActive_) {
            robot_->joints.wrist_pronation->forward(0);
            pronosupState_ = SAM::Joints::STOP;
        } else {
            tareImu();
        }
        b_isWristCccActive_ = !b_isWristCccActive_;
    }

    // ## CCC MODE
    if (b_isWristCccActive_) {
        // # Compute measured IMU orientation offset
        getQuat();
        lawImu_.computeDiffMat(quatForearm_);
        lawImu_.computeJointAngles();
        lawImu_.computeJointVelocities();
        double pronoSupVel = lawImu_.getDof1Vel();
        // Without encoder, only feed-forward motor commands are available
        uint8_t absVel = static_cast<uint8_t>(std::min(127., abs(pronoSupVel) * c_velPronoSupGain));
        if (pronoSupVel < 0) {  // Pronation
            robot_->joints.wrist_pronation->backward(absVel);
            pronosupState_ = SAM::Joints::PRONAT_EXTEND_CLOSE;
        } else {                // Supination
            robot_->joints.wrist_pronation->forward(absVel);
            pronosupState_ = (pronoSupVel == 0 ? SAM::Joints::STOP : SAM::Joints::SUPIN_FLEX_OPEN);
        }
    // ## EMG-BASED
    } else {
        // # PRONO-SUPINATION
        // EMG6
        if (emgValues_[5] > c_emgTh[5] &&
            emgValues_[3] < emgValues_[5] - 500 &&
            !(b_elbowPriority_ &&
              !(emgValues_[2] < emgValues_[5] &&
                emgValues_[4] < emgValues_[5]))) {
            activationStr_ += "5";
            if (!b_isWristLocked && pronosupState_ != SAM::Joints::SUPIN_FLEX_OPEN) {  // Supination
                robot_->joints.wrist_pronation->forward(127);  // ~ 100°/s
                pronosupState_ = SAM::Joints::SUPIN_FLEX_OPEN;
            }
        }
        // EMG4
        else if (emgValues_[3] > c_emgTh[3] &&
                 emgValues_[5] < emgValues_[3] - 500 &&
                 !(b_elbowPriority_ &&
                   !(emgValues_[2] < emgValues_[3] &&
                     emgValues_[4] < emgValues_[3]))) {
            activationStr_ += "3";
            if (!b_isWristLocked && pronosupState_ != SAM::Joints::PRONAT_EXTEND_CLOSE) {  // Pronation
                robot_->joints.wrist_pronation->backward(127);
                pronosupState_ = SAM::Joints::PRONAT_EXTEND_CLOSE;
            }
        }
        // Stop prono-supination
        else if (pronosupState_ != SAM::Joints::STOP) {
            robot_->joints.wrist_pronation->forward(0);
            pronosupState_ = SAM::Joints::STOP;
        }
    }

    // Publish EMG values with MQTT
    std::string payload = "";
    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        payload += std::to_string(emgValues_[i]) + ",";
    }
    _mqtt.publish("sam/emg/values1to8", payload);
    _mqtt.publish("sam/emg/act", activationStr_);
    std::replace(payload.begin(), payload.end(), ',', '\t');
    std::cout << payload << std::endl;
    //std::cout << emgValues_[0] - prevEmgBicTric_[0] << " | " << emgValues_[1] - prevEmgBicTric_[1] << std::endl;

    // #### UPDATE LEDS
    updateLeds(emgLevels);

    // #### SAVE DATA IN FILE
    file_ << timeWithDelta;
    for (int iEmg = 0; iEmg < 6; iEmg++)
        file_ << "\t" << tmpEmg[iEmg][0];
    file_ << "\t" << wristButtonsValue << "\t" << b_isWristCccActive_;
    for (int iEmg = 0; iEmg < 6; iEmg++)
        file_ << "\t" << emgFilt[iEmg];
    file_ << "\t" << c_applyEmgFilter << std::endl;
}

void Cybathlon::processHandMotion(uint16_t emgBiceps, uint16_t emgTriceps, int16_t wristButtonsLevel)
{
    // Thresholds for analog input connected to wrist buttons
    const int16_t wristButtonsThBlue = 8000,
                  wristButtonsThWhite = 15000,
                  wristButtonsThRed = 23000;
    // N.B.: All durations are given in number of timesteps (ms divided by loop period)
    // Required duration of specific events
    const int longPressTh = 800 / c_period,   // Long button press // J#2 À l'envers de la plus haute confidentialité
              gripChangeTh = 600 / c_period;  // Grip change phase
    // Valid duration ranges for contraction and release phases
    const int contractMinDuration = 80 / c_period,
              contractMaxDuration = 240 / c_period,
              releaseMinDuration = 80 / c_period,
              releaseMaxDurationBic = 120 / c_period,
              releaseMaxDurationTric = 240 / c_period;

    // Current durations of specific events
    static int currStateDuration = 0,   // Ongoing state in contraction detection machine
               btnPressDuration = 0,    // Duration of current button press
               gripChangeDuration = 0;  // Ongoing grip change phase

    static bool b_prevBtnPress = false,    // Short-term memory of button binary state (pressed or released)
                b_isGripChanging = false;  // Is the hand currently ongoing a grip change
    static ButtonColor btnColor = NONE;
    // Current state in contraction detection machine
    static HandMachineState currState = NEUTRAL;
    // Hand control
    static uint16_t handIntensity = 0;

    bool b_triggerShortcut = false;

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
            b_prevBtnPress = true;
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
            if (b_prevBtnPress) {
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
                        robot_->user_feedback.buzzer->makeNoise((b_isLooping ? Buzzer::SHORT_DOUBLE : Buzzer::SHORT_BUZZ));
                        break;
                    case BLUE:
                        b_heldContractShortcut_ = !b_heldContractShortcut_;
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
                        if (robot_->joints.hand_taska->isConnected()) {
                            robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
                        } else {
                            robot_->user_feedback.buzzer->makeNoise(Buzzer::ERROR_BUZZ);
                        }
                        break;
                    case BLUE:  // Toggle DoF priority lock
                        b_elbowPriority_ = !b_elbowPriority_;
                        std::cout << (b_elbowPriority_ ? "Lock" : "Unlock") << std::endl;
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
                // ## BICEPS CONTRACTING
                if (emgBiceps > c_emgTh[0] && emgBiceps > emgTriceps) {
                    b_triggerShortcut = (b_heldContractShortcut_ &&
                                         emgBiceps - prevEmgBicTric_[0] > shortcutGain_* c_emgTh[0]);
                    switch (currState) {
                    case NEUTRAL:
                        if (b_triggerShortcut) {
                            currState = BIC_HELD_CONTRACT;
                            handIntensity = 9;
                            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
                        } else {
                            // Start first contraction
                            currState = BIC_FIRST_CONTRACT;
                            currStateDuration = 1;
                        }
                        break;
                    // Contraction ongoing (first, second or third)
                    case BIC_FIRST_CONTRACT:
                    case BIC_SECOND_CONTRACT:
                    case BIC_THIRD_CONTRACT:
                        if (currStateDuration > contractMaxDuration) {  // Contraction is too long
                            currState = BIC_HELD_CONTRACT;
                            // Closing speed is based on contraction intensity and grip-specific settings
                            handIntensity = gripSpeedBase_ + gripSpeedAdd_ * (emgBiceps > c_emgTh[0] * 2.);
                        } else {
                            if (b_triggerShortcut) {
                                currState = BIC_HELD_CONTRACT;
                                handIntensity = 9;
                                robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
                            } else {
                                currStateDuration++;  // Increase current contraction duration
                            }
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
                        robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 2, handIntensity);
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
                    b_triggerShortcut = (b_heldContractShortcut_ &&
                                         emgTriceps - prevEmgBicTric_[1] > shortcutGain_* c_emgTh[1]);
                    switch (currState) {
                    // Start first contraction
                    case NEUTRAL:
                        if (b_triggerShortcut) {
                            currState = TRIC_HELD_CONTRACT;
                            handIntensity = 9;
                            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
                        } else {
                            currState = TRIC_FIRST_CONTRACT;
                        }
                        currStateDuration = 1;
                        break;
                    // Contraction ongoing (first, second or third)
                    case TRIC_FIRST_CONTRACT:
                    case TRIC_SECOND_CONTRACT:
                    case TRIC_THIRD_CONTRACT:
                        if (currStateDuration > contractMaxDuration) {
                            currState = TRIC_HELD_CONTRACT;
                            handIntensity = gripSpeedBase_ + gripSpeedAdd_ * (emgTriceps > c_emgTh[1] * 1.6);
                        } else {
                            if (b_triggerShortcut) {
                                currState = TRIC_HELD_CONTRACT;
                                handIntensity = 9;
                                robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
                            } else {
                                currStateDuration++;
                            }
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
                        robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 1, handIntensity);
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
                        handIntensity = 0;
                        if (handState_ != SAM::Joints::STOP) {
                            robot_->joints.hand_taska->makeContraction(TaskaHand::STOP);
                            handState_ = SAM::Joints::STOP;
                        }
                        break;
                    // Contraction just stopped (first, second or third)
                    case BIC_FIRST_CONTRACT: case TRIC_FIRST_CONTRACT:
                    case BIC_SECOND_CONTRACT: case TRIC_SECOND_CONTRACT:
                    // case BIC_THIRD_CONTRACT: case TRIC_THIRD_CONTRACT:  // $SM Triple disabled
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
                            robot_->user_feedback.buzzer->makeNoise((b_isLooping ? Buzzer::SHORT_DOUBLE : Buzzer::DOUBLE_BUZZ));
                            currState = NEUTRAL;
                            currStateDuration = 0;
                        } else {
                            currStateDuration++;
                        }
                        break;
                    // Third release ongoing $SM Triple disabled
                    /*/ case BIC_THIRD_RELEASE: case TRIC_THIRD_RELEASE:
                        robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
                        currState = NEUTRAL;
                        currStateDuration = 0;
                        break;*/
                    default:
                        currState = NEUTRAL;
                        currStateDuration = 0;
                        break;
                    }
                }
            }
            b_prevBtnPress = false;
        }
    }
    std::string stateStr = "";
    stateStr += std::to_string(static_cast<int>(currState)) + ":" + std::to_string(currStateDuration);
    _mqtt.publish("sam/emg/stateMachine", stateStr);
}

void Cybathlon::getQuat()
{
    double quat[4];
    robot_->sensors.ng_imu->get_quat(quat);

    quatForearm_ = Eigen::Quaterniond(quat[0], quat[1], quat[2], quat[3]).normalized();
    quatForearm_ = quatForearm_.conjugate();
}

void Cybathlon::tareImu()
{
    lawImu_.initialization();

    for (int iBuf = 1; iBuf <= LawImu2Dof::c_bufferSize; iBuf++) {
        getQuat();
        lawImu_.initialPositions(quatForearm_, iBuf == LawImu2Dof::c_bufferSize);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

void Cybathlon::changeGripPattern(std::string gripCode)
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
        // Wrist control mode
        if (keyVal->second.isCccActive != b_isWristCccActive_) {
            // Wait for next loop cycle to toggle mode
            b_toggleCccNext_ = true;
        }
        // Hand grip pattern
        if (keyVal->second.grip != currentGrip_) {
            robot_->joints.hand_taska->setGripPattern(keyVal->second.grip);
            currentGrip_ = keyVal->second.grip;
        }
    }
}

void Cybathlon::updateLeds(std::vector<uint32_t> levels)
{
    LedStrip::color c1 = activationStr_.find("0") < 2 ? LedStrip::red : LedStrip::none,
                    c2 = activationStr_.find("1") < 2 ? LedStrip::green : LedStrip::none,
                    c7 = activationStr_.find("6") < 2 ? LedStrip::purple : LedStrip::none,
                    c8 = activationStr_.find("7") < 2 ? LedStrip::yellow : LedStrip::none;
    std::vector<LedStrip::color> colVec = (!c_useLedMatrix ?
                                           std::vector<LedStrip::color>() :
                                           LedStrip::getMatrix4Strips(c1, c8, c7, c2));
    // LedStrip::getMatrixGauges(levels)

    colVec.insert(colVec.end(), braceletColors_.begin(), braceletColors_.end());
    colVec.push_back(LedStrip::none);

    robot_->user_feedback.leds->set(colVec);
}

void Cybathlon::initIMU()
{
    if (robot_->sensors.ng_imu)
        robot_->sensors.ng_imu->send_command_algorithm_init();

    debug("Wait...");

    std::this_thread::sleep_for(std::chrono::seconds(6));
    robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
}

// CAPACITIVE SENSORS [deprecated 09/2022]
void Cybathlon::processTouch()
{
    static int etatCourant = 0;
    static int cntTouch_ = 0;
    static int previous = 0;
    int keyStatus = robot_->sensors.touchsensor->readKeyStatus();

    switch (etatCourant) {
    case 0:
        cntTouch_ = 0;
        previous = 0;
        if (keyStatus==8)
            etatCourant = 1;
        else if (keyStatus == 2)
            etatCourant = 5;
        else if (keyStatus == 1)
            etatCourant = 9;
        else if (keyStatus == 4)
            etatCourant = 13;
        break;
    case 1:
        if (keyStatus==10)
            etatCourant = 2;
        else if (keyStatus != 8)
            etatCourant = 17;
        previous = 8;
        break;
    case 2:
        if (keyStatus==2)
            etatCourant = 3;
        else if (keyStatus != 10)
            etatCourant = 0;
        break;
    case 3:
        if (keyStatus==0) {
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            robot_->joints.hand_quantum->makeContraction(QuantumHand::CO_CONTRACTION);
            etatCourant = 0;
        } else if (keyStatus != 2)
            etatCourant = 0;
        break;
    case 4 :
        if (keyStatus==0) {
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            etatCourant = 0;
        } else if (keyStatus != 4)
            etatCourant = 0;
        break;
    case 5:
        if (keyStatus==10)
            etatCourant = 6;
        else if (keyStatus != 2)
            etatCourant = 17;
        previous = 2;
        break;
    case 6:
        if (keyStatus==8)
            etatCourant = 7;
        else if (keyStatus != 10)
            etatCourant = 0;
        break;
    case 7:
        if (keyStatus==0) {
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            robot_->joints.hand_quantum->makeContraction(QuantumHand::DOUBLE_CONTRACTION);
            etatCourant = 0;
        } else if (keyStatus != 8)
            etatCourant = 0;
        break;
    case 8:
        if (keyStatus==0) {
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            etatCourant = 0;
        } else if (keyStatus != 1)
            etatCourant = 0;
        break;
    case 9:
        if (keyStatus==5)
            etatCourant = 10;
        else if (keyStatus != 1)
            etatCourant = 17;
        previous = 1;
        break;
    case 10:
        if (keyStatus==4)
            etatCourant = 11;
        else if (keyStatus != 5)
            etatCourant = 0;
        break;
    case 11:
        if (keyStatus==0) {
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            robot_->joints.hand_quantum->makeContraction(QuantumHand::TRIPLE_CONTRACTION);
            etatCourant = 0;
        } else if (keyStatus != 4)
            etatCourant = 0;
        break;
    case 12:
        if (keyStatus==0) {
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            etatCourant = 0;
        } else if (keyStatus != 2)
            etatCourant = 0;
        break;
    case 13:
        if (keyStatus==5)
            etatCourant = 14;
        else if (keyStatus != 4)
            etatCourant = 17;
        previous = 4;
        break;
    case 14:
        if (keyStatus==1)
            etatCourant = 15;
        else if (keyStatus != 5)
            etatCourant = 0;
        break;
    case 15:
        if (keyStatus==0) {
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            etatCourant = 0;
        } else if (keyStatus != 1)
            etatCourant = 0;
        break;
    case 16:
        if (keyStatus==0) {
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            etatCourant = 0;
        } else if (keyStatus != 8)
            etatCourant = 0;
        break;
    case 17:
        if (cntTouch_ > 15) {
            etatCourant = 0;
        } else {
            if (keyStatus==1 && previous==2) {
                etatCourant = 8;
            } else if (keyStatus==2 && previous==1) {
                etatCourant = 12;
            } else if (keyStatus==4 && previous==8) {
                etatCourant = 4;
            } else if (keyStatus==8 && previous==4) {
                etatCourant = 16;
            } else if (keyStatus==0) {
                cntTouch_++;
            } else {
                etatCourant = 0;
            }
        }
        break;
    }
}
