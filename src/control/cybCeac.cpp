#include "cybCeac.h"
#include "ui/visual/ledstrip.h"
#include "utils/check_ptr.h"
#include <algorithm>

CybCeac::CybCeac(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("CybCeac", c_period / 1000.)
    , robot_(robot)
    , alphaTrunkForward_(0.01)
    , alphaTrunkLateral_(0.01)
    , alphaForearm_(0.01)
{
    if (!(check_ptr(robot_->joints.elbow_flexion, robot_->joints.hand_taska, robot_->sensors.ng_imu) &&
          check_ptr(robot_->joints.wrist_pronation)) ||
        robot_->joints.elbow_flexion->address() != 0x83) {
        throw std::runtime_error("CybCeac prototype is missing components");
    }

    _menu->set_description("CybCeac");
    _menu->set_code("cybc");
    _menu->add_item(robot_->joints.elbow_flexion->menu());
    _menu->add_item(robot_->joints.wrist_pronation->menu());
    _menu->add_item(robot_->joints.hand_taska->menu());
    _menu->add_item("fwa", "Set trunk forward bend alpha", [this](std::string arg) { if (arg.length() > 0) setAlpha(arg, TrunkForwardBend); });
    _menu->add_item("lata", "Set trunk lateral bend alpha", [this](std::string arg) { if (arg.length() > 0) setAlpha(arg, TrunkLateralBend); });
    _menu->add_item("arma", "Set arm alpha", [this](std::string arg) { if (arg.length() > 0) setAlpha(arg, ShoulderAbduction); });
    _menu->add_item("init", "Initialize arm IMU", [this](std::string) { this->initForearmImu(); });

    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        emgValues_[i] = 0;
    }
}

CybCeac::~CybCeac()
{   
    stop_and_join();
}

void CybCeac::cleanup()
{
    robot_->joints.elbow_flexion->forward(0);
    elbowState_ = SAM::Joints::STOP;

    robot_->joints.wrist_pronation->forward(0);
    pronosupState_ = SAM::Joints::STOP;

    robot_->joints.hand_taska->makeContraction(TaskaHand::STOP);
    handState_ = SAM::Joints::STOP;

    robot_->user_feedback.leds->setBracelet(LedStrip::white);  // Restore default bracelet color
}

bool CybCeac::setup()
{
    int cnt = 0;
    while (cnt < 5 && !robot_->sensors.torsoNgimu->isConnected()) {
        cnt++;
        std::this_thread::sleep_for(std::chrono::seconds(1));
        std::cout << "Waiting " << cnt << "s for NGIMU to wirelessly connect..." << std::endl;
    }
    if (!robot_->sensors.torsoNgimu->isConnected()) {
        std::cerr << "Failed to connect" << std::endl;
        return false;
    }

    if (!robot_->joints.hand_taska->isConnected()) {
        robot_->joints.hand_taska->connect(TaskaHand::c_TaskaRight);
    }

    if (!robot_->joints.elbow_flexion->is_calibrated())
        robot_->joints.elbow_flexion->calibrate();

    if (b_isCeacActive_) {
        tareBothImu();
    }

    robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
    startTime_ = clock::now();

    return true;
}

void CybCeac::loop(double dt, clock::time_point time)
{
    static double tmpEmgFilt[SAM::Sensors::c_nElectrodes] = {0.};
    static uint16_t tmpEmg[SAM::Sensors::c_nElectrodes][Cybathlon::c_filterOrder + 1] = { {0} },
                    emgFilt[SAM::Sensors::c_nElectrodes] = {0};

    double timeWithDelta = std::chrono::duration_cast<std::chrono::milliseconds>(time - startTime_).count();

    // PROCESS EMG
    // Read from ADCs
    std::vector<uint32_t> emgLevels(SAM::Sensors::c_nElectrodes, 0);
    robot_->sensors.readEmgChannels(emgValues_);
    // Apply filtering
    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        for (int j = Cybathlon::c_filterOrder; j > 0; j--) {
            tmpEmg[i][j] = tmpEmg[i][j - 1];
        }
        tmpEmg[i][0] = emgValues_[i];

        tmpEmgFilt[i] = 0.;
    }
    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        for (int j = 0; j < Cybathlon::c_filterOrder + 1; j++) {
            tmpEmgFilt[i] = tmpEmgFilt[i] + static_cast<double>(tmpEmg[i][j]) * Cybathlon::c_filterCoef[j];
        }
        emgFilt[i] = static_cast<uint16_t>(tmpEmgFilt[i]);
    }
    if (Cybathlon::c_applyEmgFilter) {
        for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
            emgValues_[i] = emgFilt[i];
        }
    }
    // Publish EMG values with MQTT
    std::string payload = "";
    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        payload += std::to_string(emgValues_[i]) + ",";
    }
    _mqtt.publish("sam/emg/values1to8", payload);

    // ACTUATORS
    if (b_toggleCeacNext_) {
        b_toggleCeacNext_ = false;
        b_isCeacActive_ = !b_isCeacActive_;
        if (b_isCeacActive_) {
            tareBothImu();
        } else {
            robot_->joints.elbow_flexion->forward(0);
            robot_->joints.wrist_pronation->forward(0);
        }
        robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
    }
    // The channel labeled "EMGn" corresponds to emgValues_[n-1]
    processElbowMotion(emgValues_[2], emgValues_[4]);
    processWristMotion(emgValues_[3], emgValues_[5]);
    int16_t wristButtonsValue = robot_->sensors.adc0->readADC_SingleEnded(0);
    processHandMotion(emgValues_[0], emgValues_[1], wristButtonsValue);

    // Console output: EMG or deviation angles depending on mode
    if (b_isCeacActive_) {
        printf("%.2f\t%.2f\t", lawTrunkForward_.getDof1Ang(), lawTrunkLateral_.getDof2Ang());
        printf("%.2f\t%.2f\n", lawForearm_.getDof1Ang(), lawForearm_.getDof2Ang());
    } else {
        std::replace(payload.begin(), payload.end(), ',', '\t');
        std::cout << payload << std::endl;
    }

    // USER INTERACTION
    // Update LED colors
    robot_->user_feedback.leds->setBracelet(braceletColors_);
}

void CybCeac::processElbowMotion(uint16_t emgFlex, uint16_t emgExt)
{
    // CEAC
    if (b_isCeacActive_) {
        // Trunk IMU reference frame
        //  * X pointing right
        //  * Y pointing upward, vertically
        //  * Z pointing backward
        // XZ rotation sequence corresponds to
        //  * Sagittal (forward) trunk bend (positive when bending backward)
        //  * Lateral trunk bend (positive when bending left)
        // But only rotation about X is used to drive elbow
        getQuat(true);
        lawTrunkForward_.computeDiffMat(quatTrunk_);
        lawTrunkForward_.computeJointAngles(0., "xz");
        lawTrunkForward_.computeJointVelocity(4., 3., true);
        // Sagittal trunk bend controls elbow: bending forward extends the elbow
        robot_->joints.elbow_flexion->set_velocity_safe(lawTrunkForward_.getDof1Vel());
        lawTrunkForward_.slerpRefQuat(quatTrunk_, alphaTrunkForward_);
    }
    // MYO
    else {
        // EMG3 Flexion
        if (emgValues_[2] > Cybathlon::c_emgTh[2] &&  // Threshold
            emgValues_[4] < emgValues_[2] &&          // Margin to antagonist site
            !(b_elbowPriority_ &&
            !(emgValues_[3] < emgValues_[2] + 500 &&  // Margins to nearby sites
                emgValues_[5] < emgValues_[2] + 500))) {
            if (elbowState_ != SAM::Joints::SUPIN_FLEX_OPEN) {
                robot_->joints.elbow_flexion->set_velocity_safe(32.);
                elbowState_ = SAM::Joints::SUPIN_FLEX_OPEN;
                if (b_elbowPriority_) {
                    b_isWristLocked_ = true;
                }
            }
        }
        // EMG5 Extension
        else if (emgValues_[4] > Cybathlon::c_emgTh[4] &&
                emgValues_[2] < emgValues_[4] &&
                !(b_elbowPriority_ &&
                !(emgValues_[3] < emgValues_[4] - 500 &&
                    emgValues_[5] < emgValues_[4]))) {
            if (elbowState_ != SAM::Joints::PRONAT_EXTEND_CLOSE) {
                robot_->joints.elbow_flexion->set_velocity_safe(-32.);
                elbowState_ = SAM::Joints::PRONAT_EXTEND_CLOSE;
                if (b_elbowPriority_) {
                    b_isWristLocked_ = true;
                }
            }
        }
        // Stop elbow
        else if (elbowState_ != SAM::Joints::STOP) {
            robot_->joints.elbow_flexion->set_velocity_safe(0);
            elbowState_ = SAM::Joints::STOP;
            b_isWristLocked_ = false;
        }
    }
}

void CybCeac::processWristMotion(uint16_t emgPronat, uint16_t emgSupin)
{
    // CEAC
    if (b_isCeacActive_) {
        // Trunk IMU reference frame
        //  * X pointing right
        //  * Y pointing upward, vertically
        //  * Z pointing backward
        // ZY rotation sequence corresponds to
        //  * Lateral trunk bend (positive when bending left)
        //  * Spinal axial rotation (positive turning left)
        // But only rotation about Z is used to drive wrist
        lawTrunkLateral_.computeDiffMat(quatTrunk_);  // quatTrunk_ was already updated in processElbowMotion()
        lawTrunkLateral_.computeJointAngles(0., "zy");
        // Then compute shoulder abduction from forearm quaternion
        getQuat(false);
        lawForearm_.computeDiffMat(quatForearm_);
        lawForearm_.computeJointAngles(0., "xz");
        // Combine lateral trunk bend and shoulder abduction to get actual axial forearm rotation angle
        double cumulAng = lawForearm_.getDof1Ang() - lawTrunkLateral_.getDof2Ang();
        double pronoSupVel = LawImu2Dof::computeJointVelocity(4., 4., cumulAng);
        // Without encoder, only feed-forward motor commands are available
        uint8_t absVel = static_cast<uint8_t>(std::min(127., abs(pronoSupVel) * c_velPronoSupGain));
        if (pronoSupVel < 0) {  // Pronation
            robot_->joints.wrist_pronation->backward(absVel);
        } else {                // Supination
            robot_->joints.wrist_pronation->forward(absVel);
        }
        lawTrunkLateral_.slerpRefQuat(quatTrunk_, alphaTrunkLateral_);
        lawForearm_.slerpRefQuat(quatForearm_, alphaForearm_);
    }
    // MYO
    else {
        // EMG4 Pronation
        if (emgValues_[3] > Cybathlon::c_emgTh[3] &&
                 emgValues_[5] < emgValues_[3] - 500 &&
                 !(b_elbowPriority_ &&
                   !(emgValues_[2] < emgValues_[3] &&
                     emgValues_[4] < emgValues_[3]))) {
            if (!b_isWristLocked_ && pronosupState_ != SAM::Joints::PRONAT_EXTEND_CLOSE) {
                robot_->joints.wrist_pronation->backward(127);
                pronosupState_ = SAM::Joints::PRONAT_EXTEND_CLOSE;
            }
        }
        // EMG 6 Supination
        else if (emgValues_[5] > Cybathlon::c_emgTh[5] &&
            emgValues_[3] < emgValues_[5] - 500 &&
            !(b_elbowPriority_ &&
              !(emgValues_[2] < emgValues_[5] &&
                emgValues_[4] < emgValues_[5]))) {
            if (!b_isWristLocked_ && pronosupState_ != SAM::Joints::SUPIN_FLEX_OPEN) {
                robot_->joints.wrist_pronation->forward(127);  // ~ 100°/s
                pronosupState_ = SAM::Joints::SUPIN_FLEX_OPEN;
            }
        }
        // Stop prono-supination
        else if (pronosupState_ != SAM::Joints::STOP) {
            robot_->joints.wrist_pronation->forward(0);
            pronosupState_ = SAM::Joints::STOP;
        }
    }
}

void CybCeac::processHandMotion(uint16_t emgBiceps, uint16_t emgTriceps, int16_t wristButtonsLevel)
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
    const int contractMinDuration = 80 / c_period,
              contractMaxDuration = 240 / c_period,
              releaseMinDuration = 80 / c_period,
              releaseMaxDurationBic = 160 / c_period,
              releaseMaxDurationTric = 240 / c_period;

    // Current durations of specific events
    static int currStateDuration = 0,   // Ongoing state in contraction detection machine
               btnPressDuration = 0,    // Duration of current button press
               gripChangeDuration = 0;  // Ongoing grip change phase

    static bool prevBtnPress = false,      // Short-term memory of button binary state (pressed or released)
                b_isGripChanging = false;  // Is the hand currently ongoing a grip change
    static Cybathlon::ButtonColor btnColor = Cybathlon::NONE;
    // Current state in contraction detection machine
    static Cybathlon::HandMachineState currState = Cybathlon::NEUTRAL;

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
                    btnColor = Cybathlon::RED;
                } else if (wristButtonsLevel > wristButtonsThWhite) {
                    btnColor = Cybathlon::WHITE;
                } else {
                    btnColor = Cybathlon::BLUE;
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
                    case Cybathlon::RED: case Cybathlon::WHITE:  // Go to next (white) or previous (red) grip in current sequence
                        gripSeqIndex_ = (btnColor == Cybathlon::WHITE ?
                                         (gripSeqIndex_ + gripSeq_.size() + 1) % gripSeq_.size() :
                                         (gripSeqIndex_ + gripSeq_.size() - 1) % gripSeq_.size() );
                                        // Loop over sequence if extremity is reached
                        changeGripPattern(gripSeq_[gripSeqIndex_]);
                        b_isGripChanging = true;
                        // Short double buzz indicates sequence just looped
                        b_isLooping = ((gripSeqIndex_ == 0 && btnColor == Cybathlon::WHITE) ||
                                       (gripSeqIndex_ == gripSeq_.size() - 1 && btnColor == Cybathlon::RED));
                        robot_->user_feedback.buzzer->makeNoise((b_isLooping ? Buzzer::SHORT_DOUBLE : Buzzer::SHORT_BUZZ));
                        break;
                    case Cybathlon::BLUE:  // Disabled
                        break;
                    default:
                        break;
                    }
                }
                // # LONG PRESS
                else {
                    switch (btnColor) {
                    case Cybathlon::RED:  // Toggle DoF priority lock
                        b_elbowPriority_ = !b_elbowPriority_;
                        std::cout << (b_elbowPriority_ ? "Lock" : "Unlock") << std::endl;
                        break;
                    case Cybathlon::WHITE:  // Attempt to reconnect with Taska hand
                        robot_->joints.hand_taska->connect(TaskaHand::c_TaskaRight);
                        std::this_thread::sleep_for(std::chrono::milliseconds(300));
                        if (robot_->joints.hand_taska->isConnected()) {
                            robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
                        } else {
                            robot_->user_feedback.buzzer->makeNoise(Buzzer::ERROR_BUZZ);
                        }
                        break;
                    case Cybathlon::BLUE:
                        b_toggleCeacNext_ = true;
                        break;
                    default:
                        break;
                    }
                }
                btnColor = Cybathlon::NONE;
                btnPressDuration = 0;
            }
            // ### CONTRACTION STATE MACHINE
            else {
                uint16_t intensity;
                // ## BICEPS CONTRACTING
                if (emgBiceps > Cybathlon::c_emgTh[0] && emgTriceps <= Cybathlon::c_emgTh[1]) {
                    switch (currState) {
                    case Cybathlon::NEUTRAL:
                        // Start first contraction
                        currState = Cybathlon::Cybathlon::BIC_FIRST_CONTRACT;
                        currStateDuration = 1;
                        break;
                    // Contraction ongoing (first, second or third)
                    case Cybathlon::BIC_FIRST_CONTRACT:
                    case Cybathlon::BIC_SECOND_CONTRACT:
                    case Cybathlon::BIC_THIRD_CONTRACT:
                        if (currStateDuration > contractMaxDuration) {  // Contraction is too long
                            currState = Cybathlon::BIC_HELD_CONTRACT;
                        } else {
                            currStateDuration++;  // Increase current contraction duration
                        }
                        break;
                    // Release just stopped (first or second)
                    case Cybathlon::BIC_FIRST_RELEASE:
                    case Cybathlon::BIC_SECOND_RELEASE:
                        if (currStateDuration < releaseMinDuration) {  // Release was too short
                            currState = Cybathlon::NEUTRAL;
                            currStateDuration = 0;
                        } else {
                            currStateDuration = 1;  // Start next contraction
                            currState = (currState == Cybathlon::BIC_FIRST_RELEASE ? Cybathlon::BIC_SECOND_CONTRACT : Cybathlon::BIC_THIRD_CONTRACT);
                        }
                        break;
                    // Held contraction
                    case Cybathlon::BIC_HELD_CONTRACT:
                        // Closing speed is based on contraction intensity and grip-specific settings
                        intensity = gripSpeedBase_ + gripSpeedAdd_ * (emgBiceps > Cybathlon::c_emgTh[0] * 2.);
                        robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 2, intensity);
                        handState_ = SAM::Joints::PRONAT_EXTEND_CLOSE;
                        break;
                    default:
                        currState = Cybathlon::NEUTRAL;
                        currStateDuration = 0;
                        break;
                    }
                // ## TRICEPS CONTRACTING
                } else if (emgTriceps > Cybathlon::c_emgTh[1] && emgBiceps <= Cybathlon::c_emgTh[0]) {
                    switch (currState) {
                    // Start first contraction
                    case Cybathlon::NEUTRAL:
                        currState = Cybathlon::TRIC_FIRST_CONTRACT;
                        currStateDuration = 1;
                        break;
                    // Contraction ongoing (first, second or third)
                    case Cybathlon::TRIC_FIRST_CONTRACT:
                    case Cybathlon::TRIC_SECOND_CONTRACT:
                    case Cybathlon::TRIC_THIRD_CONTRACT:
                        if (currStateDuration > contractMaxDuration) {
                            currState = Cybathlon::TRIC_HELD_CONTRACT;
                        } else {
                            currStateDuration++;
                        }
                        break;
                    // Release just stopped (first or second)
                    case Cybathlon::TRIC_FIRST_RELEASE: case Cybathlon::TRIC_SECOND_RELEASE:
                        if (currStateDuration < releaseMinDuration) {  // Release was too short
                            currState = Cybathlon::NEUTRAL;
                            currStateDuration = 0;
                        } else {
                            currStateDuration = 1;  // Start next contraction
                            currState = (currState == Cybathlon::TRIC_FIRST_RELEASE ? Cybathlon::TRIC_SECOND_CONTRACT : Cybathlon::TRIC_THIRD_CONTRACT);
                        }
                        break;
                    // Held contraction
                    case Cybathlon::TRIC_HELD_CONTRACT:
                        intensity = gripSpeedBase_ + gripSpeedAdd_ * (emgTriceps > Cybathlon::c_emgTh[1] * 1.6);
                        robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 1, intensity);
                        handState_ = SAM::Joints::SUPIN_FLEX_OPEN;
                        break;
                    default:
                        currState = Cybathlon::NEUTRAL;
                        currStateDuration = 0;
                        break;
                    }
                // ## CO-CONTRACTION
                } else if (emgBiceps > Cybathlon::c_emgTh[0] && emgTriceps > Cybathlon::c_emgTh[1]) {
                    switch (currState) {
                    // Start first co-contraction
                    case Cybathlon::NEUTRAL:
                        currState = Cybathlon::CO_FIRST_CONTRACT;
                        currStateDuration = 1;
                        break;
                    // Co-contraction ongoing (first of second)
                    case Cybathlon::CO_FIRST_CONTRACT:
                    case Cybathlon::CO_SECOND_CONTRACT:
                        if (currStateDuration > contractMaxDuration) {
                            currState = Cybathlon::CO_HELD_CONTRACT;
                        } else {
                            currStateDuration++;
                        }
                        break;
                    // Release just stopped
                    case Cybathlon::CO_FIRST_RELEASE:
                        if (currStateDuration < releaseMinDuration) {
                            currState = Cybathlon::NEUTRAL;
                            currStateDuration = 0;
                        } else {
                            currStateDuration = 1;
                            currState = Cybathlon::CO_SECOND_CONTRACT;
                        }
                        break;
                    // Held co-contraction
                    case Cybathlon::CO_HELD_CONTRACT:
                        break;
                    default:
                        currState = Cybathlon::NEUTRAL;
                        currStateDuration = 0;
                        break;
                    }
                // ## NO CONTRACTION
                } else if (emgBiceps <= Cybathlon::c_emgTh[0] && emgTriceps <= Cybathlon::c_emgTh[1]) {
                    switch (currState) {
                    // Held contraction just stopped
                    case Cybathlon::BIC_HELD_CONTRACT:
                    case Cybathlon::TRIC_HELD_CONTRACT:
                    case Cybathlon::CO_HELD_CONTRACT:
                        currState = Cybathlon::NEUTRAL;  // Go back to neutral state
                        currStateDuration = 0;
                        if (handState_ != SAM::Joints::STOP) {
                            robot_->joints.hand_taska->makeContraction(TaskaHand::STOP);
                            handState_ = SAM::Joints::STOP;
                        }
                        break;
                    // Contraction just stopped (first, second or third)
                    case Cybathlon::BIC_FIRST_CONTRACT: case Cybathlon::TRIC_FIRST_CONTRACT:
                    case Cybathlon::BIC_SECOND_CONTRACT: case Cybathlon::TRIC_SECOND_CONTRACT:
                    case Cybathlon::CO_FIRST_CONTRACT: case Cybathlon::CO_SECOND_CONTRACT:
                    // case Cybathlon::BIC_THIRD_CONTRACT: case Cybathlon::TRIC_THIRD_CONTRACT:  // $SM Triple disabled
                        if (currStateDuration < contractMinDuration) {  // Contraction was too short
                            currState = Cybathlon::NEUTRAL;  // Go back to neutral state
                            currStateDuration = 0;
                        } else {
                            currStateDuration = 1;  // Start next release
                            currState = static_cast<Cybathlon::HandMachineState>(static_cast<int>(currState) + 1);
                        }
                        break;
                    // First release ongoing
                    case Cybathlon::BIC_FIRST_RELEASE:
                    case Cybathlon::TRIC_FIRST_RELEASE:
                    case Cybathlon::CO_FIRST_RELEASE:
                        if (currStateDuration > (currState == Cybathlon::BIC_FIRST_RELEASE ?  // Release is too long
                                                 releaseMaxDurationBic :
                                                 releaseMaxDurationTric)) {
                            currState = Cybathlon::NEUTRAL;
                            currStateDuration = 0;
                        } else {
                            currStateDuration++;
                        }
                        break;
                    // Second single-contraction release ongoing
                    case Cybathlon::BIC_SECOND_RELEASE:
                    case Cybathlon::TRIC_SECOND_RELEASE:
                        if (currStateDuration > (currState == Cybathlon::BIC_SECOND_RELEASE ?  // Not followed by third contraction
                                                 releaseMaxDurationBic :
                                                 releaseMaxDurationTric)) {
                            // Go forward (triceps) or backward (biceps) along current grip sequence
                            gripSeqIndex_ = (currState == Cybathlon::TRIC_SECOND_RELEASE ?
                                            (gripSeqIndex_ + gripSeq_.size() + 1) % gripSeq_.size() :
                                            (gripSeqIndex_ + gripSeq_.size() - 1) % gripSeq_.size());
                            std::cout << "Grip #" << gripSeqIndex_ << std::endl;
                            changeGripPattern(gripSeq_[gripSeqIndex_]);
                            b_isGripChanging = true;
                            b_isLooping = (gripSeqIndex_ == 0 && currState == 05) || (gripSeqIndex_ == gripSeq_.size() - 1 && currState == 02);
                            robot_->user_feedback.buzzer->makeNoise((b_isLooping ? Buzzer::SHORT_DOUBLE : Buzzer::DOUBLE_BUZZ));
                            currState = Cybathlon::NEUTRAL;
                            currStateDuration = 0;
                        } else {
                            currStateDuration++;
                        }
                        break;
                    // Second co-contraction release ongoing
                    case Cybathlon::CO_SECOND_RELEASE:
                        if (currStateDuration > releaseMaxDurationTric) {
                            b_toggleCeacNext_ = true;
                        } else {
                            currStateDuration++;
                        }
                        break;
                    // Third release ongoing $SM Triple disabled
                    /*/ case Cybathlon::BIC_THIRD_RELEASE: case Cybathlon::TRIC_THIRD_RELEASE:
                        robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
                        currState = Cybathlon::NEUTRAL;
                        currStateDuration = 0;
                        break;*/
                    default:
                        currState = Cybathlon::NEUTRAL;
                        currStateDuration = 0;
                        break;
                    }
                }
            }
            prevBtnPress = false;
        }
    }
    std::string stateStr = "";
    stateStr += static_cast<int>(currState) + ":" + currStateDuration;
    _mqtt.publish("sam/emg/stateMachine", stateStr);
}

void CybCeac::getQuat(bool fromTrunk)
{
    double quat[4];
    if (fromTrunk) {
        robot_->sensors.torsoNgimu->getQuat(quat);
        quatTrunk_ = Eigen::Quaterniond(quat[0], quat[1], quat[2], quat[3]).normalized().conjugate();
    } else {
       robot_->sensors.ng_imu->get_quat(quat);
        quatForearm_ = Eigen::Quaterniond(quat[0], quat[1], quat[2], quat[3]).normalized().conjugate();
    }
}

void CybCeac::tareBothImu()
{
    lawTrunkForward_.initialization();
    lawTrunkLateral_.initialization();
    lawForearm_.initialization();

    for (int iBuf = 1; iBuf <= LawImu2Dof::c_bufferSize; iBuf++) {
        getQuat(true);
        lawTrunkForward_.initialPositions(quatTrunk_, iBuf == LawImu2Dof::c_bufferSize);
        getQuat(false);
        lawForearm_.initialPositions(quatForearm_, iBuf == LawImu2Dof::c_bufferSize);
        std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(c_period)));
    }
    lawTrunkLateral_.setRefQuat(lawTrunkForward_.getRefQuat());
}

void CybCeac::changeGripPattern(std::string gripCode)
{
    // Update grip settings only if code corresponds to known grip
    std::map<std::string, Cybathlon::GripSetting>::const_iterator keyVal = Cybathlon::c_gripMap.find(gripCode);
    if (keyVal != Cybathlon::c_gripMap.end()) {
        braceletColors_ = std::vector<LedStrip::color>(10, keyVal->second.col);
        // Grip motion speed: parameters of linear function converting EMG amplitude in contraction intensity
        gripSpeedBase_ = keyVal->second.moveSpeedBase;
        gripSpeedAdd_ = keyVal->second.moveSpeedAdd;
        // Hand grip pattern
        TaskaHand::GRIP newGrip = keyVal->second.grip;
        if (newGrip != currentGrip_) {
            robot_->joints.hand_taska->setGripPattern(newGrip);
            currentGrip_ = newGrip;
        }
    }
}

void CybCeac::initForearmImu()
{
    if (robot_->sensors.ng_imu)
        robot_->sensors.ng_imu->send_command_algorithm_init();

    debug("Wait...");

    std::this_thread::sleep_for(std::chrono::seconds(6));
    robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
}

void CybCeac::setAlpha(std::string val, CompensatoryDof dof)
{
    double alpha;

    try {
        alpha = std::stod(val);
        assert(alpha > 0 && alpha < 1);
    } catch (std::exception&) {
        return ;
    }

    switch (dof) {
    case TrunkForwardBend:
        alphaTrunkForward_ = alpha;
        break;
    case TrunkLateralBend:
        alphaTrunkLateral_ = alpha;
        break;
    case ShoulderAbduction:
        alphaForearm_ = alpha;
        break;
    }
}
