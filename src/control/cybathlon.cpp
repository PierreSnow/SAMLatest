#include "cybathlon.h"
#include "algo/myocontrol.h"
#include "ui/visual/ledstrip.h"
#include "utils/check_ptr.h"
#include <filesystem>

Cybathlon::Cybathlon(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Cybathlon", c_period / 1000.)
    , robot_(robot)
{
    bool b_imuOk = check_ptr(robot_->sensors.ng_imu) || check_ptr(robot_->sensors.bnoImu);
    b_useExtImu_ = b_imuOk && check_ptr(robot_->sensors.ng_imu);

    if (!(check_ptr(robot_->joints.elbow_flexion, robot_->joints.hand_taska) &&
          check_ptr(robot_->joints.wrist_pronation) && b_imuOk) ||
        robot_->joints.elbow_flexion->address() != 0x83) {
        throw std::runtime_error("Cybathlon prototype is missing components");
    }

    _menu->set_description("Cybathlon");
    _menu->set_code("cyb");
    _menu->add_item("setg", "Set CCC gain", [this](std::string arg) { if (arg.length() > 0) setWristParams(arg, true); });
    _menu->add_item("setdz", "Set CCC dead zone", [this](std::string arg) { if (arg.length() > 0) setWristParams(arg, false); });
    _menu->add_item("setlp", "Set low-pass alpha", [this](std::string arg) { if (arg.length() > 0) lowPassAlpha_ = std::stod(arg); });
    _menu->add_item("seq", "Toggle grip sequence", [this](std::string arg) { gripSeq_ = (gripSeq_ == c_gripSeqFast ? c_gripSeqShow : c_gripSeqFast); });

    _menu->add_item(robot_->joints.elbow_flexion->menu());
    _menu->add_item(robot_->joints.wrist_pronation->menu());
    _menu->add_item(robot_->joints.hand_taska->menu());

    if (check_ptr(robot_->joints.twoDofWrist)) {
        b_useTwoDofWrist_ = true;
        _menu->add_item(robot_->joints.twoDofWrist->menu());
        _menu->add_item("setflex", "Toggle wrist flexion", [this](std::string) { b_useWristFlex_ = !b_useWristFlex_; });
    }

    if (b_useExtImu_) {
        _menu->add_item("init", "Initialize NG IMU", [this](std::string) { this->initIMU(); });
    }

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
    elbowState_ = STOP;

    if (b_useTwoDofWrist_) {
        robot_->joints.twoDofWrist->stopActuators();
    } else {
        robot_->joints.wrist_pronation->forward(0);
    }
    pronosupState_ = STOP;
    flexorState_ = STOP;

    robot_->joints.hand_taska->makeContraction(TaskaHand::STOP);
    handState_ = STOP;

    if (c_useLedMatrix) {
        robot_->user_feedback.leds->setRange(LedStrip::none, 0, 32);  // Turn off matrix
    }
    robot_->user_feedback.leds->setBracelet(LedStrip::white);  // Restore default bracelet color
    file_.close();
}

bool Cybathlon::setup()
{
    if (!robot_->joints.hand_taska->isconnected()) {
        robot_->joints.hand_taska->connect(TaskaHand::c_TaskaRight);
        if (!robot_->joints.hand_taska->isconnected())
            robot_->joints.hand_taska->connect(TaskaHand::c_TaskaLeft);
    }

    if (!robot_->joints.elbow_flexion->is_calibrated())
        robot_->joints.elbow_flexion->calibrate();

    if (b_useTwoDofWrist_) {
        if (!robot_->joints.twoDofWrist->isCalibrated()) {
            robot_->joints.twoDofWrist->calibrateBoth();
        }
    }

    // Cybathlon program begins at start of "fast tactic" grip sequence,
    // with grip ready for first task
    gripSeqIndex_ = 0;
    changeGripPattern(gripSeq_[0]);

    // Record myo data in txt file
    std::string filename("myo_cybathlon");
    std::string extension(".txt");
    std::string suffix, path;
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

    double timeWithDelta = std::chrono::duration_cast<std::chrono::microseconds>(time - startTime_).count();

    LedStrip::color colEmg1 = LedStrip::none,
                    colEmg2 = LedStrip::none,
                    colEmg7 = LedStrip::none,
                    colEmg8 = LedStrip::none;

    // #### PROCESS EMG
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
    // Publish EMG values with MQTT
    std::string payload = "";
    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        // _mqtt.publish("sam/emg/time/" + std::to_string(i), std::to_string(emgValues_[i]));
        payload += std::to_string(emgValues_[i]) + ",";
        std::cout << emgValues_[i] << "\t";
    }
    _mqtt.publish("sam/emg/values1to8", payload);
    std::cout << std::endl;

    // #### ACTUATORS
    // The channel labeled "EMGn" corresponds to emgValues_[n-1]
    // Hand control: EMG1 (biceps) and EMG2 (triceps)
    int16_t wristButtonsValue = robot_->sensors.adc0->readADC_SingleEnded(0);
    // ### HAND CONTROL
    processHandMotion(emgValues_[0], emgValues_[1], wristButtonsValue);
    if (emgValues_[0] > Cybathlon::c_emgTh[0] && emgValues_[0] > emgValues_[1]) {
        colEmg1 = LedStrip::red;
    } else if (emgValues_[1] > Cybathlon::c_emgTh[1] && emgValues_[1] > emgValues_[0]) {
        colEmg2 = LedStrip::green;
    } else {
        colEmg1 = LedStrip::none;
        colEmg2 = LedStrip::none;
    }


    // ### ELBOW CONTROL: EMG3 & EMG5
    // ## EMG3 activation
    if (emgValues_[2] > c_emgTh[2] &&
        emgValues_[4] < emgValues_[2] &&
        !(b_elbowPriority_ &&
          !(emgValues_[3] < emgValues_[2] + 500 &&
            emgValues_[5] < emgValues_[2] + 500))) {
        if (elbowState_ != SUPIN_FLEX_OPEN) {  // Flexion
            robot_->joints.elbow_flexion->set_velocity_safe(32);
            elbowState_ = SUPIN_FLEX_OPEN;
            if (b_elbowPriority_) {
                b_isWristLocked = true;
            }
        }
    }
    // ## EMG5 activation
    else if (emgValues_[4] > c_emgTh[4] &&
             emgValues_[2] < emgValues_[4] &&
             !(b_elbowPriority_ &&
               !(emgValues_[3] < emgValues_[4] - 500 &&
                 emgValues_[5] < emgValues_[4]))) {
        if (elbowState_ != PRONAT_EXTEND_CLOSE) {  // Extension
            robot_->joints.elbow_flexion->set_velocity_safe(-32);
            elbowState_ = PRONAT_EXTEND_CLOSE;
            if (b_elbowPriority_) {
                b_isWristLocked = true;
            }
        }
    }
    // ## Stop elbow
    else if (elbowState_ != STOP) {
        robot_->joints.elbow_flexion->set_velocity_safe(0);
        elbowState_ = STOP;
        b_isWristLocked = false;
    }

    // ### WRIST CONTROL: CCC (IMU) OR EMG4 & EMG6
    // Toggle mode
    if (b_toggleCccNext_) {
        b_toggleCccNext_ = false;
        if (b_isWristCccActive_) {
            if (b_useTwoDofWrist_) {  // Stop wrist
                robot_->joints.twoDofWrist->stopActuators();
            } else {
                robot_->joints.wrist_pronation->forward(0);
            }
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

        // # Compute angular velocities with asymmetrical gains and thresholds
        if (lawImu_.getPronoSupAng() < 0) {  // Pronation
            lawImu_.computeJointVelocities(gainPronat_, threshPronat_);
        } else {
            lawImu_.computeJointVelocities(gainSupin_, threshSupin_);
        }
        double pronoSupVel = lawImu_.getPronoSupVel();

        // # Move wrist accordingly
        if (b_useTwoDofWrist_) {
            double flexVel = (b_useWristFlex_ ? lawImu_.getFlexExtVel() : 0);
            robot_->joints.twoDofWrist->setVelocities(pronoSupVel, flexVel);
        } else {  // Without encoder, only feed-forward motor commands are available
            uint8_t absVel = static_cast<uint8_t>(std::min(127., abs(pronoSupVel) * c_velPronoSupGain));
            if (pronoSupVel < 0) {  // Pronation
                robot_->joints.wrist_pronation->backward(absVel);
            } else {                // Supination
                robot_->joints.wrist_pronation->forward(absVel);
            }
        }

        // # Update reference posture with spherical linear interpolation
        if (lowPassAlpha_ > 0.) {
            lawImu_.slerpRefQuat(quatForearm_, lowPassAlpha_);
        }

    // ## EMG-BASED
    } else {
        // # PRONO-SUPINATION
        // EMG6 activation
        if (!b_isWristLocked &&
            emgValues_[5] > c_emgTh[5] &&
            emgValues_[3] < emgValues_[5] - 500 &&
            !(b_elbowPriority_ &&
              !(emgValues_[2] < emgValues_[5] &&
                emgValues_[4] < emgValues_[5]))) {
            if (pronosupState_ != SUPIN_FLEX_OPEN) {  // Supination
                if (b_useTwoDofWrist_) {
                    robot_->joints.twoDofWrist->setVelPronosup(100.);
                } else {
                    robot_->joints.wrist_pronation->forward(127);  // ~ 100°/s
                }
            }
            pronosupState_ = SUPIN_FLEX_OPEN;
        }
        // EMG4 activation
        else if (!b_isWristLocked &&
                   emgValues_[3] > c_emgTh[3] &&
                   emgValues_[5] < emgValues_[3] - 500 &&
                   !(b_elbowPriority_ &&
                     !(emgValues_[2] < emgValues_[3] &&
                       emgValues_[4] < emgValues_[3]))) {
            if (pronosupState_ != PRONAT_EXTEND_CLOSE) {  // Pronation
                if (b_useTwoDofWrist_) {
                    robot_->joints.twoDofWrist->setVelPronosup(-100.);
                } else {
                    robot_->joints.wrist_pronation->backward(127);
                }
            }
            pronosupState_ = PRONAT_EXTEND_CLOSE;
        }
        // Stop prono-supination
        else if (pronosupState_ != STOP) {
            if (b_useTwoDofWrist_) {
                robot_->joints.twoDofWrist->setVelPronosup(0.);
            } else {
                robot_->joints.wrist_pronation->forward(0);
            }
            pronosupState_ = STOP;
        }

        // # FLEXION-EXTENSION
        if (!b_isWristLocked) {
            // EMG7
            if (emgValues_[6] > Cybathlon::c_emgTh[6] &&
                emgValues_[7] < Cybathlon::c_emgTh[7]) {
                colEmg7 = LedStrip::purple;
                if (b_useWristFlex_ && flexorState_ != SUPIN_FLEX_OPEN) {  // Flexion
                    robot_->joints.twoDofWrist->setVelFlexor(20);
                    flexorState_ = SUPIN_FLEX_OPEN;
                }
            }
            // EMG8
            else if (emgValues_[7] > Cybathlon::c_emgTh[7] &&
                     emgValues_[6] < Cybathlon::c_emgTh[6]) {
                colEmg8 = LedStrip::yellow;
                if (b_useWristFlex_ && flexorState_ != PRONAT_EXTEND_CLOSE) {  // Extension
                    robot_->joints.twoDofWrist->setVelFlexor(-20);
                    flexorState_ = PRONAT_EXTEND_CLOSE;
                }
            }
            // Stop flexion-extension
            else {
                colEmg7 = LedStrip::none;
                colEmg8 = LedStrip::none;
                if (b_useWristFlex_ && flexorState_ != STOP) {
                    robot_->joints.twoDofWrist->setVelFlexor(0);
                    flexorState_ = STOP;
                }
            }
        }
    }

    // #### UPDATE LEDS
    if (c_useLedMatrix) {
        std::vector<LedStrip::color> colVec = LedStrip::getMatrix4Strips(colEmg1,
                                                                         colEmg8,
                                                                         colEmg7,
                                                                         colEmg2);
        colVec.insert(colVec.end(), braceletColors_.begin(), braceletColors_.end());
        colVec.push_back(LedStrip::none);
        robot_->user_feedback.leds->set(colVec);
    }
    // updateLeds(emgLevels);  @SM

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
    const int longPressTh = 800 / c_period,   // Long button press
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
                        robot_->user_feedback.buzzer->makeNoise((b_isLooping ? Buzzer::SHORT_DOUBLE : Buzzer::SHORT_BUZZ));
                        break;
                    case BLUE:  // Disabled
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
                        robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 2, intensity);
                        handState_ = PRONAT_EXTEND_CLOSE;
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
                        robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 1, intensity);
                        handState_ = SUPIN_FLEX_OPEN;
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
                        if (handState_ != STOP) {
                            robot_->joints.hand_taska->makeContraction(TaskaHand::STOP);
                            handState_ = STOP;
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
            prevBtnPress = false;
        }
    }
}

void Cybathlon::getQuat()
{
    double quat[4];
    if (b_useExtImu_) {
        robot_->sensors.ng_imu->get_quat(quat);
    } else {
        robot_->sensors.bnoImu->getQuat(quat);
    }

    quatForearm_ = Eigen::Quaterniond(quat[0], quat[1], quat[2], quat[3]).normalized();
    if (b_useExtImu_) {
        quatForearm_ = quatForearm_.conjugate();
    }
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

void Cybathlon::setWristParams(std::string args, bool setGains)
{
    // Parse command-line arguments to find one or two integers
    int paramValues[2] = {4, 4};  // Short-term memory arrays are initialized with default values
    std::string substring = args;
    int argIndex = 0, parsedVal;

    bool keepParsing = true;
    while (keepParsing) {
        uint32_t nextPos = substring.find_first_of(' ');
        try {
            parsedVal = stoi(substring.substr(0, nextPos));
        } catch (std::invalid_argument&) {
            nextPos = std::string::npos;
        }
        paramValues[argIndex] = parsedVal;
        // Keep parsing until fifth argument or invalid argument is found
        if ((++argIndex < 2) && (nextPos < substring.size())) {
            substring = substring.substr(nextPos + 1, std::string::npos);
        } else {
            keepParsing = false;
        }
    }

    // Update corresponding parameters depending on number of arguments
    if (setGains) {
        gainPronat_ = paramValues[0];
        gainSupin_ = (argIndex == 2 ? paramValues[1] : paramValues[0]);
    } else {
        threshPronat_ = paramValues[0];
        threshSupin_ = (argIndex == 2 ? paramValues[1] : paramValues[0]);
    }
}

void Cybathlon::updateLeds(std::vector<uint32_t> levels)
{
    std::vector<LedStrip::color> colVec = (c_useLedMatrix ?
                                           LedStrip::getMatrixGauges(levels) :
                                           std::vector<LedStrip::color>());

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
