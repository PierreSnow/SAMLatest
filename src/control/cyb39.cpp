#include "cyb39.h"
#include "cybathlon.h"
#include "utils/check_ptr.h"
#include <filesystem>

Cyb39::Cyb39(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Cybathlon39", c_period / 1000.)
    , robot_(robot)
{
    if (!(check_ptr(robot_->joints.lkTechElbow, robot_->joints.hand_taska, robot_->sensors.bnoImu) &&
          check_ptr(robot_->joints.twoDofWrist))) {
        throw std::runtime_error("Cybathlon prototype 3.9 is missing components");
    }

    _menu->set_description("Cybathlon v3.9");
    _menu->set_code("cyb39");

    _menu->add_item(robot_->joints.lkTechElbow->menu());
    _menu->add_item(robot_->joints.twoDofWrist->menu());
    _menu->add_item(robot_->joints.hand_taska->menu());
    _menu->add_item("setflex", "Toggle wrist flexion", [this](std::string) { b_useWristFlex_ = !b_useWristFlex_; });
    _menu->add_item("setelb", "Toggle elbow", [this](std::string) { robot_->joints.lkTechElbow->release();
                                                                    b_useElbow_ = !b_useElbow_; });
    /*_menu->add_item("elbow1", "Set 'maintain' mode", [this](std::string) { elbowMode_ = MAINTAIN; });
    _menu->add_item("elbow2", "Set 'drop' mode", [this](std::string) { elbowMode_ = DROP; });
    _menu->add_item("elbow3", "Set 'torque' mode", [this](std::string) { elbowMode_ = TORQUE; });
    _menu->add_item("drop", "Drop torque", [this](std::string arg) { c_dropTorque = stoi(arg); });
    _menu->add_item("gain", "Torque gain", [this](std::string arg) { c_torqueGain = stod(arg); });*/

    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        emgValues_[i] = 0;
    }
}

Cyb39::~Cyb39()
{
    stop_and_join();
}

void Cyb39::cleanup()
{
    robot_->joints.lkTechElbow->stopActuator();
    elbowState_ = SAM::Joints::STOP;

    robot_->joints.twoDofWrist->stopActuators();
    pronosupState_ = SAM::Joints::STOP;
    flexorState_ = SAM::Joints::STOP;

    robot_->joints.hand_taska->makeContraction(TaskaHand::STOP);
    handState_ = SAM::Joints::STOP;

    file_.close();
}

bool Cyb39::setup()
{
    if (!robot_->joints.hand_taska->isconnected()) {
        robot_->joints.hand_taska->connect(TaskaHand::c_TaskaRight);
    }

    if (!robot_->joints.lkTechElbow->isCalibrated()) {
        robot_->joints.lkTechElbow->calibrate();
    }

    if (!robot_->joints.twoDofWrist->isCalibrated()) {
        robot_->joints.twoDofWrist->calibrateBoth();
    }

    robot_->joints.hand_taska->setGripPattern(TaskaHand::GRIP::OPPOSITION);
    currentGrip_ = TaskaHand::GRIP::OPPOSITION;

    // Record myo data in txt file
    std::string filename = "myo_cyb39_",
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

void Cyb39::loop(double dt, clock::time_point time)
{
    static double tmpEmgFilt[SAM::Sensors::c_nElectrodes] = {0.};
    static uint16_t tmpEmg[SAM::Sensors::c_nElectrodes][Cybathlon::c_filterOrder + 1] = { {0} },
                    emgFilt[SAM::Sensors::c_nElectrodes] = {0};
    static bool b_isWristLocked = false;

    double timeWithDelta = std::chrono::duration_cast<std::chrono::milliseconds>(time - startTime_).count();

    // #### PROCESS EMG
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
    // @SM
    emgValues_[6] = emgValues_[0];
    emgValues_[7] = emgValues_[1];

    // #### ACTUATORS
    activationStr_ = "";
    // ### HAND CONTROL
    // processHandMotion(emgValues_[0], emgValues_[1]);

    if (b_useElbow_) {
        // ### ELBOW CONTROL: EMG3 & EMG5
        // ## DIFFERENTIAL DUAL-SITE TORQUE CONTROL
        if (elbowMode_ == TORQUE) {
            double cmd = c_torqueGain * (emgValues_[2] - emgValues_[4]) + c_dropTorque;
            robot_->joints.lkTechElbow->setCurrent(cmd);
        // ## DUAL-SITE CONSTANT-SPEED CONTROL
        } else {
            // # EMG3
            if (emgValues_[2] > Cybathlon::c_emgTh[2] &&
                emgValues_[4] < emgValues_[2] &&
                !(b_elbowPriority_ &&
                !(emgValues_[3] < emgValues_[2] + 500 &&
                    emgValues_[5] < emgValues_[2] + 500))) {
                activationStr_ += "2";  // Flexion
                if (elbowState_ != SAM::Joints::SUPIN_FLEX_OPEN) {
                    robot_->joints.lkTechElbow->setVelocity(32.);
                    elbowState_ = SAM::Joints::SUPIN_FLEX_OPEN;
                    if (b_elbowPriority_) {
                        b_isWristLocked = true;
                    }
                }
            }
            // # EMG5
            else if (emgValues_[4] > Cybathlon::c_emgTh[4] &&
                    emgValues_[2] < emgValues_[4] &&
                    !(b_elbowPriority_ &&
                    !(emgValues_[3] < emgValues_[4] - 500 &&
                        emgValues_[5] < emgValues_[4]))) {
                activationStr_ += "4";  // Extension
                if (elbowState_ != SAM::Joints::PRONAT_EXTEND_CLOSE) {
                    robot_->joints.lkTechElbow->setVelocity(-32.);
                    elbowState_ = SAM::Joints::PRONAT_EXTEND_CLOSE;
                    if (b_elbowPriority_) {
                        b_isWristLocked = true;
                    }
                }
            }
            // # Stop elbow
            else if (elbowState_ != SAM::Joints::STOP) {
                if (elbowMode_ == MAINTAIN) {
                    robot_->joints.lkTechElbow->stopActuator();
                } else {
                    robot_->joints.lkTechElbow->setCurrent(c_dropTorque);  // @SM use variable value?
                }
                elbowState_ = SAM::Joints::STOP;
                b_isWristLocked = false;
            }
        }
    }

    // ### WRIST CONTROL: CCC (IMU) OR EMG4 & EMG6
    // Toggle mode
    if (b_toggleCccNext_) {
        b_toggleCccNext_ = false;
        if (b_isWristCccActive_) {
            robot_->joints.twoDofWrist->stopActuators();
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
            lawImu_.computeJointVelocity(gainPronat_, threshPronat_, true);
        } else {
            lawImu_.computeJointVelocity(gainSupin_, threshSupin_, true);
        }
        lawImu_.computeJointVelocity(gainFlexExt_, threshFlexExt_, false);
        double flexVel = (b_useWristFlex_ ? lawImu_.getFlexExtVel() : 0);

        // # Move wrist accordingly
        robot_->joints.twoDofWrist->setVelocities(lawImu_.getPronoSupVel(), flexVel);

    // ## EMG-BASED
    } else {
        // # PRONO-SUPINATION
        // EMG6
        if (emgValues_[5] > Cybathlon::c_emgTh[5] &&
            emgValues_[3] < emgValues_[5] - 500 &&
            !(b_elbowPriority_ &&
              !(emgValues_[2] < emgValues_[5] &&
                emgValues_[4] < emgValues_[5]))) {
            activationStr_ += "5";
            if (!b_isWristLocked &&
                pronosupState_ != SAM::Joints::SUPIN_FLEX_OPEN) {  // Supination
                robot_->joints.twoDofWrist->setVelPronosup(100.);
                pronosupState_ = SAM::Joints::SUPIN_FLEX_OPEN;
            }
        }
        // EMG4
        else if (emgValues_[3] > Cybathlon::c_emgTh[3] &&
                 emgValues_[5] < emgValues_[3] - 500 &&
                 !(b_elbowPriority_ &&
                   !(emgValues_[2] < emgValues_[3] &&
                     emgValues_[4] < emgValues_[3]))) {
            activationStr_ += "3";
            if (!b_isWristLocked &&
                pronosupState_ != SAM::Joints::PRONAT_EXTEND_CLOSE) {  // Pronation
                robot_->joints.twoDofWrist->setVelPronosup(-100.);
                pronosupState_ = SAM::Joints::PRONAT_EXTEND_CLOSE;
            }
        }
        // Stop prono-supination
        else if (pronosupState_ != SAM::Joints::STOP) {
            robot_->joints.twoDofWrist->setVelPronosup(0.);
            pronosupState_ = SAM::Joints::STOP;
        }

        // # FLEXION-EXTENSION
        // EMG7
        if (emgValues_[6] > Cybathlon::c_emgTh[6] &&
            emgValues_[7] < Cybathlon::c_emgTh[7]) {
            activationStr_ += "6";
            if (b_useWristFlex_ && !b_isWristLocked &&
                flexorState_ != SAM::Joints::SUPIN_FLEX_OPEN) {  // Flexion
                robot_->joints.twoDofWrist->setVelFlexor(30.);
                flexorState_ = SAM::Joints::SUPIN_FLEX_OPEN;
            }
        }
        // EMG8
        else if (emgValues_[7] > Cybathlon::c_emgTh[7] &&
                    emgValues_[6] < Cybathlon::c_emgTh[6]) {
            activationStr_ += "7";
            if (b_useWristFlex_ && !b_isWristLocked &&
                flexorState_ != SAM::Joints::PRONAT_EXTEND_CLOSE) {  // Extension
                robot_->joints.twoDofWrist->setVelFlexor(-30.);
                flexorState_ = SAM::Joints::PRONAT_EXTEND_CLOSE;
            }
        }
        // Stop flexion-extension
        else if (flexorState_ != SAM::Joints::STOP) {
            robot_->joints.twoDofWrist->setVelFlexor(0.);
            flexorState_ = SAM::Joints::STOP;
        }
    }

    // Publish EMG values with MQTT
    std::string payload = "";
    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        payload += std::to_string(emgValues_[i]) + ",";
        std::cout << emgValues_[i] << "\t";
    }
    std::cout << std::endl;
    _mqtt.publish("sam/emg/values1to8", payload);
    _mqtt.publish("sam/emg/act", activationStr_);

    payload = std::to_string(robot_->joints.lkTechElbow->getPosition()) + ",";
    payload += std::to_string(robot_->joints.twoDofWrist->getPronosupPos()) + ",";
    payload += std::to_string(robot_->joints.twoDofWrist->getFlexorPos());
    _mqtt.publish("sam/joints/angles3dof", payload);

    // #### SAVE DATA IN FILE
    file_ << timeWithDelta;
    for (int iEmg = 0; iEmg < 6; iEmg++)
        file_ << "\t" << tmpEmg[iEmg][0];
    file_ << "\t" << b_isWristCccActive_;
    for (int iEmg = 0; iEmg < 6; iEmg++)
        file_ << "\t" << emgFilt[iEmg];
    file_ << "\t" << Cybathlon::c_applyEmgFilter << std::endl;
}

void Cyb39::processHandMotion(uint16_t emgBiceps, uint16_t emgTriceps)
{
    // N.B.: All durations are given in number of timesteps (ms divided by loop period)
    // Required duration of specific events
    const int gripChangeTh = 600 / c_period;  // Grip change phase
    // Valid duration ranges for contraction and release phases
    const int contractMinDuration = 80 / c_period,
              contractMaxDuration = 240 / c_period,
              releaseMinDuration = 80 / c_period,
              releaseMaxDurationBic = 120 / c_period,
              releaseMaxDurationTric = 240 / c_period;

    // Current durations of specific events
    static int currStateDuration = 0,   // Ongoing state in contraction detection machine
               gripChangeDuration = 0;  // Ongoing grip change phase

    static bool b_isGripChanging = false;  // Is the hand currently ongoing a grip change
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
    // ### CONTRACTION STATE MACHINE
    } else {
        // ## BICEPS CONTRACTING
        if (emgBiceps > Cybathlon::c_emgTh[0] && emgBiceps > emgTriceps) {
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
                activationStr_ += "0";
                if (handState_ != SAM::Joints::PRONAT_EXTEND_CLOSE) {
                    robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 2, 5);
                    handState_ = SAM::Joints::PRONAT_EXTEND_CLOSE;
                }
                break;
            default:
                currState = NEUTRAL;
                currStateDuration = 0;
                break;
            }
        // ## TRICEPS CONTRACTING
        } else if (emgTriceps > Cybathlon::c_emgTh[1] && emgTriceps > emgBiceps) {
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
                activationStr_ += "1";
                if (handState_ != SAM::Joints::SUPIN_FLEX_OPEN) {
                    robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 1, 5);
                    handState_ = SAM::Joints::SUPIN_FLEX_OPEN;
                }
                break;
            default:
                currState = NEUTRAL;
                currStateDuration = 0;
                break;
            }
        // ## NO CONTRACTION
        } else if (emgBiceps < Cybathlon::c_emgTh[0] && emgTriceps < Cybathlon::c_emgTh[1]) {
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
                    if (currState == BIC_SECOND_RELEASE) {
                        b_toggleCccNext_ = true;
                    }
                    TaskaHand::GRIP newGrip = (currentGrip_ == TaskaHand::GRIP::OPPOSITION ?
                                               TaskaHand::GRIP::CLOSEPINCER :
                                               TaskaHand::GRIP::OPPOSITION);
                    robot_->joints.hand_taska->setGripPattern(newGrip);
                    b_isGripChanging = true;
                    robot_->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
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
}

void Cyb39::getQuat()
{
    double quat[4];
    robot_->sensors.bnoImu->getQuat(quat);
    quatForearm_ = Eigen::Quaterniond(quat[0], quat[1], quat[2], quat[3]).normalized();
}

void Cyb39::tareImu()
{
    lawImu_.initialization();

    for (int iBuf = 1; iBuf <= LawImu2Dof::c_bufferSize; iBuf++) {
        getQuat();
        lawImu_.initialPositions(quatForearm_, iBuf == LawImu2Dof::c_bufferSize);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}
