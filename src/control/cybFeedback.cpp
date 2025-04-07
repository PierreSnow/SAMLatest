#include "cybFeedback.h"
#include "cybathlon.h"
#include "ui/visual/ledstrip.h"
#include "utils/check_ptr.h"
#include <filesystem>
#include <algorithm>

CybFeedback::CybFeedback(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("CybFeedback", c_period / 1000.)
    , robot_(robot)
{
    if (check_ptr(robot_->joints.elbow_flexion)) {
        b_useElbow_ = true;
        _menu->add_item(robot_->joints.elbow_flexion->menu());
    }

    if (check_ptr(robot_->joints.twoDofWrist)) {
        b_useTwoDofWrist_ = true;
        _menu->add_item(robot_->joints.twoDofWrist->menu());
    } else if (check_ptr(robot_->joints.wrist_pronation)) {
        b_useOneDofWrist_ = true;
        _menu->add_item(robot_->joints.wrist_pronation->menu());
    }

    if (check_ptr(robot_->joints.hand_taska)) {
        b_useHand_ = true;
        _menu->add_item(robot_->joints.hand_taska->menu());
        robot_->joints.hand_taska->analogOutput(0, 0);
        robot_->joints.hand_taska->analogOutput(1, 0);
    }

    if (!b_useTwoDofWrist_ &&
        (!b_useElbow_ || robot_->joints.elbow_flexion->address() != 0x83)) {
        throw std::runtime_error("CybFeedback is missing components");
    }

    _menu->set_description("CybFeedback");
    _menu->set_code("cybf");
    _menu->add_item("n", "Next instruction", [this](std::string arg) { stop_and_join(); start(); });
    _menu->add_item("sing", "Single-site sequence", [this](std::string arg) { startSeq(0); });
    // _menu->add_item("comb", "Combined-site sequence", [this](std::string arg) { startSeq(1); });
    _menu->add_item("uas", "Upper arm single-site sequence", [this](std::string arg) { startSeq(2); });
    _menu->add_item("uap", "Upper arm pairs sequence", [this](std::string arg) { startSeq(3); });
    _menu->add_item("abort", "Abort sequence", [this](std::string arg) { abortSeq(); });
    _menu->add_item("t", "Toggle priority lock", [this](std::string arg) { b_elbowPriority_ = !b_elbowPriority_; });

    if (c_useLedMatrix && robot_->user_feedback.leds->getLedCount() == 10 + 1) {
        robot_->user_feedback.leds->setLedCount(32 + 10 + 1);
        robot_->user_feedback.leds->set(LedStrip::none);
    }

    instructSeq_ = {};

    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        emgValues_[i] = 0;
    }
}

CybFeedback::~CybFeedback()
{
    stop_and_join();
}

void CybFeedback::cleanup()
{
    if (b_useElbow_) {
        robot_->joints.elbow_flexion->forward(0);
    }

    if (b_useTwoDofWrist_) {
        robot_->joints.twoDofWrist->releaseActuators();
    } else if (b_useOneDofWrist_) {
        robot_->joints.wrist_pronation->forward(0);
    }

    if (b_useHand_) {
        robot_->joints.hand_taska->makeContraction(TaskaHand::STOP);
        robot_->joints.hand_taska->analogOutput(0, 0);
        robot_->joints.hand_taska->analogOutput(1, 0);
    }

    robot_->user_feedback.leds->setBracelet(LedStrip::white);
    if (c_useLedMatrix) {
        robot_->user_feedback.leds->setRange(LedStrip::none, 0, 32);
    }
    file_.close();
}

bool CybFeedback::setup()
{
    const std::string extension = ".txt";

    if (instructSeq_.size() == 0) {
        std::cout << "Instruction sequence is empty!" << std::endl;
        return false;
    } else if (seqIndex_ == static_cast<int>(instructSeq_.size())) {
        std::cout << "Reached end of sequence" << std::endl;
        robot_->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
        return false;
    }

    // Show instruction
    std::string instructCode = instructSeq_[seqIndex_],
                instructStr = getInstruction(instructCode);
    std::cout << seqIndex_ + 1 << "\t| " << instructStr << std::endl;
    _mqtt.publish("sam/emg/instruct", instructStr);

    // Prepare logfile in which to record myo data
    std::string path = logPrefix_ + "_" + std::to_string(seqIndex_) + "_" + instructCode + extension;
    file_ = std::ofstream(path);
    if (!file_.good()) {
        critical() << "Failed to open " << path;
        return false;
    }

    seqIndex_++;

    robot_->user_feedback.leds->set(LedStrip::none);
    robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
    startTime_ = clock::now();

    return true;
}

void CybFeedback::loop(double dt, clock::time_point time)
{
    static double tmpEmgFilt[SAM::Sensors::c_nElectrodes] = {0.};
    static uint16_t tmpEmg[SAM::Sensors::c_nElectrodes][Cybathlon::c_filterOrder + 1] = { {0} },
                    emgFilt[SAM::Sensors::c_nElectrodes] = {0};
    static bool b_isWristLocked = false;

    double timeWithDelta = std::chrono::duration_cast<std::chrono::milliseconds>(time - startTime_).count();
    std::string activationStr = "";

    LedStrip::color colEmg1, colEmg2, colEmg7, colEmg8;  // Colors for upper arm feedback on LED matrix

    // Read and filter EMG signal
    robot_->sensors.readEmgChannels(emgValues_);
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

    // ## HAND
    // # EMG1
    if (emgValues_[0] > Cybathlon::c_emgTh[0] && emgValues_[0] > emgValues_[1]) {
        activationStr += "0";
        colEmg1 = LedStrip::red;
        if (handState_ != SAM::Joints::PRONAT_EXTEND_CLOSE && b_useHand_) {
            robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 2, 2);
            handState_ = SAM::Joints::PRONAT_EXTEND_CLOSE;
        }
    // # EMG2
    } else if (emgValues_[1] > Cybathlon::c_emgTh[1] && emgValues_[1] > emgValues_[0]) {
        activationStr += "1";
        colEmg2 = LedStrip::green;
        if (handState_ != SAM::Joints::SUPIN_FLEX_OPEN && b_useHand_) {
            robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 1, 2);
            handState_ = SAM::Joints::SUPIN_FLEX_OPEN;
        }
    // # STOP HAND
    } else {
        colEmg1 = LedStrip::none;
        colEmg2 = LedStrip::none;
        if (handState_ != SAM::Joints::STOP && b_useHand_) {
            robot_->joints.hand_taska->makeContraction(TaskaHand::STOP);
            handState_ = SAM::Joints::STOP;
        }
    }

    // ## ELBOW
    // # EMG3
    if (emgValues_[2] > Cybathlon::c_emgTh[2] &&
        emgValues_[4] < emgValues_[2] &&
        !(b_elbowPriority_ &&
          !(emgValues_[3] < emgValues_[2] + 500 &&
            emgValues_[5] < emgValues_[2] + 500))) {
        activationStr += "2";
        if (elbowState_ != SAM::Joints::SUPIN_FLEX_OPEN && b_useElbow_ && !robot_->btn2) {  // Flexion
            robot_->joints.elbow_flexion->set_velocity_safe(32);
            elbowState_ = SAM::Joints::SUPIN_FLEX_OPEN;
            if (b_elbowPriority_) {
                b_isWristLocked = true;
            }
        }
    // # EMG5
    } else if (emgValues_[4] > Cybathlon::c_emgTh[4] &&
               emgValues_[2] < emgValues_[4] &&
               !(b_elbowPriority_ &&
                 !(emgValues_[3] < emgValues_[4] - 500 &&
                   emgValues_[5] < emgValues_[4]))) {
        activationStr += "4";
        if (elbowState_ != SAM::Joints::PRONAT_EXTEND_CLOSE && b_useElbow_ && !robot_->btn2) {  // Extension
            robot_->joints.elbow_flexion->set_velocity_safe(-32);
            elbowState_ = SAM::Joints::PRONAT_EXTEND_CLOSE;
            if (b_elbowPriority_) {
                b_isWristLocked = true;
            }
        }
    // # STOP ELBOW
    } else if (elbowState_ != SAM::Joints::STOP && b_useElbow_) {
        robot_->joints.elbow_flexion->set_velocity_safe(0);
        elbowState_ = SAM::Joints::STOP;
        b_isWristLocked = false;
    }

    // ## WRIST
    // # EMG6
    if (emgValues_[5] > Cybathlon::c_emgTh[5] &&
        emgValues_[3] < emgValues_[5] - 500 &&
        !(b_elbowPriority_ &&
          !(emgValues_[2] < emgValues_[5] &&
            emgValues_[4] < emgValues_[5]))) {
        activationStr += "5";
        if (!b_isWristLocked && pronosupState_ != SAM::Joints::SUPIN_FLEX_OPEN) {  // Supination
            if (b_useTwoDofWrist_) {
                robot_->joints.twoDofWrist->setVelPronosup(10);
            } else if (b_useOneDofWrist_) {
                robot_->joints.wrist_pronation->forward(127);  // ~ 100°/s
            }
            if (b_useHand_) {
                robot_->joints.hand_taska->analogOutput(0, 1000);
            }
            pronosupState_ = SAM::Joints::SUPIN_FLEX_OPEN;
        }
    // # EMG4
    } else if (emgValues_[3] > Cybathlon::c_emgTh[3] &&
               emgValues_[5] < emgValues_[3] - 500 &&
               !(b_elbowPriority_ &&
                 !(emgValues_[2] < emgValues_[3] &&
                   emgValues_[4] < emgValues_[3]))) {
        activationStr += "3";
        if (!b_isWristLocked && pronosupState_ != SAM::Joints::PRONAT_EXTEND_CLOSE) {  // Pronation
            if (b_useTwoDofWrist_) {
                robot_->joints.twoDofWrist->setVelPronosup(-10);
            } else if (b_useOneDofWrist_) {
                robot_->joints.wrist_pronation->backward(127);
            }
            if (b_useHand_) {
                robot_->joints.hand_taska->analogOutput(0, 2000);
            }
            pronosupState_ = SAM::Joints::PRONAT_EXTEND_CLOSE;
        }
    // # STOP WRIST
    } else if (pronosupState_ != SAM::Joints::STOP) {
        if (b_useTwoDofWrist_) {
            robot_->joints.twoDofWrist->setVelPronosup(0);
        } else if (b_useOneDofWrist_) {
            robot_->joints.wrist_pronation->forward(0);
        }
        if (b_useHand_) {
            robot_->joints.hand_taska->analogOutput(0, 0);
        }
        pronosupState_ = SAM::Joints::STOP;
    }

    // ## EXTRA EMG
    // # EMG7
    if (emgValues_[6] > Cybathlon::c_emgTh[6] &&
        emgValues_[7] < Cybathlon::c_emgTh[7]) {
        activationStr += "6";
        colEmg7 = LedStrip::purple;
        if (flexorState_ != SAM::Joints::SUPIN_FLEX_OPEN) {  // Flexion
            if (b_useTwoDofWrist_) {
                robot_->joints.twoDofWrist->setVelFlexor(10);
            }
            if (b_useHand_) {
                robot_->joints.hand_taska->analogOutput(1, 1000);
            }
            flexorState_ = SAM::Joints::SUPIN_FLEX_OPEN;
        }
    // # EMG8
    } else if (emgValues_[7] > Cybathlon::c_emgTh[7] &&
               emgValues_[6] < Cybathlon::c_emgTh[6]) {
        activationStr += "7";
        colEmg8 = LedStrip::yellow;
        if (flexorState_ != SAM::Joints::PRONAT_EXTEND_CLOSE) {  // Extension
            if (b_useTwoDofWrist_) {
                robot_->joints.twoDofWrist->setVelFlexor(-10);
            }
            if (b_useHand_) {
                robot_->joints.hand_taska->analogOutput(1, 2000);
            }
            flexorState_ = SAM::Joints::PRONAT_EXTEND_CLOSE;
        }
    } else {
        colEmg7 = LedStrip::none;
        colEmg8 = LedStrip::none;
        if (flexorState_ != SAM::Joints::STOP) {
            if (b_useTwoDofWrist_) {
                robot_->joints.twoDofWrist->setVelFlexor(0);
            }
            if (b_useHand_) {
                robot_->joints.hand_taska->analogOutput(1, 0);
            }
            flexorState_ = SAM::Joints::STOP;
        }
    }

    // Update feedback on LED matrix
    if (c_useLedMatrix) {
        robot_->user_feedback.leds->set(LedStrip::getMatrix4Strips(colEmg1,
                                                                   colEmg8,
                                                                   colEmg7,
                                                                   colEmg2), 0);
    }

    // Write to logfile, publish EMG values with MQTT and show gauges
    std::string payload = "";
    file_ << timeWithDelta;
    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        file_ << "\t" << emgValues_[i];
        payload += std::to_string(emgValues_[i]) + ",";
    }
    _mqtt.publish("sam/emg/values1to8", payload);
    _mqtt.publish("sam/emg/act", activationStr);
    file_ << "\t" << (activationStr.size() > 0 ? activationStr : "-1") << std::endl;
}

void CybFeedback::startSeq(int ind)
{
    seqIndex_ = 0;
    instructSeq_.clear();
    // Load contents of file containing instruction sequence
    std::ifstream sequenceFile("/opt/" + c_filenameArr[ind] + ".txt");
    if (sequenceFile.is_open()) {
        std::string line;
        while (std::getline(sequenceFile, line)) {
            instructSeq_.push_back(line);
        }
        sequenceFile.close();
    } else {
        critical() << "Unable to open sequence file at path " << c_filenameArr[ind];
    }

    // Prepare prefix for logfiles
    std::string prefix = c_logfileBase + c_filenameArr[ind].substr(3);
    size_t prefixSize = prefix.size();
    int maxCnt = 0;
    for (auto const& dirEntry : std::filesystem::directory_iterator{"/opt/"}) {
        if (dirEntry.path().has_filename()) {
            std::string pathStr = dirEntry.path().filename();
            if (pathStr.substr(0, prefixSize) == prefix) {
                std::string cnt = pathStr.substr(prefixSize, pathStr.find_first_of("_") - 1);
                maxCnt = std::max(maxCnt, std::stoi(cnt));
            }
        }
    }
    logPrefix_ = prefix + std::to_string(maxCnt + 1);

    std::cout << "Loaded " << instructSeq_.size() << " instructions from " << c_filenameArr[ind] << std::endl;
    std::cout << "Recording data under \"" + logPrefix_ + "\" prefix" << std::endl;

    if (b_useElbow_) {
        if (!robot_->joints.elbow_flexion->is_calibrated()) {
            robot_->joints.elbow_flexion->calibrate();
        }
    }

    if (b_useTwoDofWrist_) {
        if (!robot_->joints.twoDofWrist->isCalibrated()) {
            robot_->joints.twoDofWrist->setEncodersZero();
        }
    }

    start();
}

void CybFeedback::abortSeq()
{
    stop_and_join();  // This also stops actuators and closes file
    seqIndex_ = 0;
    instructSeq_.clear();
    std::cout << "Current sequence aborted" << std::endl;
}

std::string CybFeedback::getInstruction(std::string code)
{
    std::string res = "";
    // Instruction code should contain either one or two digits
    if (code.size() > 0) {
        res += c_instructArr[std::stoi(code.substr(0, 1))];  // Instruction for first digit in code
        if (code.size() > 1) {  // In case of a second digit (dual-site command)
            res += " + " + c_instructArr[std::stoi(code.substr(1, 2))];  // Add instruction for second digit
        }
    }
    return res;
}
