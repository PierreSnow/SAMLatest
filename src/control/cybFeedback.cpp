#include "cybFeedback.h"
#include "ui/visual/ledstrip.h"
#include "utils/check_ptr.h"
#include <filesystem>
#include <algorithm>
#include <iomanip>

CybFeedback::CybFeedback(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("CybFeedback", c_period / 1000.)
    , robot_(robot)
{
    if (!check_ptr(robot_->joints.elbow_flexion, robot_->joints.hand_taska) ||
        robot_->joints.elbow_flexion->address() != 0x83) {
        throw std::runtime_error("CybFeedback prototype is missing components");
    }

    _menu->set_description("CybFeedback");
    _menu->set_code("cybf");
    _menu->add_item("n", "Next instruction", [this](std::string arg) { stop_and_join(); start(); });
    _menu->add_item("sing", "Single-site sequence", [this](std::string arg) { loadSeq(0); start(); });
    _menu->add_item("comb", "Combined-site sequence", [this](std::string arg) { loadSeq(1); start(); });
    _menu->add_item("bictric", "Biceps-triceps sequence", [this](std::string arg) { loadSeq(2); start(); });
    _menu->add_item("t", "Toggle priority lock", [this](std::string arg) { b_elbowPriority_ = !b_elbowPriority_; });

    _menu->add_item(robot_->joints.elbow_flexion->menu());
    _menu->add_item(robot_->joints.wrist_pronation->menu());
    _menu->add_item(robot_->joints.hand_taska->menu());

    instructSeq_ = {};

    if (c_useLedMatrix) {
        robot_->user_feedback.leds->setLedCount(32 + 10 + 1);
        robot_->user_feedback.leds->set(LedStrip::none);
    }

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
    robot_->joints.elbow_flexion->forward(0);
    robot_->joints.wrist_pronation->forward(0);
    robot_->joints.hand_taska->makeContraction(TaskaHand::STOP);
    robot_->user_feedback.leds->setRange(LedStrip::none, 0, 32);
    robot_->user_feedback.leds->setBracelet(LedStrip::white);
    file_.close();
}

bool CybFeedback::setup()
{
    const std::string logfileBase = "cybFeedback_",
                      extension = ".txt";

    if (instructSeq_.size() == 0) {
        std::cout << "Instruction sequence is empty!" << std::endl;
        return false;
    } else if (seqIndex_ == static_cast<int>(instructSeq_.size()) - 1) {
        std::cout << "Reached end of sequence" << std::endl;
        return false;
    }

    if (!robot_->joints.elbow_flexion->is_calibrated())
        robot_->joints.elbow_flexion->calibrate();

    // Show instruction
    std::string instructCode = instructSeq_[++seqIndex_],
                instructStr = getInstruction(instructCode);
    std::cout << seqIndex_ << "\t| " << instructStr << std::endl;
    _mqtt.publish("sam/emg/instruct", instructStr);

    // Prepare logfile in which to record myo data
    std::ostringstream path;
    time_t t = std::time(nullptr);
    tm* timeinfo = std::localtime(&t);
    path << logfileBase << std::put_time(timeinfo, "%H-%M_");
    path << seqIndex_ << "_" << instructCode << extension;
    file_ = std::ofstream(path.str());
    if (!file_.good()) {
        critical() << "Failed to open" << path.str();
        return false;
    }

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
    static ActuatorState elbowState = STOP,
                         pronosupState = STOP,
                         handState = STOP;

    double timeWithDelta = std::chrono::duration_cast<std::chrono::milliseconds>(time - startTime_).count();
    std::string activationStr = "";

    // Read and filter EMG signal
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
            // 4-level scale relative to corresponding threshold
            emgLevels[i] = std::min(4, (4 * emgValues_[i]) / Cybathlon::c_emgTh[i]);
        }
    }

    // ## HAND
    // # EMG1
    if (emgValues_[0] > Cybathlon::c_emgTh[0] && emgValues_[0] > emgValues_[1]) {
        activationStr += "1";
        if (handState != SUPIN_FLEX_CLOSE) {
            robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 2, 5);
            handState = SUPIN_FLEX_CLOSE;
        }
    // # EMG2
    } else if (emgValues_[1] > Cybathlon::c_emgTh[1] && emgValues_[1] > emgValues_[0]) {
        activationStr += "2";
        if (handState != PRONAT_EXTEND_OPEN) {
            robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 1, 5);
            handState = PRONAT_EXTEND_OPEN;
        }
    }
    // # STOP HAND
    else if (handState != STOP) {
        robot_->joints.hand_taska->makeContraction(TaskaHand::STOP);
        handState = STOP;
    }

    // ## ELBOW
    // # EMG3
    if (emgValues_[2] > Cybathlon::c_emgTh[2] &&
        emgValues_[4] < emgValues_[2] &&
        !(b_elbowPriority_ &&
          !(emgValues_[3] < emgValues_[2] + 500 &&
            emgValues_[5] < emgValues_[2] + 500))) {
        activationStr += "3";
        if (elbowState != SUPIN_FLEX_CLOSE) {  // Flexion
            robot_->joints.elbow_flexion->set_velocity_safe(32);
            elbowState = SUPIN_FLEX_CLOSE;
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
        activationStr += "5";
        if (elbowState != PRONAT_EXTEND_OPEN) {  // Extension
            robot_->joints.elbow_flexion->set_velocity_safe(-32);
            elbowState = PRONAT_EXTEND_OPEN;
            if (b_elbowPriority_) {
                b_isWristLocked = true;
            }
        }
    }
    // # STOP ELBOW
    else if (elbowState != STOP) {
        robot_->joints.elbow_flexion->set_velocity_safe(0);
        elbowState = STOP;
        b_isWristLocked = false;
    }

    // ## WRIST
    // # EMG6
    if (!b_isWristLocked &&
        emgValues_[5] > Cybathlon::c_emgTh[5] &&
        emgValues_[3] < emgValues_[5] - 500 &&
        !(b_elbowPriority_ &&
            !(emgValues_[2] < emgValues_[5] &&
            emgValues_[4] < emgValues_[5]))) {
        activationStr += "6";
        if (pronosupState != SUPIN_FLEX_CLOSE) {  // Supination
            robot_->joints.wrist_pronation->forward(127);  // ~ 100°/s
        }
        pronosupState = SUPIN_FLEX_CLOSE;
    }
    // # EMG4
    else if (!b_isWristLocked &&
                emgValues_[3] > Cybathlon::c_emgTh[3] &&
                emgValues_[5] < emgValues_[3] - 500 &&
                !(b_elbowPriority_ &&
                    !(emgValues_[2] < emgValues_[3] &&
                    emgValues_[4] < emgValues_[3]))) {
        activationStr += "4";
        if (pronosupState != PRONAT_EXTEND_OPEN) {  // Pronation
            robot_->joints.wrist_pronation->backward(127);
        }
        pronosupState = PRONAT_EXTEND_OPEN;
    }
    // # STOP WRIST
    else if (pronosupState != STOP) {
        robot_->joints.wrist_pronation->forward(0);
        pronosupState = STOP;
    }

    // ## EXTRA EMG
    // # EMG7
    if (emgValues_[6] > Cybathlon::c_emgTh[6] && emgValues_[6] > emgValues_[7]) {
        activationStr += "7";
        robot_->user_feedback.leds->set(LedStrip::getMatrixHalves(LedStrip::blue, LedStrip::none));
    // # EMG8
    } else if (emgValues_[7] > Cybathlon::c_emgTh[7] && emgValues_[7] > emgValues_[6]) {
        activationStr += "8";
        robot_->user_feedback.leds->set(LedStrip::getMatrixHalves(LedStrip::none, LedStrip::red));
    } else {
        robot_->user_feedback.leds->set(LedStrip::none);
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

void CybFeedback::loadSeq(int ind)
{
    seqIndex_ = 0;
    instructSeq_.clear();
    // Load contents of file containing instruction sequence
    std::ifstream sequenceFile("/opt/" + c_filenameArr[ind]);
    if (sequenceFile.is_open()) {
        std::string line;
        while (std::getline(sequenceFile, line)) {
            instructSeq_.push_back(line);
        }
        sequenceFile.close();
        std::cout << "Loaded " << instructSeq_.size() << " instructions from " << c_filenameArr[ind] << std::endl;
    } else {
        critical() << "Unable to open sequence file at path " << c_filenameArr[ind];
    }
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
