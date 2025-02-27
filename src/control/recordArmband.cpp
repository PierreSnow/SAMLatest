#include "recordArmband.h"
#include "control/cybathlon.h"
#include "control/cybFeedback.h"
#include "utils/check_ptr.h"
#include <filesystem>
#include <algorithm>

RecordArmband::RecordArmband(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("RecordArmband", c_period / 1000.)
    , robot_(robot)
{
    if (!check_ptr(robot_)) {
        throw std::runtime_error("RecordArmband is missing components");
    }

    _menu->set_description("RecordArmband");
    _menu->set_code("recarm");
    _menu->add_item("n", "Next instruction", [this](std::string arg) { stop_and_join(); start(); });

    instructSeq_ = {};

    for (int i = 0; i < c_nElectrodes; i++) {
        emgValues_[i] = 0;
    }
}

RecordArmband::~RecordArmband()
{
    stop_and_join();
}

void RecordArmband::cleanup()
{
    file_.close();
}

bool RecordArmband::setup()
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
                instructStr = CybFeedback::getInstruction(instructCode);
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

void RecordArmband::loop(double dt, clock::time_point time)
{
    static double tmpEmgFilt[c_nElectrodes] = {0.};
    static int tmpEmg[c_nElectrodes][Cybathlon::c_filterOrder + 1] = { {0} },
               emgFilt[c_nElectrodes] = {0};

    double timeWithDelta = std::chrono::duration_cast<std::chrono::milliseconds>(time - startTime_).count();

    // Read and filter EMG signal
    readEmgChannels();
    for (int i = 0; i < c_nElectrodes; i++) {
        for (int j = Cybathlon::c_filterOrder; j > 0; j--) {
            tmpEmg[i][j] = tmpEmg[i][j - 1];
        }
        tmpEmg[i][0] = emgValues_[i];

        tmpEmgFilt[i] = 0.;
    }
    for (int i = 0; i < c_nElectrodes; i++) {
        for (int j = 0; j < Cybathlon::c_filterOrder + 1; j++) {
            tmpEmgFilt[i] = tmpEmgFilt[i] + static_cast<double>(tmpEmg[i][j]) * Cybathlon::c_filterCoef[j];
        }
        emgFilt[i] = static_cast<int>(tmpEmgFilt[i]);
    }
    if (Cybathlon::c_applyEmgFilter) {
        for (int i = 0; i < c_nElectrodes; i++) {
            emgValues_[i] = emgFilt[i];
        }
    }

    // Write to logfile, publish EMG values with MQTT and show gauges
    file_ << timeWithDelta;
    for (int i = 0; i < c_nElectrodes; i++) {
        file_ << "\t" << emgValues_[i];
    }
    std::string payload = std::to_string(emgValues_[0]) + "," + std::to_string(emgValues_[1]);
    payload += ",0,0,0,0,";  // Pad to eight values so that Web interface and PacSam still work
    payload += std::to_string(emgValues_[2]) + "," + std::to_string(emgValues_[3]);
    _mqtt.publish("sam/emg/values1to8", payload);
    int* vMax = std::max_element(emgValues_.begin(), emgValues_.end());
    int iMax = std::distance(emgValues_.begin(), vMax);
    std::string act = *vMax > c_emgTh[iMax] ? std::to_string(iMax) : "";
    _mqtt.publish("sam/emg/act", act);
}

void RecordArmband::startSeq(int ind)
{
    seqIndex_ = 0;
    instructSeq_.clear();
    // Load contents of file containing instruction sequence
    std::ifstream sequenceFile("/opt/" + c_seqFile + ".txt");
    if (sequenceFile.is_open()) {
        std::string line;
        while (std::getline(sequenceFile, line)) {
            instructSeq_.push_back(line);
        }
        sequenceFile.close();
    } else {
        critical() << "Unable to open sequence file at path " << c_seqFile;
    }

    // Prepare prefix for logfiles
    std::string prefix = c_logfileBase + c_seqFile;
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

    std::cout << "Loaded " << instructSeq_.size() << " instructions from " << c_seqFile << std::endl;
    std::cout << "Recording data under \"" + logPrefix_ + "\" prefix" << std::endl;

    if (!robot_->joints.elbow_flexion->is_calibrated())
        robot_->joints.elbow_flexion->calibrate();

    start();
}

void RecordArmband::readEmgChannels()
{
    const uint16_t config_global = ADS1015_REG_CONFIG_CQUE_NONE |     // Disable comparator (default)
                                   ADS1015_REG_CONFIG_CLAT_NONLAT |   // Non-latching (default)
                                   ADS1015_REG_CONFIG_CPOL_ACTVLOW |  // Alert/Rdy active low (default)
                                   ADS1015_REG_CONFIG_CMODE_TRAD |    // Traditional comparator (default)
                                   ADS1015_REG_CONFIG_DR_3300SPS |    // 3300 samples per second (ie 860sps for ADS1115)
                                   ADS1015_REG_CONFIG_MODE_SINGLE |   // Single-shot mode (default)
                                   robot_->sensors.adc0->getGain() |  // Set PGA/voltage range
                                   ADS1015_REG_CONFIG_OS_SINGLE;      // Set 'start single-conversion' bit

    const uint16_t config_c2 = config_global | ADS1015_REG_CONFIG_MUX_SINGLE_2; // Channel 2

    robot_->sensors.adc0->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);  // @SM check channels
    robot_->sensors.adc1->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);
    robot_->sensors.adc2->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);
    robot_->sensors.adc3->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);

    while (!(robot_->sensors.adc0->readRegister(ADS1015_REG_POINTER_CONFIG) >> 15))
        ;

    emgValues_[0] = robot_->sensors.adc0->readRegister(ADS1015_REG_POINTER_CONVERT);
    emgValues_[1] = robot_->sensors.adc1->readRegister(ADS1015_REG_POINTER_CONVERT);
    emgValues_[2] = robot_->sensors.adc2->readRegister(ADS1015_REG_POINTER_CONVERT);
    emgValues_[3] = robot_->sensors.adc3->readRegister(ADS1015_REG_POINTER_CONVERT);

    for (int i = 0; i < 4; i++) {
        if (emgValues_[i] > 60000) {
            emgValues_[i] = 0;
        }
    }
}
