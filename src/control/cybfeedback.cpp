#include "cybfeedback.h"
#include "ui/visual/ledstrip.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <filesystem>
#include <iostream>
#include <random>

CybFeedback::CybFeedback(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("CybFeedback", 0.04)
    , robot_(robot)
{
    if (!check_ptr(robot_->joints.elbow_flexion) || robot_->joints.elbow_flexion->address() != 0x83) {
        throw std::runtime_error("CybFeedback prototype is missing components");
    }

    _menu->set_description("CybFeedback");
    _menu->set_code("cybf");

    for (int i = 0; i < c_nElectrodes; i++) {
        emgValues_[i] = 0;
    }
}

CybFeedback::~CybFeedback()
{
    stop_and_join();
}

void CybFeedback::cleanup()
{
    robot_->user_feedback.leds->set(LedStrip::white, 10);
    file_.close();
}

bool CybFeedback::setup()
{
    const std::string logfileBase = "myo_cybFeedback",
                      extension = ".txt",
                      sequenceFilePath = "/opt/instructSeq.txt";

    // Load contents of file containing instruction sequence
    std::ifstream sequenceFile(sequenceFilePath);
    if (sequenceFile.is_open()) {
        std::string line;
        while (std::getline(sequenceFile, line)) {
            instructCodeSequence_.push_back(line);
        }
        sequenceFile.close();
        // Shuffle instructions
        std::random_device rngSeed;
        std::mt19937 randNumGen = std::mt19937(rngSeed());
        std::shuffle(instructCodeSequence_.begin(), instructCodeSequence_.end(), randNumGen);
    } else {
        critical() << "Unable to open sequence file at path " << sequenceFilePath;
        return false;
    }

    // Prepare logfile in which to record myo data
    std::string suffix, path;
    int cntfile_ = 0;
    do {
        ++cntfile_;
        suffix = "_" + std::to_string(cntfile_);
        path = logfileBase + suffix + extension;
    } while (std::filesystem::exists(path));
    file_ = std::ofstream(path);
    if (!file_.good()) {
        critical() << "Failed to open" << path;
        return false;
    }

    robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
    startTime_ = clock::now();
    return true;
}

void CybFeedback::loop(double dt, clock::time_point time)
{
    const int instructCyclePeriod = 25 * 10;    // 10s
    const int execPhaseDuration = 25 * 5;       // 5s
    const int instructBlinkPeriod = 25 * 1;     // 1s
    const int instructShowDuration = 25 * 0.6;  // 0.6s

    static uint16_t tmpEmg[c_nElectrodes][c_filterOrder + 1] = { {0} };
    static double tmpEmgFilt[c_nElectrodes] = {0.};
    static uint16_t emgFilt[c_nElectrodes] = {0};
    static int loopCnt = 0;
    static std::string instructCode = instructCodeSequence_.at(0);

    double timeWithDelta = std::chrono::duration_cast<std::chrono::microseconds>(time - startTime_).count();
    LedStrip::color elbowCol, wristCol;
    std::string activationStr = "";

    // Read and filter EMG signal
    readAllADC();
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
    for (int i = 0; i < c_nElectrodes; i++) {
        emgValues_[i] = emgFilt[i];
    }

    // Elbow control: EMG3 and EMG5
    if (emgValues_[2] > c_emgTh[2] &&  // EMG3 activation
        // emgValues_[3] < emgValues_[2] + 500 &&
        // emgValues_[5] < emgValues_[2] + 500 &&
        emgValues_[4] < emgValues_[2]) {
        elbowCol = c_FlexPronatColor;
        activationStr += "2";
    } else if (emgValues_[4] > c_emgTh[4] &&  // EMG5 activation
        // emgValues_[3] < emgValues_[4] - 500 &&
        // emgValues_[5] < emgValues_[4] &&
        emgValues_[2] < emgValues_[4]) {
        elbowCol = c_ExtSupinColor;
        activationStr += "4";
    } else {
        elbowCol = LedStrip::none;
    }

    // Wrist rotator control: EMG4 and EMG6
    if (emgValues_[5] > c_emgTh[5] &&  // EMG6 activation
        // emgValues_[2] < emgValues_[5] &&
        // emgValues_[4] < emgValues_[5] &&
        emgValues_[3] < emgValues_[5] - 500) {
        wristCol = c_ExtSupinColor;
        activationStr += "5";
    } else if (emgValues_[3] > c_emgTh[3] &&  // EMG4 activation
        // emgValues_[2] < emgValues_[3] &&
        // emgValues_[4] < emgValues_[3] &&
        emgValues_[5] < emgValues_[3] - 500) {
        wristCol = c_FlexPronatColor;
        activationStr += "3";
    } else {
        wristCol = LedStrip::none;
    }

    if (emgValues_[0] > c_emgTh[0] && emgValues_[0] > emgValues_[1]) {
        activationStr += "0";
    } else if (emgValues_[1] > c_emgTh[1] && emgValues_[1] > emgValues_[0]) {
        activationStr += "1";
    }

    // Write to logfile, publish EMG values with MQTT and show gauges
    file_ << timeWithDelta << "\t" << loopCnt;
    for (int i = 0; i < c_nElectrodes; i++) {
        _mqtt.publish("sam/emg/time/" + std::to_string(i), std::to_string(emgValues_[i]));
        _mqtt.publish("sam/emg/gauge/" + std::to_string(i), std::to_string((100 * emgValues_[i]) / c_emgTh[i]));
        file_ << "\t" << emgValues_[i];
        std::cout << fillGauge(c_channelSwap[i]);  // Gauge order is different from electrode order
    }
    _mqtt.publish("sam/emg/act", activationStr);

    // Show instructions
    if (loopCnt / instructCyclePeriod < static_cast<int>(instructCodeSequence_.size())) {
        std::string fullInstruction = "";
        if ((loopCnt / execPhaseDuration) % 2 == 1) {  // Execution phase: continuous display
            file_ << instructCode;
            fullInstruction = "Faire:\t" + getInstruction(instructCode);
            std::cout << fullInstruction;
            // Move on to next instruction right before next cycle
            if (loopCnt % instructCyclePeriod == instructCyclePeriod - 1) {
                instructCode = instructCodeSequence_.at((loopCnt + 1) / 250);
            }
        } else {  // Preparation phase: intermittent display
            file_ << -1;
            if ((loopCnt % instructBlinkPeriod) < instructShowDuration) {
                fullInstruction = "Suivant:\t" + getInstruction(instructCode);
                std::cout << fullInstruction;
            }
        }
        _mqtt.publish("sam/emg/instruct", fullInstruction);
    }  // Nothing is displayed if sub-program has gone through all instructions
    std::cout << std::endl;

    updateLed(elbowCol, wristCol);
    loopCnt++;
}

std::string CybFeedback::fillGauge(int iEmg)
{
    std::string res = std::to_string(iEmg + 1);

    if (emgValues_[iEmg] >= c_emgTh[iEmg]) {
        res += "========X   ";
    } else {
        int rep = 10 * std::max(0, static_cast<int>(emgValues_[iEmg])) / c_emgTh[iEmg];  // From 0 to 9
        res += std::string(rep, '=') + std::string(9 - rep, ' ') + "   ";
    }
    return res;
}

std::string CybFeedback::getInstruction(std::string code)
{
    const std::array<std::string, 6> instructArr = {"Fermer main", "Ouvrir main",
                                                    "Gauche poignet", "Fléchir coude",
                                                    "Droite poignet", "Étendre coude"};

    std::string res = "";
    // Instruction code should contain either one or two digits
    if (code.size() > 0) {
        res += instructArr[std::stoi(code.substr(0, 1))];  // Instruction for first digit in code
        if (code.size() > 1) {  // In case of a second digit (dual-site command)
            res += " + " + instructArr[std::stoi(code.substr(1, 2))];  // Add instruction for second digit
        }
    }
    return res;
}

void CybFeedback::updateLed(LedStrip::color elbowColor, LedStrip::color wristColor)
{
    // 10-LED strip is split in half
    std::vector<LedStrip::color> colVec(5, elbowColor);
    colVec.insert(colVec.end(), 5, wristColor);
    // Add 11th element to avoid edge effects on 10th LED
    colVec.push_back(LedStrip::none);

    robot_->user_feedback.leds->set(colVec);
}

void CybFeedback::readAllADC() // Optimized function to read 6 electrodes
{
    /* Channel allocation
       EMG1 = A0C2
       EMG2 = A0C3
       EMG3 = A2C2
       EMG4 = A2C0
       EMG5 = A3C2
       EMG6 = A3C0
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
    // robot_->sensors.adc1->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);
    robot_->sensors.adc2->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);
    robot_->sensors.adc3->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);

    // Wait for conversion to complete
    while (!(robot_->sensors.adc0->readRegister(ADS1015_REG_POINTER_CONFIG) >> 15))
        ;

    // Read the conversion results
    emgValues_[0] = robot_->sensors.adc0->readRegister(ADS1015_REG_POINTER_CONVERT);
    emgValues_[2] = robot_->sensors.adc2->readRegister(ADS1015_REG_POINTER_CONVERT);
    emgValues_[4] = robot_->sensors.adc3->readRegister(ADS1015_REG_POINTER_CONVERT);
    // emgValues_[6] = robot_->sensors.adc1->readRegister(ADS1015_REG_POINTER_CONVERT);

    // SECOND SALVO
    robot_->sensors.adc0->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c3);
    // robot_->sensors.adc1->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c0);
    robot_->sensors.adc2->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c0);
    robot_->sensors.adc3->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c0);

    while (!(robot_->sensors.adc0->readRegister(ADS1015_REG_POINTER_CONFIG) >> 15))
        ;

    emgValues_[1] = robot_->sensors.adc0->readRegister(ADS1015_REG_POINTER_CONVERT);
    emgValues_[3] = robot_->sensors.adc2->readRegister(ADS1015_REG_POINTER_CONVERT);
    emgValues_[5] = robot_->sensors.adc3->readRegister(ADS1015_REG_POINTER_CONVERT);
    // emgValues_[7] = robot_->sensors.adc1->readRegister(ADS1015_REG_POINTER_CONVERT);

    // Apply upper threshold to raw values
    for (int i = 0; i < c_nElectrodes; i++) {
        if (emgValues_[i] > 60000) {
            emgValues_[i] = 0;
        }
    }
}
