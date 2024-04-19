#include "cybFeedback.h"
#include "ui/visual/ledstrip.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <filesystem>
#include <iostream>
#include <algorithm>

CybFeedback::CybFeedback(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("CybFeedback", c_period / 1000.)
    , robot_(robot)
{
    if (!check_ptr(robot_->joints.elbow_flexion) || robot_->joints.elbow_flexion->address() != 0x83) {
        throw std::runtime_error("CybFeedback prototype is missing components");
    }

    _menu->set_description("CybFeedback");
    _menu->set_code("cybf");

    // Prepare RNG
    std::random_device rngSeed;
    randNumGen_ = std::mt19937(rngSeed());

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
    robot_->user_feedback.leds->setBracelet(LedStrip::white);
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
            instructSequence_.push_back(line);
        }
        sequenceFile.close();
        instructSequence_ = shuffleSequence();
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
    loopCnt_ = 0;

    return true;
}

void CybFeedback::loop(double dt, clock::time_point time)
{
    // N.B.: All durations are given in number of timesteps (ms divided by loop period)
    const int
        prepBlinkPeriod = 1000 / c_period,           // 1s
        prepShowDuration = 600 / c_period,           // 0.6s
        prepPhaseDuration = prepBlinkPeriod * 10,    // 10s   These two values should be
        instructCyclePeriod = prepBlinkPeriod * 15;  // 15s  multiples of prepBlinkPeriod

    static uint16_t tmpEmg[c_nElectrodes][c_filterOrder + 1] = { {0} };
    static double tmpEmgFilt[c_nElectrodes] = {0.};
    static uint16_t emgFilt[c_nElectrodes] = {0};

    double timeWithDelta = std::chrono::duration_cast<std::chrono::milliseconds>(time - startTime_).count();
    LedStrip::color elbowCol, wristCol;
    std::string activationStr = "";

    // Read and filter EMG signal
    readSixEmg();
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

    if (emgValues_[0] > c_emgTh[0] && emgValues_[0] > emgValues_[1]) {
        activationStr += "0";
    } else if (emgValues_[1] > c_emgTh[1] && emgValues_[1] > emgValues_[0]) {
        activationStr += "1";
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

    // Write to logfile, publish EMG values with MQTT and show gauges
    file_ << timeWithDelta << "\t" << loopCnt_;
    for (int i = 0; i < c_nElectrodes; i++) {
        _mqtt.publish("sam/emg/time/" + std::to_string(i), std::to_string(emgValues_[i]));
        _mqtt.publish("sam/emg/gauge/" + std::to_string(i), std::to_string((100 * emgValues_[i]) / c_emgTh[i]));
        file_ << "\t" << emgValues_[i];
        std::cout << fillGauge(c_channelSwap[i]);  // Gauge order is different from electrode order
    }
    _mqtt.publish("sam/emg/act", activationStr);
    file_ << "\t" << (activationStr.size() > 0 ? activationStr : "-1");

    // Show instructions
    if (instructSequence_.size() > 0) {
        std::string instructCode = instructSequence_.back();
        std::string fullInstruction = "";
        if ((loopCnt_ % instructCyclePeriod) > prepPhaseDuration) {  // Execution phase: continuous display
            file_ << "\t" << instructCode << std::endl;
            fullInstruction = "Faire:\t" + getInstruction(instructCode);
            std::cout << fullInstruction;
            // Move on to next instruction right before next cycle
            if (loopCnt_ % instructCyclePeriod == instructCyclePeriod - 1) {
                instructSequence_.pop_back();
            }
        } else {  // Preparation phase: intermittent display
            file_ << "\t" << "-" << instructCode << std::endl;  // Indicate that no action is expected
            if ((loopCnt_ % prepBlinkPeriod) < prepShowDuration) {
                fullInstruction = "Suivant:\t" + getInstruction(instructCode);
                std::cout << fullInstruction;
            }
        }
        _mqtt.publish("sam/emg/instruct", fullInstruction);
    }
    std::cout << std::endl;

    updateLed(elbowCol, wristCol);
    loopCnt_++;
}

std::vector<std::string> CybFeedback::shuffleSequence()
{
    uint32_t seqSize = instructSequence_.size();
    std::vector<std::string>
        baseSequence,  // Shrinking sequence: items that have yet to be drawn
        newSequence;   // Expanding sequence: items that have been drawn so far

    // Shuffle while ensuring that successive instructions have no muscle site in common
    bool isSequenceValid = false;
    while (!isSequenceValid) {
        // Reset sequences to non-shuffled vector and empty vector, respectively
        baseSequence = std::vector<std::string>(seqSize, "");
        std::copy(instructSequence_.begin(), instructSequence_.end(), baseSequence.begin());
        newSequence.clear();
        // Draw first item
        std::shuffle(baseSequence.begin(), baseSequence.end(), randNumGen_);
        newSequence.push_back(baseSequence.back());
        baseSequence.pop_back();
        // Draw next items until no longer possible
        bool isDrawStuck = false;  // If instruction drawing process is stuck
        while (baseSequence.size() > 0 && !isDrawStuck) {
            uint32_t nShifts = 0;
            while (!checkSuccessiveCodes(newSequence.back(), baseSequence.back()) && nShifts < seqSize) {
                // Go through shrinking sequence by cycling items
                baseSequence.insert(baseSequence.begin(), baseSequence.back());
                baseSequence.pop_back();
                nShifts++;
            }
            // If a suitable item was found, pass it from shrinking sequence to expanding sequence
            if (nShifts < seqSize) {
                newSequence.push_back(baseSequence.back());
                baseSequence.pop_back();
            } else {
                isDrawStuck = true;
            }  // Otherwise, no suitable item is left in shrinking sequence
        }      // and the draw must be redone from start
        isSequenceValid = !isDrawStuck;
    }

    return newSequence;
}

bool CybFeedback::checkSuccessiveCodes(std::string code1, std::string code2)
{
    // Check if no character is present in both codes
    std::vector<char> inter;
    std::set_intersection(code1.begin(), code1.end(),
                          code2.begin(), code2.end(),
                          std::back_inserter(inter));

    // Successive codes are valid only if intersection is empty
    return (inter.size() == 0);
}

std::string CybFeedback::getInstruction(std::string code)
{
    const std::array<std::string, 6> instructArr = {"Fermer main", "Ouvrir main",
                                                    "Fléchir coude", "Gauche poignet",
                                                    "Étendre coude", "Droite poignet"};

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

void CybFeedback::updateLed(LedStrip::color elbowColor, LedStrip::color wristColor)
{
    // 10-LED strip is split in half
    std::vector<LedStrip::color> colVec(5, elbowColor);
    colVec.insert(colVec.end(), 5, wristColor);

    robot_->user_feedback.leds->setBracelet(colVec);
}

void CybFeedback::readSixEmg() // Optimized function to read 6 electrodes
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
