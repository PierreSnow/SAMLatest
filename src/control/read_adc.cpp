#include "read_adc.h"
#include "algo/myocontrol.h"
#include "ui/visual/ledstrip.h"
#include <filesystem>
#include <iostream>
#include "utils/check_ptr.h"

ReadADC::ReadADC(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Read ADC", .025)
    , robot_(robot)
{
    _menu->set_description("Read ADC");
    _menu->set_code("adc");
}

ReadADC::~ReadADC()
{
    stop_and_join();
}

bool ReadADC::setup()
{
    robot_->user_feedback.leds->setBracelet(LedStrip::white);

    for (uint16_t i = 0; i < Cybathlon::c_nElectrodes; i++) {
        emgValues_[i] = 0;
    }

    if (saveData) {
        std::string filename("myo");
        std::string suffix;

        int cnt = 0;
        std::string extension(".txt");
        do {
            ++cnt;
            suffix = "_" + std::to_string(cnt);
        } while (std::filesystem::exists(filename + suffix + extension));

        _file = std::ofstream(filename + suffix + extension);
        if (!_file.good()) {
            critical() << "Failed to open" << (filename + suffix + extension);
            return false;
        }
    }

    _start_time = clock::now();
    return true;
}

void ReadADC::loop(double, clock::time_point time)
{
    double timeWithDelta = std::chrono::duration_cast<std::chrono::microseconds>(time - _start_time).count();

    for (uint16_t i = 0; i < Cybathlon::c_nElectrodes; i++) {
        emgValues_[i] = 0;
    }

    if (robot_->sensors.myoband) {
        if (robot_->sensors.myoband->connected()) {
            std::vector<int32_t> rms = robot_->sensors.myoband->get_emgs_rms();
            if (rms.size() < 8)
                return;
            for (uint16_t i = 0; i < Cybathlon::c_nElectrodes; i++) {
                emgValues_[i] = rms[i];
            }
        } else {
            readAllADC();
        }
    }  else {
        readAllADC();
    }

    //Publish EMG values with MQTT and terminal
    static bool publish = 1;
    if (publish) {
        for (uint16_t i = 0; i < Cybathlon::c_nElectrodes; i++) {
            _mqtt.publish("sam/emg/time/" + std::to_string(i), std::to_string(emgValues_[i]));
            std::cout << emgValues_[i] << "\t";
        }
        std::cout << std::endl;
    }
    publish = !publish;

    // Write in .txt file
    if (saveData) {
    _file << timeWithDelta << "\t" << emgValues_[0] << "\t" << emgValues_[1] << "\t" << emgValues_[2] << "\t" << emgValues_[3];
    _file << "\t" << emgValues_[4] << "\t" << emgValues_[5] << "\t" << emgValues_[6] << "\t" << emgValues_[7];
    _file << std::endl;
    }
}

void ReadADC::cleanup()
{
    _file.close();
}

void ReadADC::readAllADC() // Optimized function to read all 8 electrodes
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
    for (int i = 0; i < Cybathlon::c_nElectrodes; i++) {
        if (emgValues_[i] > 60000) {
            emgValues_[i] = 0;
        }
    }
}
