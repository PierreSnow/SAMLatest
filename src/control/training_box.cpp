#include "training_box.h"
#include "ui/visual/ledstrip.h"
#include <iostream>

TrainingBox::TrainingBox(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Training Box", .025)
    , _robot(robot)
{
    _menu->set_description("Training Box");
    _menu->set_code("train");

    _th[0] = 3500;
    _th[1] = 3500;
    _th[2] = 3000;
    _th[3] = 2500;
    _th[4] = 1200;
    _th[5] = 2500;

    _filter_coef[0] = 0.1881;
    _filter_coef[1] = 0.3428;
    _filter_coef[2] = 0.3428;
    _filter_coef[3] = 0.1881;
}

TrainingBox::~TrainingBox()
{
    stop_and_join();
}


void TrainingBox::readAllADC() //Optimized function to read all 6 electrodes
{
    // Set configuration bits
    uint16_t config_global = ADS1015_REG_CONFIG_CQUE_NONE | // Disable the comparator (default val)
        ADS1015_REG_CONFIG_CLAT_NONLAT | // Non-latching (default val)
        ADS1015_REG_CONFIG_CPOL_ACTVLOW | // Alert/Rdy active low   (default val)
        ADS1015_REG_CONFIG_CMODE_TRAD | // Traditional comparator (default val)
        ADS1015_REG_CONFIG_DR_3300SPS | // 3300 samples per second (ie 860sps pour un ADS1115)
        ADS1015_REG_CONFIG_MODE_SINGLE | // Single-shot mode (default)
        _robot->sensors.adc0->getGain() | //Set PGA/voltage range
        ADS1015_REG_CONFIG_OS_SINGLE; // Set 'start single-conversion' bit

    uint16_t config_c0 = config_global | ADS1015_REG_CONFIG_MUX_SINGLE_0; //for channel 0
    //uint16_t config_c1 = config_global | ADS1015_REG_CONFIG_MUX_SINGLE_1; //for channel 1
    uint16_t config_c2 = config_global | ADS1015_REG_CONFIG_MUX_SINGLE_2; //for channel 2
    uint16_t config_c3 = config_global | ADS1015_REG_CONFIG_MUX_SINGLE_3; //for channel 3

    //Write config register to the ADC
    _robot->sensors.adc0->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);
    _robot->sensors.adc2->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);
    _robot->sensors.adc3->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);

    // Wait for the conversion to complete
    while (!(_robot->sensors.adc0->readRegister(ADS1015_REG_POINTER_CONFIG) >> 15))
        ;

    // Read the conversion results
    _electrodes[0] = _robot->sensors.adc0->readRegister(ADS1015_REG_POINTER_CONVERT);
    _electrodes[2] = _robot->sensors.adc2->readRegister(ADS1015_REG_POINTER_CONVERT);
    _electrodes[4] = _robot->sensors.adc3->readRegister(ADS1015_REG_POINTER_CONVERT);

    //Write config register to the ADC
    _robot->sensors.adc0->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c3);
    _robot->sensors.adc2->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c0);
    _robot->sensors.adc3->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c0);

    // Wait for the conversion to complete
    while (!(_robot->sensors.adc0->readRegister(ADS1015_REG_POINTER_CONFIG) >> 15))
        ;

    // Read the conversion results
    _electrodes[1] = _robot->sensors.adc0->readRegister(ADS1015_REG_POINTER_CONVERT);
    _electrodes[3] = _robot->sensors.adc2->readRegister(ADS1015_REG_POINTER_CONVERT);
    _electrodes[5] = _robot->sensors.adc3->readRegister(ADS1015_REG_POINTER_CONVERT);
}

bool TrainingBox::setup()
{
    _robot->user_feedback.leds->set(LedStrip::white, 11);

    for (uint16_t i = 0; i < _n_electrodes; i++) {
        _electrodes[i] = 0;
    }

    return true;
}

void TrainingBox::loop(double, clock::time_point time)
{
    static std::vector<LedStrip::color> colors(11, LedStrip::white);
    static uint16_t tmp_elec[_n_electrodes][_order_filter + 1] = { { 0 } };
    static uint16_t elec_filt[_n_electrodes] = { 0 };
    static double tmp_elec_filt[_n_electrodes] = { 0. };

    readAllADC();

    //Filter EMG signal
    for (int i = 0; i < _n_electrodes; i++) {
        for (int j = _order_filter; j > 0; j--) {
            tmp_elec[i][j] = tmp_elec[i][j - 1];
        }
        tmp_elec[i][0] = _electrodes[i];
        tmp_elec_filt[i] = 0.;
    }
    for (int i = 0; i < _n_electrodes; i++) {
        for (int j = 0; j < _order_filter + 1; j++) {
            tmp_elec_filt[i] = tmp_elec_filt[i] + static_cast<double>(tmp_elec[i][j]) * _filter_coef[j];
        }
        elec_filt[i] = static_cast<uint16_t>(tmp_elec_filt[i]);
    }
    for (int i = 0; i < _n_electrodes; i++) {
        _electrodes[i] = elec_filt[i];
    }

    //Publish EMG values with MQTT
    for (uint16_t i = 0; i < _n_electrodes; i++) {
        _mqtt.publish("sam/emg/time/" + std::to_string(i), std::to_string(_electrodes[i]));
        std::cout << _electrodes[i] << "\t";
    }
    std::cout << std::endl;

    //Elbow and wrist electrodes
    if (_electrodes[2] > _th[2] && _electrodes[3] < _electrodes[2] + 500 && _electrodes[4] < _electrodes[2] && _electrodes[5] < _electrodes[2] + 500) { //EMG3 activation
        colors[2] = LedStrip::LedStrip::purple;
    } else if (_electrodes[4] > _th[4] && _electrodes[2] < _electrodes[4] && _electrodes[3] < _electrodes[4] && _electrodes[5] < _electrodes[4]) { //EMG5 activation
        colors[4] = LedStrip::LedStrip::purple;
    } else if (_electrodes[5] > _th[5] && _electrodes[2] < _electrodes[5] && _electrodes[3] < (_electrodes[5] + 500) && _electrodes[4] < _electrodes[5]) { //EMG6 activation
        colors[5] = LedStrip::LedStrip::purple;
    } else if (_electrodes[3] > _th[3] && _electrodes[2] < _electrodes[3] && _electrodes[4] < _electrodes[3] && (_electrodes[5] < _electrodes[3] - 500)) { //EMG4 activation
        colors[3] = LedStrip::LedStrip::purple;
    }

    //Electrodes main
    static int previous = 0;
    static int cnt = 0;
    if (_electrodes[0] > _th[0] && _electrodes[1] < _electrodes[0]) { //si contraction emg1
        colors[0] = LedStrip::LedStrip::purple;
        if (previous==0) { //si on était dans un état neutre
            previous = 11;
            cnt = 1;
        } else if (previous==11) { // si on avait déjà une contraction avant
            if (cnt>20) { //si la contraction est trop longue
                previous = 19;
            } else {
                cnt++;
            }
        } else if (previous==01) { // si on était dans la transition entre les 2 contractions
            if (cnt<15) { //si la transition était trop courte
                previous = 0;
            } else { // si la transition avant une durée correcte, on passe à la deuxième contraction
                previous = 12;
                cnt=1;
            }
        } else if (previous==12) { // si on était déjà dans la deuxième contraction
            if (cnt>20) { //si la contraction est trop longue
                previous = 19;
            } else {
                cnt++;
            }
        } else if (previous==02) { // si on était dans la deuxième transition
            if (cnt<15) { //si la transition était trop courte
                previous = 0;
            } else { // si la transition avant une durée correcte, on passe à la troisième contraction
                previous = 13;
                cnt=1;
            }            
        } else if (previous==13) { // si on était déjà dans la deuxième contraction
            if (cnt>20) { //si la contraction est trop longue
                previous = 19;
            } else {
                cnt++;
            }
        }
    } else if (_electrodes[1] > _th[1] && _electrodes[0] < _electrodes[1]) { // si contraction emg2
        colors[1] = LedStrip::LedStrip::purple;
    } else if (_electrodes[0] < _th[0] && _electrodes[1] < _th[1]) { // si pas de contraction
        if (previous==19) { //si on était dans une contraction longue
            previous = 0;
        } else if (previous==11) { // si on a fait une première contraction avant
            if (cnt<15) { //si la contraction était trop courte
                previous = 0;
            } else { // si la contraction avant une durée correcte, on passe à la transition
                previous = 01;
                cnt=1;
            }
        } else if (previous==01) { // si on était déjà dans la transition entre les 2 contractions
            if (cnt>20) { //si la transition est trop longue
                previous = 0;
            } else {
                cnt++;
            }
        } else if (previous==12) { // si on était dans la deuxième contraction
            if (cnt<15) { //si la contraction était trop courte
                previous = 0;
            } else { // si la contraction avant une durée correcte, on passe à la transition
                previous = 02;
                cnt = 1;
            }
        } else if (previous==02) { // si on était déjà dans la transition entre les 2 contractions
            if (cnt>20) { //si pas de contraction ensuite, c'était une double contraction
                previous = 0;
                _robot->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
            } else {
                cnt++;
            }           
        } else if (previous==13) {
            if (cnt<15) { //si la contraction était trop courte
                previous = 0;
            } else { // si la contraction avant une durée correcte, on passe à la transition
                previous = 03;
                cnt=1;
            }
        } else if (previous==03) { // si on était déjà dans la transition entre les 2 contractions
            if (cnt>20) { //si pas de contraction ensuite, c'était une triple contraction
                previous = 0;
                _robot->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
            } else {
                cnt++;
            }       
        }
    }

    //LEDs
    _robot->user_feedback.leds->set(colors);
    for (uint16_t i = 0; i < 10; i++) {
        colors[i] = LedStrip::white;
    }

}

void TrainingBox::cleanup()
{
    _robot->user_feedback.leds->set(LedStrip::white, 11);
}
