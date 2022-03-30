#include "cybathlon.h"
#include "algo/myocontrol.h"
#include "ui/visual/ledstrip.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <filesystem>
#include <iostream>

Cybathlon::Cybathlon(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Cybathlon", 0.04)
    , _robot(robot)
    , _lambdaW("lambda wrist", BaseParam::ReadWrite, this, 2)
    , _thresholdW("threshold wrist", BaseParam::ReadWrite, this, 5.)
{
    if (!check_ptr(_robot->joints.elbow_flexion, _robot->joints.wrist_pronation, _robot->joints.hand_taska)) {
        throw std::runtime_error("Demo is missing components");
    }

    _menu->set_description("Cybathlon");
    _menu->set_code("cyb");
    _menu->add_item("init", "Initialize NG IMU", [this](std::string) { this->init_IMU(); });
    _menu->add_item("touch", "(De-)activate touch mode", [this](std::string) { this->changeTouch(); });

    _menu->add_item(_robot->joints.elbow_flexion->menu());
    _menu->add_item(_robot->joints.wrist_pronation->menu());
    _menu->add_item(_robot->joints.hand_taska->menu());
    if (_robot->joints.wrist_flexion) {
        _menu->add_item(_robot->joints.wrist_flexion->menu());
    }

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

    for (uint16_t i = 0; i < _n_electrodes; i++) {
        _electrodes[i] = 0;
    }
}

Cybathlon::~Cybathlon()
{
    _robot->joints.elbow_flexion->forward(0);
    _robot->joints.wrist_pronation->forward(0);
    if (_robot->joints.wrist_flexion) {
        _robot->joints.wrist_flexion->forward(0);
    }
    stop_and_join();
}

void Cybathlon::changeTouch() //activate or deactivate the us eof capacitive sensors
{
    _touch= !_touch;
    if (_touch) {
        std::cout << "Tactile mode is now activated" << std::endl;
    } else {
        std::cout << "Tactile mode is now de-activated" << std::endl;
    }
}

void Cybathlon::init_IMU()
{
    if (_robot->sensors.ng_imu)
        _robot->sensors.ng_imu->send_command_algorithm_init();

    debug("Wait ...");

    std::this_thread::sleep_for(std::chrono::seconds(6));
    _robot->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
}

void Cybathlon::readAllADC() //Optimized function to read all 6 electrodes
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

    for (uint16_t i = 0; i < _n_electrodes; i++) {
        if (_electrodes[i] > 60000) {
            _electrodes[i] = 0;
        }
    }
}

void Cybathlon::processTaskaHand(int emg2, int emg1, int16_t btn_posture) {
    const unsigned int counts_after_mode_change = 15;
    const unsigned int counts_btn = 1;
    static bool smoothly_changed_mode = false;
    static unsigned int mode_changed_counter = 0;
    static unsigned int btn_counter = 0;

    const int cocontraction_min = 50 / 25; //time wanted for the contraction to be valid, in ms, divided by the loop period
    const int cocontraction_max = 200 / 25;
    static int previous = 0;
    static int cnt_hand = 0;

    const int16_t posture_th1 = 9000;
    const int16_t posture_th2 = 17000;
    const int16_t posture_th3 = 25000;

    if (mode_changed_counter > counts_after_mode_change) { //si on a laissé assez de temps après le changement de posture
        if (btn_posture < posture_th1) { //si on a bien relaché le bouton
            smoothly_changed_mode = true;
        }
        if (smoothly_changed_mode) { //si le bouton a bien été relaché depuis le dernier changement de mode
            if (btn_posture > posture_th1) { //si appui sur le bouton
                if (btn_counter > counts_btn) { //si le bouton est maintenu assez longtemps
                    btn_counter = 0;
                    mode_changed_counter = 0;
                    smoothly_changed_mode = false;
                    _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
                    if (btn_posture > posture_th3) {
                        _robot->joints.hand_taska->setGripPattern(TaskaHand::GRIP::GRIP_OPPOSITION);
                    } else if (btn_posture > posture_th2) {
                        _robot->joints.hand_taska->setGripPattern(TaskaHand::GRIP::GRIP_CLOSEPINCER);
                    } else {
                        _robot->joints.hand_taska->setGripPattern(TaskaHand::GRIP::GRIP_KEY);
                    }
                } else {
                    btn_counter++;
                }
            } else {
                btn_counter = 0;
                if (emg1 > _th[0] && emg2 < emg1) { //si contraction emg1
                    if (previous==0) { //si on était dans un état neutre
                        previous = 11;
                        cnt_hand = 1;
                    } else if (previous==11) { // si on avait déjà une contraction avant
                        if (cnt_hand>cocontraction_max) { //si la contraction est trop longue
                            previous = 19;
                        } else {
                            cnt_hand++;
                        }
                    } else if (previous==01) { // si on était dans la transition entre les 2 contractions
                        if (cnt_hand<cocontraction_min) { //si la transition était trop courte
                            previous = 0;
                        } else { // si la transition avant une durée correcte, on passe à la deuxième contraction
                            previous = 12;
                            cnt_hand=1;
                        }
                    } else if (previous==12) { // si on était déjà dans la deuxième contraction
                        if (cnt_hand>cocontraction_max) { //si la contraction est trop longue
                            previous = 19;
                        } else {
                            cnt_hand++;
                        }
                    /*} else if (previous==02) { // si on était dans la deuxième transition
                        if (cnt_hand<cocontraction_min) { //si la transition était trop courte
                            previous = 0;
                        } else { // si la transition avant une durée correcte, on passe à la troisième contraction
                            previous = 13;
                            cnt_hand=1;
                        }            
                    } else if (previous==13) { // si on était déjà dans la troisieme contraction
                        if (cnt_hand>cocontraction_max) { //si la contraction est trop longue
                            previous = 19;
                        } else {
                            cnt_hand++;
                        }*/ //Uncomment this part if you need to add the detection of triple contractions
                    } else if (previous == 19) {
                        _robot->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION,1,6);
                    }
                } else if (emg2 > _th[1] && emg1 < emg2) { // si contraction emg2
                    if (previous==0) { //si on était dans un état neutre
                        previous = 21;
                        cnt_hand = 1;
                    } else if (previous==21) { // si on avait déjà une contraction avant
                        if (cnt_hand>cocontraction_max) { //si la contraction est trop longue
                            previous = 29;
                        } else {
                            cnt_hand++;
                        }
                    } else if (previous==04) { // si on était dans la transition entre les 2 contractions
                        if (cnt_hand<cocontraction_min) { //si la transition était trop courte
                            previous = 0;
                        } else { // si la transition avant une durée correcte, on passe à la deuxième contraction
                            previous = 22;
                            cnt_hand=1;
                        }
                    } else if (previous==22) { // si on était déjà dans la deuxième contraction
                        if (cnt_hand>cocontraction_max) { //si la contraction est trop longue
                            previous = 29;
                        } else {
                            cnt_hand++;
                        }
                    /*} else if (previous==05) { // si on était dans la deuxième transition
                        if (cnt_hand<cocontraction_min) { //si la transition était trop courte
                            previous = 0;
                        } else { // si la transition avant une durée correcte, on passe à la troisième contraction
                            previous = 23;
                            cnt_hand=1;
                        }            
                    } else if (previous==23) { // si on était déjà dans la troisieme contraction
                        if (cnt_hand>cocontraction_max) { //si la contraction est trop longue
                            previous = 29;
                        } else {
                            cnt++;
                        }*/ //Uncomment this part if you need to add the detection of triple contractions
                    }  else if (previous == 29) {
                        _robot->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION,2,6);
                    }
                
                } else if (emg1 < _th[0] && emg2 < _th[1]) { // si pas de contraction
                    if (previous==19 || previous==29 || previous==39) { //si on était dans une contraction longue
                        _robot->joints.hand_taska->makeContraction(TaskaHand::STOP);
                        previous = 0;
                    } else if (previous==11 || previous==21) { // si on a fait une première contraction avant
                        if (cnt_hand<cocontraction_min) { //si la contraction était trop courte
                            previous = 0;
                        } else { // si la contraction avant une durée correcte, on passe à la transition
                            if (previous==11)
                                previous = 01;
                            else 
                                previous = 04;
                            cnt_hand=1;
                        }
                    } else if (previous==01 || previous==04) { // si on était déjà dans la transition entre les 2 contractions
                        if (cnt_hand>cocontraction_max) { //si la transition est trop longue
                            previous = 0;
                        } else {
                            cnt_hand++;
                        }
                    } else if (previous==12 || previous==22) { // si on était dans la deuxième contraction
                        if (cnt_hand<cocontraction_min) { //si la contraction était trop courte
                            previous = 0;
                        } else { // si la contraction avant une durée correcte, on passe à la transition
                            if (previous==12)
                                previous = 02;
                            else 
                                previous = 05;
                            cnt_hand = 1;
                        }
                    } else if (previous==02 || previous==05) { // si on était déjà dans la transition entre les 2 contractions
                        if (cnt_hand>cocontraction_max) { //si pas de contraction ensuite, c'était une double contraction
                            _robot->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
                            if(previous == 02) {
                                if (_robot->joints.hand_taska->getGripPattern()==TaskaHand::GRIP::GRIP_KEY)
                                    _robot->joints.hand_taska->setGripPattern(TaskaHand::GRIP::GRIP_CLOSEPINCER);
                                else 
                                    _robot->joints.hand_taska->setGripPattern(TaskaHand::GRIP::GRIP_KEY);
                            } else {
                                _elbow = !_elbow;
                            }
                            previous = 0;
                        } else {
                            cnt_hand++;
                        }           
                    /*} else if (previous==13 || previous==23) {
                        if (cnt_hand<cocontraction_min) { //si la contraction était trop courte
                            previous = 0;
                        } else { // si la contraction avant une durée correcte, on passe à la transition
                            if (previous==13)
                                previous = 03;
                            else 
                                previous = 06;
                            cnt_hand=1;
                        }
                    } else if (previous==03 || previous==06) { // si on était déjà dans la transition entre les 2 contractions
                        if (cnt_hand>cocontraction_max) { //si pas de contraction ensuite, c'était une triple contraction
                            previous = 0;
                            _robot->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
                            if(_robot->joints.hand_taska)
                                _robot->joints.hand_taska->setGripPattern(TaskaHand::GRIP::GRIP_OPPOSITION);
                        } else {
                            cnt_hand++;
                        }*/       
                    }  //Uncomment this part if you need to add the detection of triple contractions
                }
            }
        }
    } else
        mode_changed_counter++;
}

void Cybathlon::processTouch() //trying to use capacitive sensors to change hand posture (or something else)
{
    static int etatCourant = 0;
    static int cnt_touch = 0;
    static int previous = 0;
    int keyStatus = _robot->sensors.touchsensor->readKeyStatus();

    switch (etatCourant) {
    case 0:
        cnt_touch = 0;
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
            _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            _robot->joints.hand_quantum->makeContraction(QuantumHand::CO_CONTRACTION);
            etatCourant = 0;
        } else if (keyStatus != 2)
            etatCourant = 0;
        break;
    case 4 :
        if (keyStatus==0) {
            _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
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
            _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            _robot->joints.hand_quantum->makeContraction(QuantumHand::DOUBLE_CONTRACTION);
            etatCourant = 0;
        } else if (keyStatus != 8)
            etatCourant = 0;
        break;
    case 8:
        if (keyStatus==0) {
            _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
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
            _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            _robot->joints.hand_quantum->makeContraction(QuantumHand::TRIPLE_CONTRACTION);
            etatCourant = 0;
        } else if (keyStatus != 4)
            etatCourant = 0;
        break;
    case 12:
        if (keyStatus==0) {
            _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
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
            _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            etatCourant = 0;
        } else if (keyStatus != 1)
            etatCourant = 0;
        break;
    case 16:
        if (keyStatus==0) {
            _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            etatCourant = 0;
        } else if (keyStatus != 8)
            etatCourant = 0;
        break;
    case 17:
        if (cnt_touch > 15) {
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
                cnt_touch++;
            } else {
                etatCourant = 0;
            }
        }
        break;
    }
}

bool Cybathlon::setup()
{
    if (_robot->joints.hand_taska->isconnected() == false)
        _robot->joints.hand_taska->connect("88:6B:0F:A6:67:E3");
    if (_robot->joints.elbow_flexion->is_calibrated() == false)
        _robot->joints.elbow_flexion->calibrate();
    //_robot->joints.wrist_pronation->set_encoder_position(0);
    //_robot->joints.wrist_pronation->set_calibrated(true);
    if (_robot->joints.wrist_pronation->is_calibrated() == false) {
        _robot->joints.wrist_pronation->calibrate();
    }
    if (_robot->joints.wrist_flexion) {
        if (_robot->joints.wrist_flexion->is_calibrated() == false) {
            _robot->joints.wrist_flexion->calibrate();
        }
    }

    _robot->joints.hand_taska->setGripPattern(TaskaHand::GRIP::GRIP_CLOSEPINCER);

    _robot->user_feedback.leds->set(LedStrip::white, 11);

    _cnt_imu = 0.;

    // Record myo data in txt file
    std::string filename("myo_cybathlon");
    std::string suffix;
    int cnt_file = 0;
    std::string extension(".txt");
    do {
        ++cnt_file;
        suffix = "_" + std::to_string(cnt_file);
    } while (std::filesystem::exists(filename + suffix + extension));
    _file = std::ofstream(filename + suffix + extension);
    if (!_file.good()) {
        critical() << "Failed to open" << (filename + suffix + extension);
        return false;
    }

    _start_time = clock::now();
    return true;
}

void Cybathlon::loop(double dt, clock::time_point time)
{
    double timeWithDelta = std::chrono::duration_cast<std::chrono::microseconds>(time - _start_time).count();
    static std::vector<LedStrip::color> colors(11, LedStrip::white);
    LedStrip::color led_color = LedStrip::white;

    readAllADC();

    //Filter EMG signal
    static uint16_t tmp_elec[_n_electrodes][_order_filter+1]={{0}};
    static uint16_t elec_filt[_n_electrodes] = {0};
    static double tmp_elec_filt[_n_electrodes] = {0.};
    for (int i=0; i<_n_electrodes; i++) {
        for (int j=_order_filter; j>0; j--) {
            tmp_elec[i][j] = tmp_elec[i][j-1];
        }
        tmp_elec[i][0] = _electrodes[i];
        tmp_elec_filt[i] = 0.;
    }
    for (int i=0; i<_n_electrodes; i++) {
        for (int j=0; j<_order_filter+1; j++) {
            tmp_elec_filt[i] = tmp_elec_filt[i] + static_cast<double>(tmp_elec[i][j])*_filter_coef[j];
        }
        elec_filt[i] = static_cast<uint16_t>(tmp_elec_filt[i]);
    }
    if (_filter) {
        for (int i=0; i<_n_electrodes; i++) {
            _electrodes[i] = elec_filt[i];
        }
    }

    //Publish EMG values with MQTT
    for (uint16_t i = 0; i < _n_electrodes; i++) {
        _mqtt.publish("sam/emg/time/" + std::to_string(i), std::to_string(_electrodes[i]));
        std::cout << _electrodes[i] << "\t";
    }
    std::cout << std::endl;

    //CAPACITIVE SENSORS
    if (_touch)
        processTouch();

    // CONTROL
    //EMG1 and EMG2 = HAND CONTROL
    static int16_t hand_btn;
    hand_btn = _robot->sensors.adc1->readADC_SingleEnded(0);
    processTaskaHand(_electrodes[0], _electrodes[1], hand_btn);
    //ELBOW AND WRIST FLEXION CONTROL
    static bool emg_elbow = 0;
    static bool previous_btn1 = _robot->btn1;
    if ((_robot->btn1 && !previous_btn1) || (!_robot->btn1 && previous_btn1)) { //can use the physical switch to change between elbow and wrist flexion
        _elbow = !_elbow;
        _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
        previous_btn1 = _robot->btn1;
    }
    if (_electrodes[2]>_th[2] && _electrodes[3]<_electrodes[2]+500 && _electrodes[4]<_electrodes[2] &&_electrodes[5]<_electrodes[2]+500 ) { //EMG3 activation
        if (_elbow) {
            _robot->joints.elbow_flexion->set_velocity_safe(25); //Elbow flexion
        } else if (_robot->joints.wrist_flexion) {
            _robot->joints.wrist_flexion->set_velocity_safe(20); //Wrist flexion
            _robot->joints.elbow_flexion->set_velocity_safe(0);
        }
        emg_elbow = 1;
    } else if (_electrodes[4]>_th[4] && _electrodes[2]<_electrodes[4] && _electrodes[3]<_electrodes[4] && _electrodes[5]<_electrodes[4]) { //EMG5 activation
        if (_elbow) {
            _robot->joints.elbow_flexion->set_velocity_safe(-25); //Elbow flexion
        } else if (_robot->joints.wrist_flexion) {
            _robot->joints.wrist_flexion->set_velocity_safe(-20); //Wrist flexion
            _robot->joints.elbow_flexion->set_velocity_safe(0);
        }
        emg_elbow = 1;
    } else {
        _robot->joints.elbow_flexion->set_velocity_safe(0);
        if (_robot->joints.wrist_flexion) {
            _robot->joints.wrist_flexion->set_velocity_safe(0);
        }
        emg_elbow = 0;
    }
    //WRIST ROTATION CONTROL
    static int previous_value_wrist = 1;
    if (!_robot->btn2) { //CCC Mode
        if (previous_value_wrist==0) { //if we've just changed mode
            _cnt_imu = 0;   //initialize counter for CCC
            _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            previous_value_wrist = 1;
        }

        //compensation IMU poignet
        int init_cnt_imu = 10;
        double qFA[4];
        if (_robot->sensors.ng_imu) {
            _robot->sensors.ng_imu->get_quat(qFA);
        }

        Eigen::Quaterniond qFA_record;
        qFA_record.w() = qFA[0];
        qFA_record.x() = qFA[1];
        qFA_record.y() = qFA[2];
        qFA_record.z() = qFA[3];

        if (_cnt_imu == 0) {
            _lawimu.initialization();
        } else if (_cnt_imu <= init_cnt_imu) {
            _lawimu.initialPositions(qFA_record, _cnt_imu, init_cnt_imu);
        } else {
            _lawimu.rotationMatrices(qFA_record);
            _lawimu.controlLawWrist(_lambdaW, _thresholdW * M_PI / 180);

            _robot->joints.wrist_pronation->set_velocity_safe(_lawimu.returnWristVel_deg());

            if (_cnt_imu % 50 == 0) {
                _lawimu.displayData();
            }
        }
        ++_cnt_imu;
    } else { // Myo control of the wrist
        if (previous_value_wrist==1) {
            _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            previous_value_wrist = 0;
        }

        if (_electrodes[5]>_th[5] && _electrodes[2]<_electrodes[5] && _electrodes[3]<(_electrodes[5]+500) && _electrodes[4]<_electrodes[5] && !emg_elbow) { //EMG6 activation
            _robot->joints.wrist_pronation->set_velocity_safe(127); //Wrist
        } else if (_electrodes[3]>_th[3] && _electrodes[2]<_electrodes[3] && _electrodes[4]<_electrodes[3] && (_electrodes[5]<_electrodes[3]-500) && !emg_elbow) { //EMG4 activation
            _robot->joints.wrist_pronation->set_velocity_safe(-127); //Wrist
        } else {
            _robot->joints.wrist_pronation->set_velocity_safe(0); //Wrist
        }
    }

    /*if(_robot->btn2) { //Mode myo complet
        if (previous_value_wrist==1) {
            _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
        }
        previous_value_wrist = 0;

        //EMG1 and EMG2 = hand
        processTaskaHand(_electrodes[0], _electrodes[1], hand_btn);

        if (_robot->btn1) { //si coude ok
            if (elbow_available==0) {
                _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            }
            elbow_available = 1;

            if (_electrodes[2]>_th[2] && _electrodes[3]<_electrodes[2]+500 && _electrodes[4]<_electrodes[2] &&_electrodes[5]<_electrodes[2]+500 ) { //EMG3 activation
                if (_robot->joints.wrist_flexion && flex) {
                    _robot->joints.wrist_flexion->set_velocity_safe(20);
                    _robot->joints.elbow_flexion->set_velocity_safe(0);
                } else {
                    _robot->joints.elbow_flexion->set_velocity_safe(25); //Elbow flexion
                }
                _robot->joints.wrist_pronation->set_velocity_safe(0);
                colors[3] = LedStrip::LedStrip::purple;
            } else if (_electrodes[4]>_th[4] && _electrodes[2]<_electrodes[4] && _electrodes[3]<_electrodes[4] && _electrodes[5]<_electrodes[4]) { //EMG5 activation
                if (_robot->joints.wrist_flexion && flex) {
                    _robot->joints.wrist_flexion->set_velocity_safe(-20);
                    _robot->joints.elbow_flexion->set_velocity_safe(0);
                } else {
                    _robot->joints.elbow_flexion->set_velocity_safe(-25); //Elbow extension
                }
                _robot->joints.wrist_pronation->set_velocity_safe(0);
                colors[5] = LedStrip::LedStrip::purple;
            } else if (_electrodes[5]>_th[5] && _electrodes[2]<_electrodes[5] && _electrodes[3]<(_electrodes[5]+500) && _electrodes[4]<_electrodes[5]) { //EMG6 activation
                if (_robot->joints.wrist_flexion) {
                    _robot->joints.wrist_flexion->set_velocity_safe(0);
                }
                _robot->joints.elbow_flexion->set_velocity_safe(0);
                _robot->joints.wrist_pronation->set_velocity_safe(127); //Wrist
                colors[6] = LedStrip::LedStrip::purple;
            } else if (_electrodes[3]>_th[3] && _electrodes[2]<_electrodes[3] && _electrodes[4]<_electrodes[3] && (_electrodes[5]<_electrodes[3]-500)) { //EMG4 activation
                if (_robot->joints.wrist_flexion) {
                    _robot->joints.wrist_flexion->set_velocity_safe(0);
                }
                _robot->joints.elbow_flexion->set_velocity_safe(0);
                _robot->joints.wrist_pronation->set_velocity_safe(-127); //Wrist
                colors[4] = LedStrip::LedStrip::purple;
            } else {
                if (_robot->joints.wrist_flexion) {
                    _robot->joints.wrist_flexion->set_velocity_safe(0);
                }
                _robot->joints.elbow_flexion->set_velocity_safe(0);
                _robot->joints.wrist_pronation->set_velocity_safe(0);
            }

        } else { //si coude bloqué
            if (elbow_available==1) {
                _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            }
            elbow_available = 0;
            colors[5] = LedStrip::red_bright;
            if (_robot->joints.wrist_flexion) {
                    _robot->joints.wrist_flexion->set_velocity_safe(0);
                }
            _robot->joints.elbow_flexion->set_velocity_safe(0);

            //EMG4 and EMG6 = wrist rotator
            if (_electrodes[5]>_th[5] && _electrodes[2]<_electrodes[5] && (_electrodes[3]<_electrodes[5]+500) && _electrodes[4]<_electrodes[5]) { //EMG6 activation
                _robot->joints.wrist_pronation->set_velocity_safe(127);
                colors[6] = LedStrip::LedStrip::purple;
            } else if (_electrodes[3]>_th[3] && _electrodes[2]<_electrodes[3] && _electrodes[4]<_electrodes[3] && (_electrodes[5]<_electrodes[3]-500)) { //EMG4 activation
                _robot->joints.wrist_pronation->set_velocity_safe(-127);
                colors[4] = LedStrip::LedStrip::purple;
            } else {
                _robot->joints.wrist_pronation->set_velocity_safe(0);
            }
        }

        previous_value_wrist = 0;

    } else { //si poignet+main bloqués

        if (previous_value_wrist==0) {
             _cnt_imu = 0;
            _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
        }
        previous_value_wrist = 1;
        colors[4] = LedStrip::green;


        //compensation IMU poignet
        int init_cnt_imu = 10;

        double qFA[4];
        if (_robot->sensors.ng_imu) {
            _robot->sensors.ng_imu->get_quat(qFA);
        }

        Eigen::Quaterniond qFA_record;
        qFA_record.w() = qFA[0];
        qFA_record.x() = qFA[1];
        qFA_record.y() = qFA[2];
        qFA_record.z() = qFA[3];

        if (_cnt_imu == 0) {
            _lawimu.initialization();
        } else if (_cnt_imu <= init_cnt_imu) {
            _lawimu.initialPositions(qFA_record, _cnt_imu, init_cnt_imu);
        } else {
            _lawimu.rotationMatrices(qFA_record);
            _lawimu.controlLawWrist(_lambdaW, _thresholdW * M_PI / 180);

            _robot->joints.wrist_pronation->set_velocity_safe(_lawimu.returnWristVel_deg());

            if (_cnt_imu % 50 == 0) {
                _lawimu.displayData();
            }
        }
        ++_cnt_imu;

        //EMG1 and EMG2 = hand
        processTaskaHand(_electrodes[0], _electrodes[1], hand_btn);

        //EMG3 and EMG5 = elbow
        if (_robot->btn1) {
            if (elbow_available==0) {
                _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            }
            elbow_available = 1;

            if (_electrodes[2]>_th[2] && _electrodes[3]<_electrodes[2]+500 && _electrodes[4]<_electrodes[2] && _electrodes[5]<_electrodes[2]+500 ) { //EMG3 activation
                if (_robot->joints.wrist_flexion && flex) {
                    _robot->joints.wrist_flexion->set_velocity_safe(20);
                    _robot->joints.elbow_flexion->set_velocity_safe(0);
                } else {
                    _robot->joints.elbow_flexion->set_velocity_safe(25); //Elbow flexion
                }
                colors[3] = LedStrip::LedStrip::purple;
            } else if (_electrodes[4]>_th[4] && _electrodes[2]<_electrodes[4] && _electrodes[3]<_electrodes[4] && _electrodes[5]<_electrodes[4]) { //EMG5 activation
                if (_robot->joints.wrist_flexion && flex) {
                    _robot->joints.wrist_flexion->set_velocity_safe(-20);
                    _robot->joints.elbow_flexion->set_velocity_safe(0);
                } else {
                    _robot->joints.elbow_flexion->set_velocity_safe(-25); //Elbow extension
                }
                colors[5] = LedStrip::LedStrip::purple;
            } // else {
            //    _robot->joints.elbow_flexion->set_velocity_safe(0);
            //} 

        } else {
            if (elbow_available==1) {
                _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            }
            elbow_available = 0;
            colors[5] = LedStrip::red_bright;
            if (_robot->joints.wrist_flexion) {
                _robot->joints.wrist_flexion->set_velocity_safe(0);
            }
            _robot->joints.elbow_flexion->set_velocity_safe(0);
        }
    } */

    //LED FEEDBACK
    if (_elbow)
        led_color = LedStrip::green;
    else 
        led_color = LedStrip::red;
    /*for (uint16_t i = 0; i < 11; i++) {
        colors[i] = led_color;
    }
    _robot->user_feedback.leds->set(colors);*/
    _robot->user_feedback.leds->set(led_color, 11);

    //SAVING DATA IN FILE
    _file << timeWithDelta << "\t" << tmp_elec[0][0] << "\t" << tmp_elec[1][0] << "\t" << tmp_elec[2][0] << "\t" << tmp_elec[3][0] << "\t" << tmp_elec[4][0] << "\t" << tmp_elec[5][0];
    _file << "\t" << hand_btn << "\t" << previous_value_wrist << "\t" << _elbow;
    _file << "\t" << elec_filt[0] << "\t" << elec_filt[1] << "\t" << elec_filt[2] << "\t" << elec_filt[3] << "\t" << elec_filt[4] << "\t" << elec_filt[5];
    _file << "\t" << _filter;
    _file << std::endl;
}

void Cybathlon::cleanup()
{
    _robot->joints.wrist_pronation->forward(0);
    _robot->joints.wrist_pronation->set_velocity_safe(0);
    _robot->joints.elbow_flexion->set_velocity_safe(0);
    if (_robot->joints.wrist_flexion) {
        _robot->joints.wrist_flexion->set_velocity_safe(0);
    }
    _robot->user_feedback.leds->set(LedStrip::white, 11);
    _file.close();
}
