#include "training_box.h"
#include "ui/visual/ledstrip.h"
#include <iostream>
#include <random>
#include <filesystem>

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

    if(_robot->joints.hand_taska)
        _menu->add_item(_robot->joints.hand_taska->menu());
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
    // Record myo data in txt file
    std::string filename("myo_training");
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

    _robot->user_feedback.leds->set(LedStrip::white, 11);
    for (uint16_t i = 0; i < _n_electrodes; i++) {
        _electrodes[i] = 0;
    }
    _start = 1;
    _start_time = clock::now(); 
    return true;
}

void TrainingBox::loop(double, clock::time_point time)
{
    double timeWithDelta = std::chrono::duration_cast<std::chrono::microseconds>(time - _start_time).count();
    static std::vector<LedStrip::color> colors(11, LedStrip::white);
    static int mode = 0;
    static bool prev_btn = 1;
    static bool btn = 1;
    static uint16_t tmp_elec[_n_electrodes][_order_filter + 1] = { { 0 } };
    static uint16_t elec_filt[_n_electrodes] = { 0 };
    static double tmp_elec_filt[_n_electrodes] = { 0. };
    static int cnt = 0;
    static bool need_new = 1;
    static std::vector<int> sequence;
    static int emg = 6;
    const int contractiontimems = 1000 / 25; //time wanted for the contraction to be valid, in ms, divided by the loop period

    if (_start) {
        cnt = 0;
        need_new = 1;
        sequence.clear();
        _start = 0;   
    }

    // Check button and change mode if needed
    btn = _robot->btn1;
    if (!btn && prev_btn) {
        //Reset parameters
        cnt = 0;
        need_new = 1;
        sequence.clear();

        // Change mode
        mode++;
        if (mode>2) {
            mode = 0;
            need_new = 1;
        }
    }
    prev_btn=btn;

    // Read EMG signals
    readAllADC();

    //Filter EMG signals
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

    //Publish EMG values with MQTT and terminal
    static bool publish = 1;
    if (publish) {
        for (uint16_t i = 0; i < _n_electrodes; i++) {
            _mqtt.publish("sam/emg/time/" + std::to_string(i), std::to_string(_electrodes[i]));
            //std::cout << _electrodes[i] << "\t";
        }
        //std::cout << std::endl;
    }
    publish = !publish;

    // PROCESS
    if (mode==0) { // MODE 0
        //Elbow and wrist electrodes
        if (_electrodes[2] > _th[2] && _electrodes[3] < _electrodes[2] + 500 && _electrodes[4] < _electrodes[2] && _electrodes[5] < _electrodes[2] + 500) { //EMG3 activation
            colors[5] = LedStrip::LedStrip::purple;
        } else if (_electrodes[4] > _th[4] && _electrodes[2] < _electrodes[4] && _electrodes[3] < _electrodes[4] && _electrodes[5] < _electrodes[4]) { //EMG5 activation
            colors[4] = LedStrip::LedStrip::purple;
        } else if (_electrodes[5] > _th[5] && _electrodes[2] < _electrodes[5] && _electrodes[3] < (_electrodes[5] + 500) && _electrodes[4] < _electrodes[5]) { //EMG6 activation
            colors[2] = LedStrip::LedStrip::purple;
        } else if (_electrodes[3] > _th[3] && _electrodes[2] < _electrodes[3] && _electrodes[4] < _electrodes[3] && (_electrodes[5] < _electrodes[3] - 500)) { //EMG4 activation
            colors[3] = LedStrip::LedStrip::purple;
        }

        //Electrodes main
        const int cocontraction_min = 50 / 25; //time wanted for the contraction to be valid, in ms, divided by the loop period
        const int cocontraction_max = 200 / 25;
        const int cocontractionms = 1000 / 25;
        static int previous = 0;
        if (_electrodes[0] > _th[0] && _electrodes[1] < _electrodes[0]) { //si contraction emg1
            colors[0] = LedStrip::LedStrip::purple;
            if (previous==0) { //si on était dans un état neutre
                previous = 11;
                cnt = 1;
            } else if (previous==11) { // si on avait déjà une contraction avant
                if (cnt>cocontraction_max) { //si la contraction est trop longue
                    previous = 19;
                } else {
                    cnt++;
                }
            } else if (previous==01) { // si on était dans la transition entre les 2 contractions
                if (cnt<cocontraction_min) { //si la transition était trop courte
                    previous = 0;
                } else { // si la transition avant une durée correcte, on passe à la deuxième contraction
                    previous = 12;
                    cnt=1;
                }
            } else if (previous==12) { // si on était déjà dans la deuxième contraction
                if (cnt>cocontraction_max) { //si la contraction est trop longue
                    previous = 19;
                } else {
                    cnt++;
                }
            } else if (previous==02) { // si on était dans la deuxième transition
                if (cnt<cocontraction_min) { //si la transition était trop courte
                    previous = 0;
                } else { // si la transition avant une durée correcte, on passe à la troisième contraction
                    previous = 13;
                    cnt=1;
                }            
            } else if (previous==13) { // si on était déjà dans la troisieme contraction
                if (cnt>cocontraction_max) { //si la contraction est trop longue
                    previous = 19;
                } else {
                    cnt++;
                }
            } else if (previous == 19) {
                if(_robot->joints.hand_taska)
                    _robot->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION,1,6);
            }
        } else if (_electrodes[1] > _th[1] && _electrodes[0] < _electrodes[1]) { // si contraction emg2
            colors[1] = LedStrip::LedStrip::purple;
            if (previous==0) { //si on était dans un état neutre
                previous = 21;
                cnt = 1;
            } else if (previous==21) { // si on avait déjà une contraction avant
                if (cnt>cocontraction_max) { //si la contraction est trop longue
                    previous = 29;
                } else {
                    cnt++;
                }
            } else if (previous==04) { // si on était dans la transition entre les 2 contractions
                if (cnt<cocontraction_min) { //si la transition était trop courte
                    previous = 0;
                } else { // si la transition avant une durée correcte, on passe à la deuxième contraction
                    previous = 22;
                    cnt=1;
                }
            } else if (previous==22) { // si on était déjà dans la deuxième contraction
                if (cnt>cocontraction_max) { //si la contraction est trop longue
                    previous = 29;
                } else {
                    cnt++;
                }
            } else if (previous==05) { // si on était dans la deuxième transition
                if (cnt<cocontraction_min) { //si la transition était trop courte
                    previous = 0;
                } else { // si la transition avant une durée correcte, on passe à la troisième contraction
                    previous = 23;
                    cnt=1;
                }            
            } else if (previous==23) { // si on était déjà dans la troisieme contraction
                if (cnt>cocontraction_max) { //si la contraction est trop longue
                    previous = 29;
                } else {
                    cnt++;
                }
            }  else if (previous == 29) {
                if(_robot->joints.hand_taska)
                    _robot->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION,2,6);
            }
        } else if (_electrodes[0] > _th[0] && _electrodes[1] > _th[1]) { // si co-contraction
            colors[0] = LedStrip::LedStrip::purple;
            colors[1] = LedStrip::LedStrip::purple;
            if (previous==0) { //si on était dans un état neutre
                previous = 31;
                cnt = 1;
            } else if (previous==31) { // si on avait déjà une co-contraction avant
                if (cnt>cocontractionms) { //si la contraction est trop longue
                    previous = 39;
                } else {
                    cnt++;
                }
            }        
        } else if (_electrodes[0] < _th[0] && _electrodes[1] < _th[1]) { // si pas de contraction
            if (previous==19 || previous==29 || previous==39) { //si on était dans une contraction longue
                if(_robot->joints.hand_taska)
                    _robot->joints.hand_taska->makeContraction(TaskaHand::STOP);
                previous = 0;
            } else if (previous==11 || previous==21) { // si on a fait une première contraction avant
                if (cnt<cocontraction_min) { //si la contraction était trop courte
                    previous = 0;
                } else { // si la contraction avant une durée correcte, on passe à la transition
                    if (previous==11)
                        previous = 01;
                    else 
                        previous = 04;
                    cnt=1;
                }
            } else if (previous==01 || previous==04) { // si on était déjà dans la transition entre les 2 contractions
                if (cnt>cocontraction_max) { //si la transition est trop longue
                    previous = 0;
                } else {
                    cnt++;
                }
            } else if (previous==12 || previous==22) { // si on était dans la deuxième contraction
                if (cnt<cocontraction_min) { //si la contraction était trop courte
                    previous = 0;
                } else { // si la contraction avant une durée correcte, on passe à la transition
                    if (previous==12)
                        previous = 02;
                    else 
                        previous = 05;
                    cnt = 1;
                }
            } else if (previous==02 || previous==05) { // si on était déjà dans la transition entre les 2 contractions
                if (cnt>cocontraction_max) { //si pas de contraction ensuite, c'était une double contraction
                    previous = 0;
                    _robot->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
                    if(_robot->joints.hand_taska)
                        _robot->joints.hand_taska->setGripPattern(TaskaHand::GRIP::GRIP_CLOSEPINCER);
                } else {
                    cnt++;
                }           
            } else if (previous==13 || previous==23) {
                if (cnt<cocontraction_min) { //si la contraction était trop courte
                    previous = 0;
                } else { // si la contraction avant une durée correcte, on passe à la transition
                    if (previous==13)
                        previous = 03;
                    else 
                        previous = 06;
                    cnt=1;
                }
            } else if (previous==03 || previous==06) { // si on était déjà dans la transition entre les 2 contractions
                if (cnt>cocontraction_max) { //si pas de contraction ensuite, c'était une triple contraction
                    previous = 0;
                    _robot->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
                    if(_robot->joints.hand_taska)
                        _robot->joints.hand_taska->setGripPattern(TaskaHand::GRIP::GRIP_OPPOSITION);
                } else {
                    cnt++;
                }       
            } else if (previous==31) { //si on était dans un état de co-contraction
                if (cnt>cocontraction_min) { //si la co-contraction était assez longue
                    previous = 0;
                    _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
                    if(_robot->joints.hand_taska)
                        _robot->joints.hand_taska->setGripPattern(TaskaHand::GRIP::GRIP_KEY);
                }
            }
        }
        //std::cout << previous << std::endl;

    } else if (mode==1) { // MODE 1
        static int nb =0;

        if (need_new) {
            // Select random electrode
            srand(std::time(nullptr));
            nb = rand() % 6;
            need_new = 0;
            cnt = 0;
            emg = 6;
            for (uint16_t i = 0; i < 10; i++) {
                colors[i] = LedStrip::white;
            }
            colors[nb] = LedStrip::LedStrip::red;
            _robot->user_feedback.leds->set(colors);
            switch (nb)
            {
            case 0:
                system("aplay -q sounds/fermer_main.wav");
                break;
            case 1:
                system("aplay -q sounds/ouvrir_main.wav");
                break;
            case 2:
                system("aplay -q sounds/poignet_droite.wav");
                break;
            case 3:
                system("aplay -q sounds/poignet_gauche.wav");
                break;
            case 4:
                system("aplay -q sounds/etendre_coude.wav");
                break;
            case 5:
                system("aplay -q sounds/plier_coude.wav");
                break;
            default:
                break;
            }
        } else {
            colors[nb] = LedStrip::LedStrip::red;
            emg = 6;
            if (_electrodes[2] > _th[2] && _electrodes[3] < _electrodes[2] + 500 && _electrodes[4] < _electrodes[2] && _electrodes[5] < _electrodes[2] + 500) { //EMG3 activation
                emg = 5;
            } else if (_electrodes[4] > _th[4] && _electrodes[2] < _electrodes[4] && _electrodes[3] < _electrodes[4] && _electrodes[5] < _electrodes[4]) { //EMG5 activation
                emg = 4;
            } else if (_electrodes[5] > _th[5] && _electrodes[2] < _electrodes[5] && _electrodes[3] < (_electrodes[5] + 500) && _electrodes[4] < _electrodes[5]) { //EMG6 activation
                emg = 2;
            } else if (_electrodes[3] > _th[3] && _electrodes[2] < _electrodes[3] && _electrodes[4] < _electrodes[3] && (_electrodes[5] < _electrodes[3] - 500)) { //EMG4 activation
                emg = 3;
            }
            colors[emg] = LedStrip::LedStrip::green;
            if (_electrodes[0] > _th[0] && _electrodes[1] < _electrodes[0]) { //EMG1
                emg = 0;
            } else if (_electrodes[1] > _th[1] && _electrodes[0] < _electrodes[1]) { //EMG2
                emg = 1;
            }
            colors[emg] = LedStrip::LedStrip::green;

            if (emg==nb) {
                cnt++;
                if (cnt>contractiontimems) {
                    _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
                    need_new = 1;
                }
            } else {
                cnt = 0;
            }
        }
    } else if (mode==2) {
        static int it = 0;
        static int nb_seq = 0; //index max in sequence

        if (need_new) {
            if (sequence.size()==0) { //Generate random sequence
                if (cnt<40) { //wait 1sec before starting
                    cnt++;
                } else {
                    std::default_random_engine defEngine(std::time(0));
                    std::uniform_int_distribution<int> intDistro(0,5);
                    for (int i=0;i<nb_seq+1;i++) {
                        sequence.push_back(intDistro(defEngine));
                        if (i>0) {
                            while (sequence.at(i)==sequence.at(i-1))  { //check that the new contraction is different from the previous one
                                sequence.pop_back();
                                sequence.push_back(intDistro(defEngine));
                            }
                        } else if (i==0) { //throw the first contraction to be sure it is different between successive games
                                sequence.pop_back();
                                sequence.push_back(intDistro(defEngine));
                        }
                    }
                cnt = 0;
                it = 0;
                _robot->user_feedback.buzzer->makeNoise(Buzzer::STANDARD_BUZZ, 800+sequence.at(it)*150);
                }
            } else {
                if (cnt<40) { //light up each led for a certain amount of time
                    cnt++;
                } else {
                    it++;
                    cnt = 0;
                    if (it<=nb_seq) {
                        _robot->user_feedback.buzzer->makeNoise(Buzzer::STANDARD_BUZZ, 800+sequence.at(it)*150);
                    }
                }
                if (it>nb_seq) { //at the end of the sequence
                    need_new = 0;
                    cnt = 0;
                    emg =6;
                    it = 0;
                } else { //during the sequence
                    colors[sequence.at(it)] = LedStrip::LedStrip::red;
                }
            }
        } else {
            if (_electrodes[2] > _th[2] && _electrodes[3] < _electrodes[2] + 500 && _electrodes[4] < _electrodes[2] && _electrodes[5] < _electrodes[2] + 500) { //EMG3 activation
                emg = 5;
            } else if (_electrodes[4] > _th[4] && _electrodes[2] < _electrodes[4] && _electrodes[3] < _electrodes[4] && _electrodes[5] < _electrodes[4]) { //EMG5 activation
                emg = 4;
            } else if (_electrodes[5] > _th[5] && _electrodes[2] < _electrodes[5] && _electrodes[3] < (_electrodes[5] + 500) && _electrodes[4] < _electrodes[5]) { //EMG6 activation
                emg = 2;
            } else if (_electrodes[3] > _th[3] && _electrodes[2] < _electrodes[3] && _electrodes[4] < _electrodes[3] && (_electrodes[5] < _electrodes[3] - 500)) { //EMG4 activation
                emg = 3;
            } else if (_electrodes[0] > _th[0] && _electrodes[1] < _electrodes[0]) { //EMG1
                emg = 0;
            } else if (_electrodes[1] > _th[1] && _electrodes[0] < _electrodes[1]) { //EMG2
                emg = 1;
            } else {
                emg = 6;
            }
            if (emg==sequence.at(it)) { //if the correct EMG is detected
                cnt++;
                if (cnt>contractiontimems) { // if the contraction is long enough
                    it++;   // go to the next contraction
                    if (it>nb_seq) { //when we successfully did all the sequence
                        _robot->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
                        sequence.clear();
                        need_new = 1;
                        cnt = 0;
                        nb_seq++;
                    } else {
                        _robot->user_feedback.buzzer->makeNoise(Buzzer::STANDARD_BUZZ, 800+emg*150);
                    }
                }
            } else {
                cnt = 0;
            }
            colors[emg] = LedStrip::LedStrip::green;
        }
    }
    
    //Update LEDs
    _robot->user_feedback.leds->set(colors);
    for (uint16_t i = 0; i < 10; i++) {
        colors[i] = LedStrip::white;
    }

    //Record data
    _file << timeWithDelta << "\t" << elec_filt[0] << "\t" << elec_filt[1] << "\t" << elec_filt[2] << "\t" << elec_filt[3] << "\t" << elec_filt[4] << "\t" << elec_filt[5] << "\t" << mode << std::endl;
}

void TrainingBox::cleanup()
{
    _robot->user_feedback.leds->set(LedStrip::white, 11);
    _start = 1;
}
