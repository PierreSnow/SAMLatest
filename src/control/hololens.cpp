#include "hololens.h"
#include "utils/check_ptr.h"
#include <string>
#include <sys/socket.h>
#include <arpa/inet.h>

Hololens::Hololens(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("hololens",0.01)
    , _robot(robot)
    , _hololensEnabled(false)
    , _handEnabled(true)
    , _wristEnabled(true)
    , _elbowEnabled(true)
    , _handCurrent(0)
    , _handCnt(0)
    , _previousWristAngle(0)
    , _commandsent(false)
{
    if (!check_ptr(_robot->joints.elbow_flexion, _robot->joints.wrist_pronation, _robot->joints.hand_quantum)) {
        throw std::runtime_error("Demo is missing components");
    }

    _menu->set_description("Hololens receiver");
    _menu->set_code("hololens");
    _menu->add_item(_robot->joints.elbow_flexion->menu());
    _menu->add_item(_robot->joints.wrist_pronation->menu());
    _menu->add_item(_robot->joints.hand_quantum->menu());

    // Parameters for receiving data
    int port = 7000;
    if (!_socket.bind("0.0.0.0", port)) {
        critical() << "Failed to bind on port" << port;
    }

    // Parameters for ending data to Hololens
    _addrTo.sin_family = AF_INET;
    inet_pton(AF_INET, "10.10.0.10", &_addrTo.sin_addr);
    _addrTo.sin_port = htons(7000);

    //Parmaeters for electromyographic control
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

Hololens::~Hololens()
{
    stop_and_join();
}

bool Hololens::setup()
{
    _robot->joints.hand_quantum->makeContraction(QuantumHand::CO_CONTRACTION);
    _handCurrent = 1;
    _handCnt =0;
    if (_robot->joints.elbow_flexion->is_calibrated() == false)
        _robot->joints.elbow_flexion->calibrate();
    if (_robot->joints.wrist_pronation->is_calibrated() == false)
        _robot->joints.wrist_pronation->calibrate();
    _robot->user_feedback.leds->set(LedStrip::white, 11);
    std::cout << "setup ok" << std::endl;
    return true;
}

void Hololens::loop(double, clock::time_point)
{
    char addressPattern[MAX_OSC_ADDRESS_PATTERN_LENGTH + 1];
    std::vector<std::byte> buf;

    // Receiving data
    while (_socket.available()) {
        buf = _socket.receive();
        /*for(unsigned int i=0; i< buf.size(); i++)
            std::cout << static_cast<char>(buf[i]);
        std::cout << std::endl;
        std::cout << buf.size() << std::endl;*/
    }
    if (!buf.empty())
        buf.push_back(static_cast<std::byte>(0xC0)); //Add a termination character as the Hololens does not use SLIP encoding as in the Osc99 library

    OscError oscError = OscErrorNone;
    for (unsigned int i = 0; i < buf.size(); i++) {
        oscError = _oscSlipDecoder.OscSlipProcessByte(static_cast<char>(buf[i]), &_oscMessage, &_oscTimeTag);
        if (oscError != OscErrorNone) {
            debug() << OscErrorGetMessage(oscError);
            return;
        } else if (static_cast<char>(buf[i]) == static_cast<char>(0xC0)) {
            _oscMessage.OscMessageGetAddressPattern(addressPattern);
            if (OscAddressMatchPartial(addressPattern, "/Hololens")) {
                oscError = processHololensData(addressPattern);
            } else {
                debug() << "OSC address pattern not recognised : " << addressPattern;
            }
        }
    }
    static int cnt = 0;
    if (_commandsent && cnt < 500) {
        cnt++;
    } else {
        _commandsent = false;
        cnt = 0;
    }
    /*std::cout << "hololensenabled : " <<_hololensEnabled << std::endl;
    std::cout << "commandsent : " << _commandsent << std::endl;*/
    if (!_hololensEnabled && !_commandsent) {
        myoControl();
        //std::cout << "myocontrol" << std::endl;;
    }

    try {
        oscError = sendIntMessage("/Wrist",static_cast<int>(_robot->joints.wrist_pronation->pos()));
    } catch (std::runtime_error& e) {
        std::cout << "Runtime error when sending wrist position : " << e.what() << std::endl;
    }
    if (oscError != OscErrorNone)
        debug() << OscErrorGetMessage(oscError);
    try {
        oscError = sendIntMessage("/Elbow",static_cast<int>(_robot->joints.elbow_flexion->pos()));
    } catch (std::runtime_error& e) {
        std::cout << "Runtime error when sending elbow position : " << e.what() << std::endl;
    }
    if (oscError != OscErrorNone)
        debug() << OscErrorGetMessage(oscError);
    _handCnt ++;
}

OscError Hololens::processHololensData(char* addressPattern)
{
    OscError oscError = OscErrorNone;
    if (OscAddressMatchPartial(addressPattern, "/Hololens/Detection")) {
        oscError = _oscMessage.OscMessageGetArgumentAsBool(&_hololensEnabled);
        std::cout << "_hololensenabled = " <<_hololensEnabled << std::endl;
    } else if (OscAddressMatchPartial(addressPattern, "/Hololens/Hand")) {
        oscError = processHandMessage(addressPattern);
    } else if (OscAddressMatchPartial(addressPattern, "/Hololens/Wrist")) {
        oscError = processWristMessage(addressPattern);
    } else if (OscAddressMatchPartial(addressPattern, "/Hololens/Elbow")) {
        oscError = processElbowMessage(addressPattern);
    } else {
        debug() << "OSC address pattern not recognised : " << addressPattern;
        oscError = OscErrorUndefinedAddressPattern;
    }
    return OscErrorNone;
}

OscError Hololens::processHandMessage(char* addressPattern)
{
    OscError oscError = OscErrorNone;
    if (OscAddressMatch(addressPattern, "/Hololens/Hand/Posture")) {
        int data;
        oscError = _oscMessage.OscMessageGetArgumentAsInt32(&data);
        if (oscError==OscErrorNone) {
            if (_handEnabled && _handCnt>50) {
                switch (data) {
                case 1:
                    _robot->joints.hand_quantum->makeContraction(QuantumHand::CO_CONTRACTION);
                    std::cout << "Received co-contraction" << std::endl;
                    _handCurrent = 1;
                    break;
                case 2:
                    _robot->joints.hand_quantum->makeContraction(QuantumHand::DOUBLE_CONTRACTION);
                    std::cout << "Received double contraction" << std::endl;
                    _handCurrent = 2;
                    break;
                case 3:
                    _robot->joints.hand_quantum->makeContraction(QuantumHand::TRIPLE_CONTRACTION);
                    std::cout << "Received triple contraction" << std::endl;
                    break;
                default:
                    break;
                }
                sendIntMessage("/Hand",_handCurrent);
                _handCnt = 0;
                _commandsent = true;
            } else {
                std::cout << "Received hand posture but won't change for now." << std::endl;
            }
        }
    } else if (OscAddressMatch(addressPattern, "/Hololens/Hand/Enable")) {
        bool data;
        _oscMessage.OscMessageGetArgumentAsBool(&data);
        if (oscError==OscErrorNone) {
            _handEnabled = data;
            if (_handEnabled) {
                std::cout << "Hand is now activated." << std::endl;
                _handCnt = 0;
            } else {
                std::cout << "Hand is now de-activated." << std::endl;
            }
        }
    } else {
        debug() << "OSC address pattern not recognised : " << addressPattern;
        oscError = OscErrorUndefinedAddressPattern;
    }
    return oscError;
}

OscError Hololens::processWristMessage(char* addressPattern)
{
    OscError oscError = OscErrorNone;
    if (OscAddressMatch(addressPattern, "/Hololens/Wrist/Speed")) {
        int data;
        oscError = _oscMessage.OscMessageGetArgumentAsInt32(&data);
        if (_wristEnabled && oscError==OscErrorNone) {
            _robot->joints.wrist_pronation->set_velocity_safe(data);
            std::cout << "Setting wrist velocity to " << data << std::endl;
            _commandsent = true;
        }
    } else if (OscAddressMatch(addressPattern, "/Hololens/Wrist/Angle")) {
        double data;
        oscError = _oscMessage.OscMessageGetArgumentAsDouble(&data);
        if (_oscMessage.OscMessageGetArgumentType()) {
            _oscMessage.OscMessageGetArgumentAsBool(&_hololensEnabled);
        } else {
            _commandsent = true;
        }
        if (_hololensEnabled) {
            if (data < 270) {
                data -=90;
            } else {
                data -=450;
            }
        }
        if (_wristEnabled && oscError==OscErrorNone) {
            if (abs(_previousWristAngle-static_cast<int>(data))>5)
            {
                _robot->joints.wrist_pronation->move_to(data,127);
                std::cout << "Moving wrist to angle " << data << std::endl;
                _previousWristAngle = data;
            }
        }
    } else if (OscAddressMatch(addressPattern, "/Hololens/Wrist/Enable")) {
        bool data;
        _oscMessage.OscMessageGetArgumentAsBool(&data);
        if (oscError==OscErrorNone) {
            _wristEnabled = data;
            if (_wristEnabled) {
                std::cout << "Wrist is now activated." << std::endl;
            } else {
                std::cout << "Wrist is now de-activated." << std::endl;
            }
        }
    } else {
        debug() << "OSC address pattern not recognised : " << addressPattern;
        oscError = OscErrorUndefinedAddressPattern;
    }
    return oscError;
}

OscError Hololens::processElbowMessage(char* addressPattern)
{
    OscError oscError = OscErrorNone;
    if (OscAddressMatch(addressPattern, "/Hololens/Elbow/Speed")) {
        int data;
        oscError = _oscMessage.OscMessageGetArgumentAsInt32(&data);
        if (_elbowEnabled && oscError==OscErrorNone) {
            _robot->joints.elbow_flexion->set_velocity_safe(data);
            std::cout << "Setting elbow velocity to " << data << std::endl;
            _commandsent = true;
        }
    } else if (OscAddressMatch(addressPattern, "/Hololens/Elbow/Angle")) {
        double data;
        oscError = _oscMessage.OscMessageGetArgumentAsDouble(&data);
        if (_elbowEnabled && oscError==OscErrorNone) {
            _robot->joints.elbow_flexion->move_to(data,30);
            std::cout << "Moving elbow to angle " << data << std::endl;
            _commandsent = true;
        }
    } else if (OscAddressMatch(addressPattern, "/Hololens/Elbow/Enable")) {
        bool data;
        _oscMessage.OscMessageGetArgumentAsBool(&data);
        if (oscError==OscErrorNone) {
            _elbowEnabled = data;
            if (_elbowEnabled) {
                std::cout << "Elbow is now activated." << std::endl;
            } else {
                std::cout << "Elbow is now de-activated." << std::endl;
            }
        }
    } else {
        debug() << "OSC address pattern not recognised : " << addressPattern;
        oscError = OscErrorUndefinedAddressPattern;
    }
    return oscError;
}

OscError Hololens::sendIntMessage(const char * addressPattern, int number) {
    OscError oscError = OscErrorNone;
    OscMessage oscMessage;
    oscMessage.OscMessageInitialise(addressPattern);
    oscError = oscMessage.OscMessageAddInt32(number);
    if (oscError == OscErrorNone)
        oscError = sendOscContents(oscMessage);
    return oscError;
}

OscError Hololens::sendOscContents(OscMessage oscMessage) {
    size_t message_size=0;
    char message[MAX_OSC_PACKET_SIZE];
    OscError oscError = OscErrorNone;
    oscError = oscMessage.OscMessageToCharArray(&message_size, message, MAX_OSC_PACKET_SIZE);
    if (oscError != OscErrorNone) {
        debug() << "Failed to send OSC message : " << OscErrorGetMessage(oscError);
    } else {
        bool err = _socket.send(message, message_size, _addrTo);
        if (!err)
            std::cout << "erreur n°" << errno << " : " << strerror(errno) << std::endl;
    }
    return oscError;
}

void Hololens::readAllADC() //Optimized function to read all 6 electrodes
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
    while (!( _robot->sensors.adc0->readRegister(ADS1015_REG_POINTER_CONFIG) >> 15))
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
    while (!( _robot->sensors.adc0->readRegister(ADS1015_REG_POINTER_CONFIG) >> 15))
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

void Hololens::processQuantumHand(int emg1, int emg2, int16_t btn_posture) {
    static const unsigned int counts_after_mode_change = 15;
    static const unsigned int counts_btn = 1;
    static const unsigned int counts_before_bubble = 2;
    static const unsigned int counts_after_bubble = 10;
    static bool smoothly_changed_mode = false;
    static bool has_to_check_btn = false;
    static unsigned int mode_changed_counter = 0;
    static unsigned int btn_counter = 0;
    static unsigned int before_bubble_counter = 0;
    static unsigned int after_bubble_counter = 0;
    static unsigned int activated_emg = 1;

    static int16_t posture_th1 = 9000;
    static int16_t posture_th2 = 17000;
    static int16_t posture_th3 = 25000;

    static int posture = 0;

    if (mode_changed_counter > counts_after_mode_change) { //si on a laissé assez de temps après le changement de posture
        if (btn_posture < posture_th1) { //si on a bien relaché le bouton
            smoothly_changed_mode = true;
        }
        if (smoothly_changed_mode) { //si le bouton a bien été relaché depuis le dernier changement de mode
            if (has_to_check_btn) { //s'il s'est écoulé suffisamment de temps depuis la dernière contraction
                if (btn_posture > posture_th1) { //si appui sur le bouton
                    if (btn_counter > counts_btn) { //si le bouton est maintenu assez longtemps
                        btn_counter = 0;
                        mode_changed_counter = 0;
                        smoothly_changed_mode = false;
                        _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
                        if (btn_posture > posture_th3) {
                            _robot->joints.hand_quantum->makeContraction(QuantumHand::TRIPLE_CONTRACTION);
                            posture = 3;
                        } else if (btn_posture > posture_th2) {
                            _robot->joints.hand_quantum->makeContraction(QuantumHand::DOUBLE_CONTRACTION);
                            posture = 2;
                        } else {
                            _robot->joints.hand_quantum->makeContraction(QuantumHand::CO_CONTRACTION);
                            posture = 1;
                        }
                    } else {
                        btn_counter++;
                    }
                } else {
                    btn_counter = 0;
                    if (emg1 > _th[0] && emg2 < emg1) {
                        ++before_bubble_counter;
                        activated_emg = 1;
                        if (posture==2) {
                            _robot->joints.hand_quantum->makeContraction(QuantumHand::SHORT_CONTRACTION,1,2); //fermer main lentement
                        } else if (posture==1){
                            _robot->joints.hand_quantum->makeContraction(QuantumHand::SHORT_CONTRACTION,1,4); //fermer main rapidement
                        } else {
                            _robot->joints.hand_quantum->makeContraction(QuantumHand::SHORT_CONTRACTION,1,3); //fermer main très rapidement
                        }
                    } else if (emg2 > _th[1] && emg1 < emg2) {
                        ++before_bubble_counter;
                        activated_emg = 2;
                        _robot->joints.hand_quantum->makeContraction(QuantumHand::SHORT_CONTRACTION,2,4); //ouvrir main rapidement
                    } else if (emg1 < _th[0] && emg2 < _th[1]) {
                        _robot->joints.hand_quantum->makeContraction(QuantumHand::STOP);
                        activated_emg = 0;
                        before_bubble_counter = 0;
                    }

                    if (before_bubble_counter > counts_before_bubble) {
                        has_to_check_btn = false;
                        after_bubble_counter = 0;
                    }
                }
            } else {
                if (emg1 > _th[0] && emg2 < emg1) {
                    after_bubble_counter = 0;
                    activated_emg = 1;
                    if (posture==2) {
                        _robot->joints.hand_quantum->makeContraction(QuantumHand::SHORT_CONTRACTION,1,2); //fermer main lentement
                    } else if (posture==1){
                        _robot->joints.hand_quantum->makeContraction(QuantumHand::SHORT_CONTRACTION,1,4); //fermer main rapidement
                    } else {
                        _robot->joints.hand_quantum->makeContraction(QuantumHand::SHORT_CONTRACTION,1,3); //fermer main très rapidement
                    }
                } else if (emg2 > _th[1] && emg1 < emg2) {
                    after_bubble_counter = 0;
                    activated_emg = 2;
                    _robot->joints.hand_quantum->makeContraction(QuantumHand::SHORT_CONTRACTION,2,4); //ouvrir main rapidement
                } else if (emg1 < _th[0] && emg2 < _th[1]) {
                    _robot->joints.hand_quantum->makeContraction(QuantumHand::STOP);
                    activated_emg = 0;
                    ++after_bubble_counter;
                }

                if (after_bubble_counter > counts_after_bubble) {
                    has_to_check_btn = true;
                }
            }
        }
    } else
        mode_changed_counter++;
}

void Hololens::myoControl() {
    static std::vector<LedStrip::color> colors(11, LedStrip::white);
    static uint16_t tmp_elec[_n_electrodes][_order_filter+1]={{0}};
    static uint16_t elec_filt[_n_electrodes] = {0};
    static double tmp_elec_filt[_n_electrodes] = {0.};

    readAllADC();

    //Filter EMG signal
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
    for (int i=0; i<_n_electrodes; i++) {
        _electrodes[i] = elec_filt[i];
    }

    //Hand button
    static int16_t hand_btn;
    hand_btn = _robot->sensors.adc1->readADC_SingleEnded(0);

    //CONTROL
    static int previous_value_wrist = 1;
    static bool elbow_available = 1;
    if (previous_value_wrist==1) {
        _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
    }
    previous_value_wrist = 0;

    //EMG1 and EMG2 = hand
    processQuantumHand(_electrodes[0], _electrodes[1], hand_btn);

    if (_robot->btn1) { //si coude ok
        if (elbow_available==0) {
            _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
        }
        elbow_available = 1;

        if (_electrodes[2]>_th[2] && _electrodes[3]<_electrodes[2]+500 && _electrodes[4]<_electrodes[2] &&_electrodes[5]<_electrodes[2]+500 ) { //EMG3 activation
            _robot->joints.elbow_flexion->set_velocity_safe(25); //Elbow flexion
            _robot->joints.wrist_pronation->set_velocity_safe(0);
            colors[3] = LedStrip::LedStrip::purple;
        } else if (_electrodes[4]>_th[4] && _electrodes[2]<_electrodes[4] && _electrodes[3]<_electrodes[4] && _electrodes[5]<_electrodes[4]) { //EMG5 activation
            _robot->joints.elbow_flexion->set_velocity_safe(-25); //Elbow extension
            _robot->joints.wrist_pronation->set_velocity_safe(0);
            colors[5] = LedStrip::LedStrip::purple;
        } else if (_electrodes[5]>_th[5] && _electrodes[2]<_electrodes[5] && _electrodes[3]<(_electrodes[5]+500) && _electrodes[4]<_electrodes[5]) { //EMG6 activation
            _robot->joints.elbow_flexion->set_velocity_safe(0);
            _robot->joints.wrist_pronation->set_velocity_safe(127); //Wrist
            colors[6] = LedStrip::LedStrip::purple;
        } else if (_electrodes[3]>_th[3] && _electrodes[2]<_electrodes[3] && _electrodes[4]<_electrodes[3] && (_electrodes[5]<_electrodes[3]-500)) { //EMG4 activation
            _robot->joints.elbow_flexion->set_velocity_safe(0);
            _robot->joints.wrist_pronation->set_velocity_safe(-127); //Wrist
            colors[4] = LedStrip::LedStrip::purple;
        } else {
            _robot->joints.elbow_flexion->set_velocity_safe(0);
            _robot->joints.wrist_pronation->set_velocity_safe(0);
        }

    } else { //si coude bloqué
        if (elbow_available==1) {
            _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
        }
        elbow_available = 0;
        colors[5] = LedStrip::red_bright;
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


    //LED FEEDBACK
    _robot->user_feedback.leds->set(colors);
    for (uint16_t i = 0; i < 10; i++) {
        colors[i] = LedStrip::white;
    }
}

void Hololens::cleanup()
{

}
