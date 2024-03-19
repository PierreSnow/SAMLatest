#include "hololens.h"
#include "utils/check_ptr.h"
#include <string>
#include <sys/socket.h>
#include <arpa/inet.h>

Hololens::Hololens(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("hololens", 0.01)
    , robot_(robot)
    , _hololensEnabled(false)
    , _handEnabled(true)
    , _wristEnabled(true)
    , _elbowEnabled(true)
    , _handCurrent(0)
    , _handCnt(0)
    , _previousWristAngle(0)
    , _commandsent(false)
{
    if (!check_ptr(robot_->joints.elbow_flexion, robot_->joints.wrist_pronation, robot_->joints.hand_taska)) {
        throw std::runtime_error("HoloLens demo is missing components");
    }

    _menu->set_description("HoloLens receiver");
    _menu->set_code("hololens");
    _menu->add_item(robot_->joints.elbow_flexion->menu());
    _menu->add_item(robot_->joints.wrist_pronation->menu());
    _menu->add_item(robot_->joints.hand_taska->menu());

    // Parameters for receiving data
    int port = 7000;
    if (!_socket.bind("0.0.0.0", port)) {
        critical() << "Failed to bind on port" << port;
    }

    // Parameters for ending data to Hololens
    _addrTo.sin_family = AF_INET;
    inet_pton(AF_INET, "10.10.0.10", &_addrTo.sin_addr);
    _addrTo.sin_port = htons(7000);
}

Hololens::~Hololens()
{
    stop_and_join();
}

bool Hololens::setup()
{
    if (!robot_->joints.hand_taska->isconnected()) {
        robot_->joints.hand_taska->connect(TaskaHand::c_TaskaRight);
        if (!robot_->joints.hand_taska->isconnected())
            robot_->joints.hand_taska->connect(TaskaHand::c_TaskaLeft);
    }
    if (!robot_->joints.elbow_flexion->is_calibrated())
        robot_->joints.elbow_flexion->calibrate();

    robot_->user_feedback.leds->setBracelet(LedStrip::white);
    robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
    return true;
}

void Hololens::cleanup()
{
    robot_->joints.elbow_flexion->forward(0);
    robot_->joints.wrist_pronation->forward(0);
    robot_->user_feedback.leds->setBracelet(LedStrip::white);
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
        oscError = sendIntMessage("/Elbow",static_cast<int>(robot_->joints.elbow_flexion->pos()));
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
    return oscError;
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
                    robot_->joints.hand_taska->setGripPattern(TaskaHand::GRIP::GRIP_CUSTOM1);
                    std::cout << "Received co-contraction" << std::endl;
                    _handCurrent = 1;
                    break;
                case 2:
                    robot_->joints.hand_taska->setGripPattern(TaskaHand::GRIP::GRIP_CUSTOM2);
                    std::cout << "Received double contraction" << std::endl;
                    _handCurrent = 2;
                    break;
                case 3:
                    robot_->joints.hand_taska->setGripPattern(TaskaHand::GRIP::GRIP_CUSTOM3);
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
            robot_->joints.wrist_pronation->set_velocity_safe(data);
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
                robot_->joints.wrist_pronation->move_to(data,127);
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
            robot_->joints.elbow_flexion->set_velocity_safe(data);
            std::cout << "Setting elbow velocity to " << data << std::endl;
            _commandsent = true;
        }
    } else if (OscAddressMatch(addressPattern, "/Hololens/Elbow/Angle")) {
        double data;
        oscError = _oscMessage.OscMessageGetArgumentAsDouble(&data);
        if (_elbowEnabled && oscError==OscErrorNone) {
            robot_->joints.elbow_flexion->move_to(data,30);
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

OscError Hololens::sendIntMessage(const char * addressPattern, int number)
{
    OscError oscError = OscErrorNone;
    OscMessage oscMessage;
    oscMessage.OscMessageInitialise(addressPattern);
    oscError = oscMessage.OscMessageAddInt32(number);
    if (oscError == OscErrorNone)
        oscError = sendOscContents(oscMessage);
    return oscError;
}

OscError Hololens::sendOscContents(OscMessage oscMessage)
{
    size_t message_size=0;
    char message[MAX_OSC_PACKET_SIZE];
    OscError oscError = OscErrorNone;
    oscError = oscMessage.OscMessageToCharArray(&message_size, message, MAX_OSC_PACKET_SIZE);
    if (oscError != OscErrorNone) {
        debug() << "Failed to send OSC message : " << OscErrorGetMessage(oscError);
    } else {
        bool err = _socket.send(message, message_size, _addrTo);
        if (!err)
            std::cout << "Error #" << errno << " : " << strerror(errno) << std::endl;
    }
    return oscError;
}

void Hololens::myoControl()
{
    static uint16_t tmpEmg[Cybathlon::c_nElectrodes][Cybathlon::c_filterOrder + 1] = { {0} };
    static double tmpEmgFilt[Cybathlon::c_nElectrodes] = {0.};
    static uint16_t emgFilt[Cybathlon::c_nElectrodes] = {0};
    static bool b_isElbowMoving = false;
    static bool b_isWristMoving = false;
    static bool b_isWristCccActive = false;

    // Read and filter EMG signal
    readAllADC();
    for (int i = 0; i < Cybathlon::c_nElectrodes; i++) {
        for (int j = Cybathlon::c_filterOrder; j > 0; j--) {
            tmpEmg[i][j] = tmpEmg[i][j - 1];
        }
        tmpEmg[i][0] = emgValues_[i];
        tmpEmgFilt[i] = 0.;
    }
    for (int i = 0; i < Cybathlon::c_nElectrodes; i++) {
        for (int j = 0; j < Cybathlon::c_filterOrder + 1; j++) {
            tmpEmgFilt[i] = tmpEmgFilt[i] + static_cast<double>(tmpEmg[i][j]) * Cybathlon::c_filterCoef[j];
        }
        emgFilt[i] = static_cast<uint16_t>(tmpEmgFilt[i]);
    }
    for (int i = 0; i < Cybathlon::c_nElectrodes; i++) {
        emgValues_[i] = emgFilt[i];
    }

    int16_t wristButtonsValue = robot_->sensors.adc0->readADC_SingleEnded(0);
    processHand(emgValues_[0], emgValues_[1], wristButtonsValue);

    // Elbow control: EMG3 and EMG5
    if (emgValues_[2] > Cybathlon::c_emgTh[2] &&  // EMG3 activation
        emgValues_[3] < emgValues_[2] + 500 &&
        emgValues_[4] < emgValues_[2] &&
        emgValues_[5] < emgValues_[2] + 500) {
        robot_->joints.elbow_flexion->set_velocity_safe(32); // Elbow flexion
        b_isElbowMoving = true;
    } else if (emgValues_[4] > Cybathlon::c_emgTh[4] &&  // EMG5 activation
        emgValues_[2] < emgValues_[4] &&
        emgValues_[3] < emgValues_[4] - 500 &&
        emgValues_[5] < emgValues_[4]) {
        robot_->joints.elbow_flexion->set_velocity_safe(-32); // Elbow extension
        b_isElbowMoving = true;
    } else if (b_isElbowMoving) {
        robot_->joints.elbow_flexion->set_velocity_safe(0);
        if (robot_->joints.wrist_flexion) {
            robot_->joints.wrist_flexion->set_velocity_safe(0);
        }
        b_isElbowMoving = false;
    }

    // Wrist rotator control: IMU or EMG4 and EMG6
    if (b_isWristCccActive) {  // Toggle mode
        robot_->joints.wrist_pronation->forward(0);  // Stop wrist
        robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
        b_isWristCccActive = false;
    }
    if (emgValues_[5] > Cybathlon::c_emgTh[5] &&  // EMG6 activation
        emgValues_[2] < emgValues_[5] &&
        emgValues_[3] < emgValues_[5] - 500 &&
        emgValues_[4] < emgValues_[5] && !b_isElbowMoving) {
        robot_->joints.wrist_pronation->forward(127);  // ~ 100°/s
        b_isWristMoving = true;
    } else if (emgValues_[3] > Cybathlon::c_emgTh[3] &&  // EMG4 activation
        emgValues_[2] < emgValues_[3] &&
        emgValues_[4] < emgValues_[3] &&
        emgValues_[5] < emgValues_[3] - 500 && !b_isElbowMoving) {
        robot_->joints.wrist_pronation->backward(127);
        b_isWristMoving = true;
    } else if (b_isWristMoving) {
        robot_->joints.wrist_pronation->forward(0);
        b_isWristMoving = false;
    }
}

void Hololens::processHand(uint16_t emgBiceps, uint16_t emgTriceps, int16_t wristButtonsLevel)
{
    // Thresholds for analog output corresponding to wrist buttons
    const int16_t wristButtonsTh1 = 9000;   // Blue
    const int16_t wristButtonsTh2 = 17000;  // White
    const int16_t wristButtonsTh3 = 25000;  // Red
    // N.B.: All durations are given in number of timesteps (ms divided by loop period)
    // Required duration of grip change phase
    const int gripChangeTh = 600 / 40;
    // Required duration of button press to stop loop
    const int loopStopTh = 800 / 40;

    static bool b_isGripChanging = false;  // Is the hand currently moving to change grip pattern
    static int gripChangeDuration = 0;     // Duration of current grip change phase
    static bool prevBtnPress = false;      // Short-term memory of button binary state (pressed or released)
    static int btnPressDuration = 0;       // Duration of current button press
    static TaskaHand::GRIP nextGrip;

    if (b_isGripChanging) {  // Grip change phase ongoing
        // Hand is not responsive to buttons nor contractions during this phase
        if (gripChangeDuration < gripChangeTh) {
            gripChangeDuration++;
        } else {
            gripChangeDuration = 0;
            b_isGripChanging = false;
        }
    } else {
        // WRIST BUTTONS
        if (wristButtonsLevel > wristButtonsTh1) {
            prevBtnPress = true;
            btnPressDuration++;
            if (btnPressDuration == 1) {  // Button press just starting
                if (wristButtonsLevel > wristButtonsTh3) {
                    nextGrip = TaskaHand::GRIP::GRIP_CUSTOM1;
                    robot_->user_feedback.leds->setBracelet(LedStrip::red);
                } else if (wristButtonsLevel > wristButtonsTh2) {
                    nextGrip = TaskaHand::GRIP::GRIP_CUSTOM2;
                    robot_->user_feedback.leds->setBracelet(LedStrip::white);
                } else {
                    nextGrip = TaskaHand::GRIP::GRIP_CUSTOM3;
                    robot_->user_feedback.leds->setBracelet(LedStrip::blue);
                }
                // Grip profile is updated but grip will not change until button release
            } else if (btnPressDuration == loopStopTh) {
                robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
            }
        } else {
            if (prevBtnPress) {  // Button just released
                // Effects triggered by wrist buttons happen on release, not on press
                if (btnPressDuration < loopStopTh) {
                    // Change grip pattern to current profile's first item
                    robot_->joints.hand_taska->setGripPattern(nextGrip);
                    b_isGripChanging = true;
                    robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
                } else {
                    std::cout << "Stopped by long button press" << std::endl;
                    MenuBackend::broker.handle_input("stop");
                }
                btnPressDuration = 0;
            } else {
                // CONTRACTION STATE MACHINE
                // Biceps is contracting
                if (emgBiceps > Cybathlon::c_emgTh[0] && emgBiceps > emgTriceps) {
                    robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 2, 5);
                // Triceps is contracting
                } else if (emgTriceps > Cybathlon::c_emgTh[1] && emgTriceps > emgBiceps) {
                    robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 1, 5);
                // No contraction
                } else if (emgBiceps < Cybathlon::c_emgTh[0] && emgTriceps < Cybathlon::c_emgTh[1]) {
                    robot_->joints.hand_taska->makeContraction(TaskaHand::STOP);
                }
            }
            prevBtnPress = false;
        }
    }
}

void Hololens::readAllADC() // Optimized function to read all 8 electrodes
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
    for (int i = 0; i < Cybathlon::c_nElectrodes; i++) {
        if (emgValues_[i] > 60000) {
            emgValues_[i] = 0;
        }
    }
}
