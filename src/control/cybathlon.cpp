#include "cybathlon.h"
#include "algo/myocontrol.h"
#include "ui/visual/ledstrip.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <filesystem>
#include <iostream>

std::array<TaskaHand::GRIP, 4> Cybathlon::s_gripGlobalSet;
std::map<TaskaHand::GRIP, LedStrip::color> Cybathlon::s_gripColorMap;
std::array<TaskaHand::GRIP, 2> Cybathlon::s_gripProfileBottleCrate, Cybathlon::s_gripProfileCupStacking, Cybathlon::s_gripProfileCleanSweep;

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
    _menu->add_item("init", "Initialize NG IMU", [this](std::string) { this->initIMU(); });
    _menu->add_item("touch", "(De-)activate touch mode", [this](std::string) { this->changeTouch(); });

    _menu->add_item(_robot->joints.elbow_flexion->menu());
    _menu->add_item(_robot->joints.wrist_pronation->menu());
    _menu->add_item(_robot->joints.hand_taska->menu());
    if (_robot->joints.wrist_flexion) {
        _menu->add_item(_robot->joints.wrist_flexion->menu());
    }

    _th[0] = 4000;
    _th[1] = 4000;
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

void Cybathlon::initIMU()
{
    if (_robot->sensors.ng_imu)
        _robot->sensors.ng_imu->send_command_algorithm_init();

    debug("Wait...");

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

void Cybathlon::changeGripPattern(TaskaHand::GRIP grip)
{
    std::map<TaskaHand::GRIP, LedStrip::color>::iterator keyVal = s_gripColorMap.find(grip);
    // White is default color if grip is not in global set
    LedStrip::color col = (keyVal == s_gripColorMap.end() ? LedStrip::white : keyVal->second);
    _robot->user_feedback.leds->set(col, 11);
    _robot->joints.hand_taska->setGripPattern(grip);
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

    // Double contractions of biceps or triceps switch within the global set of four grips
    s_gripGlobalSet = {TaskaHand::GRIP::GRIP_CUSTOM1,      // "GOB": Manipulate cups accurately
                       TaskaHand::GRIP::GRIP_OPPOSITION,   // Stack cups firmly, grasp and hold crate handle
                       TaskaHand::GRIP::GRIP_CLOSEPINCER,  // Grasp tiny objects
                       TaskaHand::GRIP::GRIP_CUSTOM4};     // "TRIPOD ALT": Grab bottle by the neck
    s_gripColorMap = { {s_gripGlobalSet[0], LedStrip::red},
                       {s_gripGlobalSet[1], LedStrip::green},
                       {s_gripGlobalSet[2], LedStrip::blue},
                       {s_gripGlobalSet[3], LedStrip::yellow} };
    // Each profile is associated with one Cybathlon task and includes two grip patterns
    s_gripProfileBottleCrate = {s_gripGlobalSet[3], s_gripGlobalSet[1]};
    s_gripProfileCupStacking = {s_gripGlobalSet[0], s_gripGlobalSet[1]};
    s_gripProfileCleanSweep = {s_gripGlobalSet[2], TaskaHand::GRIP::GRIP_KEY};  // Grasp thin objects

    changeGripPattern(s_gripGlobalSet[0]);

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

    _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
    _start_time = clock::now();
    return true;
}

void Cybathlon::loop(double dt, clock::time_point time)
{
    double timeWithDelta = std::chrono::duration_cast<std::chrono::microseconds>(time - _start_time).count();

    // Read and filter EMG signal
    readAllADC();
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
    // Publish EMG values with MQTT
    for (uint16_t i = 0; i < _n_electrodes; i++) {
        _mqtt.publish("sam/emg/time/" + std::to_string(i), std::to_string(_electrodes[i]));
        std::cout << _electrodes[i] << "\t";
    }
    std::cout << std::endl;

    // CAPACITIVE SENSORS
    if (_touch)
        processTouch();

    // ACTUATORS
    // EMG0 (biceps) and EMG1 (triceps) control hand
    int16_t wristButtonsValue = _robot->sensors.adc1->readADC_SingleEnded(0);
    processHandMotion(_electrodes[0], _electrodes[1], wristButtonsValue);
    // EMG2 and EMG4 control elbow flexion
    static bool b_isElbowMoving = false;
    if (_electrodes[2] > _th[2] &&  // EMG2 activation
        _electrodes[3] < _electrodes[2] + 500 &&
        _electrodes[4] < _electrodes[2] &&
        _electrodes[5] < _electrodes[2] + 500 ) {
        _robot->joints.elbow_flexion->set_velocity_safe(40); // Elbow flexion
        b_isElbowMoving = true;
    } else if (_electrodes[4] > _th[4] &&  // EMG4 activation
        _electrodes[2] < _electrodes[4] &&
        _electrodes[3] < _electrodes[4] - 500 &&
        _electrodes[5] < _electrodes[4]) {
        _robot->joints.elbow_flexion->set_velocity_safe(-30); // Elbow extension
        b_isElbowMoving = true;
    } else {
        _robot->joints.elbow_flexion->set_velocity_safe(0);
        if (_robot->joints.wrist_flexion) {
            _robot->joints.wrist_flexion->set_velocity_safe(0);
        }
        b_isElbowMoving = false;
    }

    // Wrist rotator control
    static bool b_isWristCccActive = false;
    if (_robot->btn1) { //CCC Mode
        if (!b_isWristCccActive) {  // Mode just changed
            _cnt_imu = 0;  // Initialize counter for CCC
            _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            b_isWristCccActive = true;
            // _robot->user_feedback.leds->set(LedStrip::red, 11);
        }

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
        _cnt_imu++;
    // EMG-based wrist control
    } else {
        if (b_isWristCccActive) {
            _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            b_isWristCccActive = false;
            // _robot->user_feedback.leds->set(LedStrip::green, 11);
        }

        if (_electrodes[5] > _th[5] &&  // EMG5 activation
            _electrodes[2] < _electrodes[5] &&
            _electrodes[3] < _electrodes[5] + 500 &&
            _electrodes[4] < _electrodes[5] && !b_isElbowMoving) {
            _robot->joints.wrist_pronation->forward(127);   // set_velocity_safe(80);
        } else if (_electrodes[3] > _th[3] &&  // EMG3 activation
            _electrodes[2] < _electrodes[3] &&
            _electrodes[4] < _electrodes[3] &&
            _electrodes[5] < _electrodes[3] - 500 && !b_isElbowMoving) {
            _robot->joints.wrist_pronation->backward(127);  // @SM Adjust value when motor is replaced
        } else {
            _robot->joints.wrist_pronation->set_velocity_safe(0);
        }
    }

    // SAVING DATA IN FILE
    _file << timeWithDelta;
    for (int iEmg = 0; iEmg < 6; iEmg++)
        _file << "\t" << tmp_elec[iEmg][0];
    _file << "\t" << wristButtonsValue << "\t" << b_isWristCccActive << "\t" << _elbow;
    for (int iEmg = 0; iEmg < 6; iEmg++)
        _file << "\t" << elec_filt[iEmg];
    _file << "\t" << _filter << std::endl;
}

void Cybathlon::processHandMotion(int emgBiceps, int emgTriceps, int16_t wristButtonsLevel)
{
    // Thresholds for analog output corresponding to wrist buttons
    const int16_t wristButtonsTh1 = 9000;   // Blue
    const int16_t wristButtonsTh2 = 17000;  // White
    const int16_t wristButtonsTh3 = 25000;  // Red
    // Required duration of grip change phase
    const int gripChangeTh = 15;
    // Required duration of button press to stop loop
    const int loopStopTh = 20;

    // Duration ranges for which contraction and release phases are valid, in number of timesteps (ms divided by loop period)
    const int contractMinDuration = 80 / 40;   // 50/25
    const int contractMaxDuration = 240 / 40;  // 200/25
    const int releaseMinDuration = 80 / 40;    // 50/25
    const int releaseMaxDuration = 320 / 40;   // 200/25
    // Current state in state machine detecting multiple contractions
    static int currState = 0;
    static int currStateDuration = 0;  // Duration of current state, in number of timesteps

    // Index of current grip pattern
    static int globalCurrentGrip = 0;    // 0-3: which element in the global set of four grips. -1: current grip is from a profile
    static int profileCurrentGrip = -1;  // 0-1: which element in the grip profile. -1: current grip is from global set
    // Currently active task-specific grip profile, among three available
    static std::array<TaskaHand::GRIP, 2>  gripProfile = s_gripProfileCupStacking;

    static bool b_isGripChanging = false;  // Is the hand currently moving to change grip pattern
    static int gripChangeDuration = 0;     // Duration of current grip change phase, in number of timesteps
    static bool prevBtnPress = false;      // Short-term memory of button binary state (pressed or released)
    static int btnPressDuration = 0;       // Duration of current button press, in number of timesteps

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
                if (wristButtonsLevel > wristButtonsTh3) {         // Red: carry bottles
                    gripProfile = s_gripProfileBottleCrate;
                } else if (wristButtonsLevel > wristButtonsTh2) {  // White: stack cups
                    gripProfile = s_gripProfileCupStacking;
                } else {                                           // Blue: clean sweep
                    gripProfile = s_gripProfileCleanSweep;
                }
            } else if (btnPressDuration == loopStopTh) {
                _robot->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
            }
        } else {
            if (prevBtnPress) {  // Button just released
                if (btnPressDuration < loopStopTh) {
                    // Immediately change grip pattern to current profile's first item
                    changeGripPattern(gripProfile[0]);
                    profileCurrentGrip = 0;
                    globalCurrentGrip = -1;
                    b_isGripChanging = true;
                    _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
                } else {
                    std::cout << "Loop stopped by long button press" << std::endl;
                    // This interrupts the control loop but does not return to submenu
                    stop();
                }
                btnPressDuration = 0;
            } else {
                // CONTRACTION STATE MACHINE
                // Biceps is contracting
                if (emgBiceps > _th[0] && emgBiceps > emgTriceps) {
                    switch (currState) {
                    case 0:  // Neutral state
                        currState = 11;  // Start first contraction
                        currStateDuration = 1;
                        break;
                    case 11: case 12: case 13: // Contraction ongoing (first, second or third)
                        if (currStateDuration > contractMaxDuration) {  // Contraction is too long
                            currState = 19;  // Go to "held contraction" state
                        } else {
                            currStateDuration++;  // Increase current contraction duration
                        }
                        break;
                    case 01: case 02:  // Release just stopped (first or second)
                        if (currStateDuration < releaseMinDuration) {  // Release was too short
                            currState = 0;  // Go back to neutral state
                            currStateDuration = 0;
                        } else {
                            currStateDuration = 1;  // Start next contraction
                            currState = (currState == 01 ? 12 : 13);
                        }
                        break;
                    case 19:  // Held contraction
                        // Hand closes more slowly for accuracy-oriented grip patterns
                        if (globalCurrentGrip == 2 || gripProfile == s_gripProfileCleanSweep) {
                            _robot->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 2, 3);
                            std::cout << "Slow" << std::endl;
                        } else if (globalCurrentGrip == 1 || (gripProfile != s_gripProfileCleanSweep && profileCurrentGrip == 1)) {
                            _robot->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 2, 9);
                            std::cout << "Fast" << std::endl;
                        } else {
                            _robot->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 2, 5);
                        }
                        break;
                    default:
                        break;
                    }
                // Triceps is contracting
                } else if (emgTriceps > _th[1] && emgTriceps > emgBiceps) {
                    switch (currState) {
                    case 0:  // Neutral state
                        currState = 21;  // Start first contraction
                        currStateDuration = 1;
                        break;
                    case 21: case 22: case 23:  // Contraction ongoing (first, second or third)
                        if (currStateDuration > contractMaxDuration) {
                            currState = 29;  // Go to "held contraction" state
                        } else {
                            currStateDuration++;
                        }
                        break;
                    case 04: //case 05: // Release just stopped (first or second) @SM Triceps triple disabled
                        if (currStateDuration < releaseMinDuration) {  // Release was too short
                            currState = 0;  // Go back to neutral state
                            currStateDuration = 0;
                        } else {
                            currStateDuration = 1;  // Start next contraction
                            currState = (currState == 04 ? 22 : 23);
                        }
                        break;
                    case 29:  // Held contraction
                        // Hand opens more slowly for accuracy-oriented grip patterns
                        if (globalCurrentGrip == 2 || gripProfile == s_gripProfileCleanSweep) {
                            _robot->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 1, 3);
                            std::cout << "Slow" << std::endl;
                        } else if (globalCurrentGrip == 1 || (gripProfile != s_gripProfileCleanSweep && profileCurrentGrip == 1)) {
                            _robot->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 1, 9);
                            std::cout << "Fast" << std::endl;
                        } else {
                            _robot->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 1, 5);
                        }
                    default:
                        break;
                    }
                // No contraction
                } else if (emgBiceps < _th[0] && emgTriceps < _th[1]) {
                    switch (currState)
                    {
                    case 19: case 29:  // Held contraction just stopped
                        currState = 0;  // Go back to neutral state
                        currStateDuration = 0;
                        _robot->joints.hand_taska->makeContraction(TaskaHand::STOP);
                        break;
                    case 11: case 21: case 12: case 22: case 13: case 23: // Contraction just stopped (first, second or third)
                        if (currStateDuration < contractMinDuration) {  // Contraction was too short
                            currState = 0;  // Go back to neutral state
                            currStateDuration = 0;
                        } else {
                            currStateDuration = 1;  // Start first release
                            // Transition rule: 11-12-13 => 01, 02, 03 and 21-22-23 => 04, 05, 06
                            currState -= (currState > 20 ? 17 : 10);
                        }
                        break;
                    case 01: case 04:  // First release ongoing
                        if (currStateDuration > releaseMaxDuration) {  // Release is too long
                            currState = 0;  // Go back to neutral state
                            currStateDuration = 0;
                        } else {
                            currStateDuration++;
                        }
                        break;
                    case 02: case 05:  // Second release ongoing
                        if (currStateDuration > releaseMaxDuration) {  // Not followed by third contraction
                            int defaultGrip = (2 * currState - 4) / 3;  // Grip 0 for biceps (02), grip 2 for triceps (05)
                            globalCurrentGrip = (globalCurrentGrip == defaultGrip ? defaultGrip + 1 : defaultGrip);
                            changeGripPattern(s_gripGlobalSet[globalCurrentGrip]);
                            profileCurrentGrip = -1;
                            currState = 0;
                            currStateDuration = 0;
                            b_isGripChanging = true;
                            _robot->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
                        } else {
                            currStateDuration++;
                        }
                        break;
                    case 03: // case 06:  // Third release ongoing (03 biceps, 06 triceps) @SM Triceps triple disabled
                        if (currStateDuration > releaseMaxDuration) {  // Not followed by fourth contraction
                            // 0 becomes 1; -1 and 1 become 0
                            profileCurrentGrip = 1 - profileCurrentGrip * profileCurrentGrip;
                            changeGripPattern(gripProfile[profileCurrentGrip]);
                            globalCurrentGrip = -1;
                            currState = 0;
                            b_isGripChanging = true;
                            _robot->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
                        } else {
                            currStateDuration++;
                        }
                        break;
                    default:
                        break;
                    }
                }
                // std::cout << currState << " " << currStateDuration << std::endl;
            }
            prevBtnPress = false;
        }
    }
}

void Cybathlon::processTouch() // Try to use capacitive sensors to trigger actions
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

void Cybathlon::changeTouch()  // Activate or deactivate the use of capacitive sensors
{
    _touch= !_touch;
    if (_touch) {
        std::cout << "Tactile mode is now activated" << std::endl;
    } else {
        std::cout << "Tactile mode is now de-activated" << std::endl;
    }
}
