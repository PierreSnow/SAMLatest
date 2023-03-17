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
// These two arrays are defined outside of constructor so that their values
// exist even if no Cybathlon object is created during initialization
std::array<uint16_t, Cybathlon::c_nElectrodes> Cybathlon::s_emgTh = {4000,
                                                                     4000,
                                                                     3000,
                                                                     2500,
                                                                     1200,
                                                                     2500};//,
                                                                     //9000,   // @SM find
                                                                     //9000};  // thresholds
std::array<double, Cybathlon::c_filterOrder + 1> Cybathlon::s_filterCoef = {0.1881,
                                                                            0.3428,
                                                                            0.3428,
                                                                            0.1881};

Cybathlon::Cybathlon(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Cybathlon", 0.04)
    , robot_(robot)
    , lambdaW_("lambda wrist", BaseParam::ReadWrite, this, 2) 
    , thresholdW_("threshold wrist", BaseParam::ReadWrite, this, 5.)
{
    if (!check_ptr(robot_->joints.elbow_flexion, robot_->joints.wrist_pronation, robot_->joints.hand_taska)) {
        throw std::runtime_error("Cybathlon prototype is missing components");
    }

    _menu->set_description("Cybathlon");
    _menu->set_code("cyb");
    _menu->add_item("init", "Initialize NG IMU", [this](std::string) { this->initIMU(); });
    _menu->add_item("touch", "(De-)activate touch mode", [this](std::string) { this->changeTouch(); });

    _menu->add_item(robot_->joints.elbow_flexion->menu());
    _menu->add_item(robot_->joints.wrist_pronation->menu());
    _menu->add_item(robot_->joints.hand_taska->menu());
    if (robot_->joints.wrist_flexion) {
        _menu->add_item(robot_->joints.wrist_flexion->menu());
    }

    for (int i = 0; i < c_nElectrodes; i++) {
        emgValues_[i] = 0;
    }

    // Double contractions of biceps or triceps switch within the global set of four grips
    s_gripGlobalSet = {TaskaHand::GRIP::GRIP_CUSTOM4,      // "TriAlt": Grab bottle by the neck
                       TaskaHand::GRIP::GRIP_CUSTOM2,      // "PincAlt": Grasp tiny objects
                       TaskaHand::GRIP::GRIP_CUSTOM1,      // "Gobelet": Manipulate cups accurately
                       TaskaHand::GRIP::GRIP_OPPOSITION};  // Stack cups firmly
    // Color code to easily keep track of which grip is currently active
    s_gripColorMap = { {s_gripGlobalSet[0], LedStrip::red},   // Like the Coca Cola crate used to carry bottles
                       {s_gripGlobalSet[1], LedStrip::blue},  // Like the Ikea box where items are placed
                       {s_gripGlobalSet[2], LedStrip::yellow},
                       {s_gripGlobalSet[3], LedStrip::green} };
    // Each profile is associated with one Cybathlon task and includes two grip patterns
    s_gripProfileBottleCrate = {s_gripGlobalSet[0], s_gripGlobalSet[3]};        // Red
    s_gripProfileCupStacking = {s_gripGlobalSet[2], s_gripGlobalSet[3]};        // White
    s_gripProfileCleanSweep = {s_gripGlobalSet[1], TaskaHand::GRIP::GRIP_KEY};  // Blue
}

Cybathlon::~Cybathlon()
{
    robot_->joints.elbow_flexion->forward(0);
    robot_->joints.wrist_pronation->forward(0);
    if (robot_->joints.wrist_flexion) {
        robot_->joints.wrist_flexion->forward(0);
    }
    stop_and_join();
}

void Cybathlon::cleanup()
{
    robot_->joints.wrist_pronation->forward(0);
    //robot_->joints.wrist_pronation->set_velocity_safe(0);
    robot_->joints.elbow_flexion->forward(0);
    if (robot_->joints.wrist_flexion) {
        robot_->joints.wrist_flexion->forward(0);
    }
    robot_->user_feedback.leds->set(LedStrip::white, 10);
    file_.close();
}

bool Cybathlon::setup()
{
    if (!robot_->joints.hand_taska->isconnected()) {
        robot_->joints.hand_taska->connect(TaskaHand::c_TaskaRight);
        if (!robot_->joints.hand_taska->isconnected())
            robot_->joints.hand_taska->connect(TaskaHand::c_TaskaLeft);
    }
    if (!robot_->joints.elbow_flexion->is_calibrated())
        robot_->joints.elbow_flexion->calibrate();
    //robot_->joints.wrist_pronation->set_encoder_position(0);
    //robot_->joints.wrist_pronation->set_calibrated(true);
    if (!robot_->joints.wrist_pronation->is_calibrated()) {
        robot_->joints.wrist_pronation->calibrate();
    }
    if (robot_->joints.wrist_flexion) {
        if (!robot_->joints.wrist_flexion->is_calibrated()) {
            robot_->joints.wrist_flexion->calibrate();
        }
    }

    changeGripPattern(s_gripGlobalSet[0]);

    cntImu_ = 0.;

    // Record myo data in txt file
    std::string filename("myo_cybathlon");
    std::string extension(".txt");
    std::string suffix, path;
    int cntfile_ = 0;
    do {
        ++cntfile_;
        suffix = "_" + std::to_string(cntfile_);
        path = filename + suffix + extension;
    } while (std::filesystem::exists(path));
    file_ = std::ofstream(path);
    if (!file_.good()) {
        critical() << "Failed to open" << (path);
        return false;
    }

    robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
    startTime_ = clock::now();
    return true;
}

void Cybathlon::loop(double dt, clock::time_point time)
{
    static uint16_t tmpEmg[c_nElectrodes][c_filterOrder + 1] = { {0} };
    static double tmpEmgFilt[c_nElectrodes] = {0.};
    static uint16_t emgFilt[c_nElectrodes] = {0};
    static bool b_isElbowMoving = false;
    static bool b_isWristMoving = false;
    static bool b_isWristCccActive = false;

    double timeWithDelta = std::chrono::duration_cast<std::chrono::microseconds>(time - startTime_).count();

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
        for (int j = 0; j<c_filterOrder + 1; j++) {
            tmpEmgFilt[i] = tmpEmgFilt[i] + static_cast<double>(tmpEmg[i][j]) * s_filterCoef[j];
        }
        emgFilt[i] = static_cast<uint16_t>(tmpEmgFilt[i]);
    }
    if (c_applyEmgFilter) {
        for (int i = 0; i < c_nElectrodes; i++) {
            emgValues_[i] = emgFilt[i];
        }
    }
    // Publish EMG values with MQTT
    for (int i = 0; i < c_nElectrodes; i++) {
        _mqtt.publish("sam/emg/time/" + std::to_string(i), std::to_string(emgValues_[i]));
        std::cout << emgValues_[i] << "\t";
    }
    std::cout << std::endl;

    // CAPACITIVE SENSORS
    if (useTouchSensor_)
        processTouch();

    // ACTUATORS
    // Hand control: EMG0 (biceps) and EMG1 (triceps)
    int16_t wristButtonsValue = robot_->sensors.adc1->readADC_SingleEnded(0);
    processHandMotion(emgValues_[0], emgValues_[1], wristButtonsValue);

    // Elbow control: EMG2 and EMG4
    if (emgValues_[2] > s_emgTh[2] &&  // EMG2 activation
        emgValues_[3] < emgValues_[2] + 500 &&
        emgValues_[4] < emgValues_[2] &&
        emgValues_[5] < emgValues_[2] + 500 ) {
        robot_->joints.elbow_flexion->set_velocity_safe(40); // Elbow flexion
        b_isElbowMoving = true;
    } else if (emgValues_[4] > s_emgTh[4] &&  // EMG4 activation
        emgValues_[2] < emgValues_[4] &&
        emgValues_[3] < emgValues_[4] - 500 &&
        emgValues_[5] < emgValues_[4]) {
        robot_->joints.elbow_flexion->set_velocity_safe(-40); // Elbow extension
        b_isElbowMoving = true;
    } else if (b_isElbowMoving) {
        robot_->joints.elbow_flexion->set_velocity_safe(0);
        if (robot_->joints.wrist_flexion) {
            robot_->joints.wrist_flexion->set_velocity_safe(0);
        }
        b_isElbowMoving = false;
    }

    // Wrist rotator control: IMU or EMG3 and EMG5
    if (robot_->btn1) { // CCC Mode
        if (!b_isWristCccActive) {  // Toggle mode
            cntImu_ = 0;  // Initialize counter for CCC
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            b_isWristCccActive = true;
            robot_->user_feedback.leds->set(LedStrip::red, 10);
        }

        int initcntImu_ = 10;
        double qFA[4];
        if (robot_->sensors.ng_imu) {
            robot_->sensors.ng_imu->get_quat(qFA);
        }
        Eigen::Quaterniond qFA_record(qFA[0], qFA[1], qFA[2], qFA[3]);

        if (cntImu_ == 0) {
            lawImu_.initialization();
        } else if (cntImu_ <= initcntImu_) {
            lawImu_.initialPositions(qFA_record, cntImu_, initcntImu_);
        } else {
            lawImu_.rotationMatrices(qFA_record);
            lawImu_.controlLawWrist(lambdaW_, thresholdW_ * M_PI / 180);
            double wristVel = lawImu_.returnWristVel_deg();
            if (wristVel > 0.) {
                robot_->joints.wrist_pronation->forward(c_velPronoSupGain * wristVel);
            } else {
                robot_->joints.wrist_pronation->backward(- c_velPronoSupGain * wristVel);
            }
            if (cntImu_ % 50 == 0) {
                lawImu_.displayData();
            }
        }
        cntImu_++;
    // EMG-based
    } else {
        if (b_isWristCccActive) {  // Toggle mode
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            b_isWristCccActive = false;
            changeGripPattern(robot_->joints.hand_taska->getGripPattern());
        }
        if (emgValues_[5] > s_emgTh[5] &&  // EMG5 activation
            emgValues_[2] < emgValues_[5] &&
            emgValues_[3] < emgValues_[5] + 500 &&
            emgValues_[4] < emgValues_[5] && !b_isElbowMoving) {
            robot_->joints.wrist_pronation->forward(110);  // 110 / 1.27 ~ 87°/s
            b_isWristMoving = true;
        } else if (emgValues_[3] > s_emgTh[3] &&  // EMG3 activation
            emgValues_[2] < emgValues_[3] &&
            emgValues_[4] < emgValues_[3] &&
            emgValues_[5] < emgValues_[3] - 500 && !b_isElbowMoving) {
            robot_->joints.wrist_pronation->backward(110);
            b_isWristMoving = true;
        } else if (b_isWristMoving) {
            robot_->joints.wrist_pronation->forward(0);
            b_isWristMoving = false;
        }
    }

    // SAVING DATA IN FILE
    file_ << timeWithDelta;
    for (int iEmg = 0; iEmg < 6; iEmg++)
        file_ << "\t" << tmpEmg[iEmg][0];
    file_ << "\t" << wristButtonsValue << "\t" << b_isWristCccActive;
    for (int iEmg = 0; iEmg < 6; iEmg++)
        file_ << "\t" << emgFilt[iEmg];
    file_ << "\t" << c_applyEmgFilter << std::endl;
}

void Cybathlon::processHandMotion(uint16_t emgBiceps, uint16_t emgTriceps, int16_t wristButtonsLevel)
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

    // Valid duration ranges for contraction and release phases
    const int contractMinDuration = 80 / 40;   // 50 / 25
    const int contractMaxDuration = 240 / 40;  // 200 / 25
    const int releaseMinDuration = 80 / 40;    // 50 / 25
    const int releaseMaxDuration = 320 / 40;   // 200 / 25
    // Current state in state machine detecting multiple contractions
    static int currState = 0;
    static int currStateDuration = 0;  // Duration of current state

    // Index of current grip pattern
    static int globalCurrentGrip = 0;    // 0-3: which element in the global set of four grips. -1: current grip is from a profile
    static int profileCurrentGrip = -1;  // 0-1: which element in the grip profile. -1: current grip is from global set
    // Currently active task-specific grip profile, among three available
    static std::array<TaskaHand::GRIP, 2>  gripProfile = s_gripProfileBottleCrate;
    // Cybathlon program begins with hand grip pattern set to TriAlt, ready for bottle task

    static bool b_isGripChanging = false;  // Is the hand currently moving to change grip pattern
    static int gripChangeDuration = 0;     // Duration of current grip change phase
    static bool prevBtnPress = false;      // Short-term memory of button binary state (pressed or released)
    static int btnPressDuration = 0;       // Duration of current button press

    // std::cout << currState << "\t" << currStateDuration << std::endl;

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
                    gripProfile = s_gripProfileBottleCrate;        // Will change to TriAlt, color code red
                } else if (wristButtonsLevel > wristButtonsTh2) {  // White: stack cups
                    gripProfile = s_gripProfileCupStacking;        // Will change to Gobelet, color code yellow
                } else {                                           // Blue: clean sweep
                    gripProfile = s_gripProfileCleanSweep;         // Will change to PincAlt, color code blue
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
                    profileCurrentGrip = 0;
                    globalCurrentGrip = -1;
                    changeGripPattern(gripProfile[0]);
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
                if (emgBiceps > s_emgTh[0] && emgBiceps > emgTriceps) {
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
                    case 01: // case 02:  // Release just stopped (first or second) $SM Double biceps disabled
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
                        if (globalCurrentGrip == 1 || gripProfile == s_gripProfileCleanSweep) {
                            // Medium or low speed depending on EMG intensity
                            uint16_t intensity = 3 + 3 * (emgBiceps > s_emgTh[0] * 2);
                            robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 2, intensity);
                        } else {
                            // Close as fast as possible
                            robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 2, 9);
                        }
                        break;
                    default:
                        currState = 0;
                        currStateDuration = 0;
                        break;
                    }
                // Triceps is contracting
                } else if (emgTriceps > s_emgTh[1] && emgTriceps > emgBiceps) {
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
                    case 04: case 05: // Release just stopped (first or second)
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
                        if (globalCurrentGrip == 1 || gripProfile == s_gripProfileCleanSweep) {
                            uint16_t intensity = 3 + 3 * (emgTriceps > s_emgTh[1] * 2);
                            robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 1, intensity);
                        } else {
                            robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 1, 9);
                        }
                        break;
                    default:
                        currState = 0;
                        currStateDuration = 0;
                        break;
                    }
                // No contraction
                } else if (emgBiceps < s_emgTh[0] && emgTriceps < s_emgTh[1]) {
                    switch (currState) {
                    case 19: case 29:  // Held contraction just stopped
                        currState = 0;  // Go back to neutral state
                        currStateDuration = 0;
                        robot_->joints.hand_taska->makeContraction(TaskaHand::STOP);
                        break;
                    case 11: case 21: case 22: // case 12: case 13: case 23: // Contraction just stopped (first, second or third)
                        // $SM Double biceps and triple disabled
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
                    case 05: // case 02:  // Second release ongoing $SM Double biceps disabled
                        if (currStateDuration > releaseMaxDuration) {  // Not followed by third contraction
                            int defaultGrip = 0;// (2 * currState - 4) / 3;  // Grip 0 for biceps (02), grip 2 for triceps (05)
                            globalCurrentGrip = (globalCurrentGrip == defaultGrip ? defaultGrip + 1 : defaultGrip);
                            profileCurrentGrip = -1;
                            changeGripPattern(s_gripGlobalSet[globalCurrentGrip]);
                            b_isGripChanging = true;
                            robot_->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
                            currState = 0;
                            currStateDuration = 0;
                        } else {
                            currStateDuration++;
                        }
                        break;
                    /*case 03: case 06:  // Third release ongoing (03 biceps, 06 triceps) $SM Triple disabled
                        // 0 becomes 1; -1 and 1 become 0
                        profileCurrentGrip = 1 - profileCurrentGrip * profileCurrentGrip;
                        globalCurrentGrip = -1;
                        changeGripPattern(gripProfile[profileCurrentGrip]);
                        b_isGripChanging = true;
                        robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
                        currState = 0;
                        currStateDuration = 0;
                        break;*/
                    default:
                        currState = 0;
                        currStateDuration = 0;
                        break;
                    }
                }
            }
            prevBtnPress = false;
        }
    }
}

void Cybathlon::changeGripPattern(TaskaHand::GRIP grip)
{
    std::map<TaskaHand::GRIP, LedStrip::color>::iterator keyVal = s_gripColorMap.find(grip);
    // White is default color if grip is not in global set
    LedStrip::color col = (keyVal == s_gripColorMap.end() ? LedStrip::white : keyVal->second);
    robot_->user_feedback.leds->set(col, 10);
    robot_->joints.hand_taska->setGripPattern(grip);
}

void Cybathlon::initIMU()
{
    if (robot_->sensors.ng_imu)
        robot_->sensors.ng_imu->send_command_algorithm_init();

    debug("Wait...");

    std::this_thread::sleep_for(std::chrono::seconds(6));
    robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
}

void Cybathlon::readAllADC() // Optimized function to read all 6 electrodes
{
    /* Channel allocation
       E0 = A0C2
       E1 = A0C3
       E2 = A2C2
       E3 = A2C0
       E4 = A3C2
       E5 = A3C0 */
    // Set configuration bits
    uint16_t config_global = ADS1015_REG_CONFIG_CQUE_NONE | // Disable the comparator (default val)
        ADS1015_REG_CONFIG_CLAT_NONLAT | // Non-latching (default val)
        ADS1015_REG_CONFIG_CPOL_ACTVLOW | // Alert/Rdy active low   (default val)
        ADS1015_REG_CONFIG_CMODE_TRAD | // Traditional comparator (default val)
        ADS1015_REG_CONFIG_DR_3300SPS | // 3300 samples per second (ie 860sps pour un ADS1115)
        ADS1015_REG_CONFIG_MODE_SINGLE | // Single-shot mode (default)
        robot_->sensors.adc0->getGain() | //Set PGA/voltage range
        ADS1015_REG_CONFIG_OS_SINGLE; // Set 'start single-conversion' bit

    uint16_t config_c0 = config_global | ADS1015_REG_CONFIG_MUX_SINGLE_0; //for channel 0
    //uint16_t config_c1 = config_global | ADS1015_REG_CONFIG_MUX_SINGLE_1; //for channel 1
    uint16_t config_c2 = config_global | ADS1015_REG_CONFIG_MUX_SINGLE_2; //for channel 2
    uint16_t config_c3 = config_global | ADS1015_REG_CONFIG_MUX_SINGLE_3; //for channel 3

    //Write config register to the ADC
    robot_->sensors.adc0->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);
    robot_->sensors.adc2->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);
    robot_->sensors.adc3->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);

    // Wait for the conversion to complete
    while (!(robot_->sensors.adc0->readRegister(ADS1015_REG_POINTER_CONFIG) >> 15))
        ;

    // Read the conversion results
    emgValues_[0] = robot_->sensors.adc0->readRegister(ADS1015_REG_POINTER_CONVERT);
    emgValues_[2] = robot_->sensors.adc2->readRegister(ADS1015_REG_POINTER_CONVERT);
    emgValues_[4] = robot_->sensors.adc3->readRegister(ADS1015_REG_POINTER_CONVERT);

    //Write config register to the ADC
    robot_->sensors.adc0->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c3);
    robot_->sensors.adc2->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c0);
    robot_->sensors.adc3->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c0);

    // Wait for the conversion to complete
    while (!(robot_->sensors.adc0->readRegister(ADS1015_REG_POINTER_CONFIG) >> 15))
        ;

    // Read the conversion results
    emgValues_[1] = robot_->sensors.adc0->readRegister(ADS1015_REG_POINTER_CONVERT);
    emgValues_[3] = robot_->sensors.adc2->readRegister(ADS1015_REG_POINTER_CONVERT);
    emgValues_[5] = robot_->sensors.adc3->readRegister(ADS1015_REG_POINTER_CONVERT);

    for (int i = 0; i < c_nElectrodes; i++) {
        if (emgValues_[i] > 60000) {
            emgValues_[i] = 0;
        }
    }
}

void Cybathlon::processTouch() // Try to use capacitive sensors to trigger actions
{
    static int etatCourant = 0;
    static int cntTouch_ = 0;
    static int previous = 0;
    int keyStatus = robot_->sensors.touchsensor->readKeyStatus();

    switch (etatCourant) {
    case 0:
        cntTouch_ = 0;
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
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            robot_->joints.hand_quantum->makeContraction(QuantumHand::CO_CONTRACTION);
            etatCourant = 0;
        } else if (keyStatus != 2)
            etatCourant = 0;
        break;
    case 4 :
        if (keyStatus==0) {
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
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
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            robot_->joints.hand_quantum->makeContraction(QuantumHand::DOUBLE_CONTRACTION);
            etatCourant = 0;
        } else if (keyStatus != 8)
            etatCourant = 0;
        break;
    case 8:
        if (keyStatus==0) {
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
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
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            robot_->joints.hand_quantum->makeContraction(QuantumHand::TRIPLE_CONTRACTION);
            etatCourant = 0;
        } else if (keyStatus != 4)
            etatCourant = 0;
        break;
    case 12:
        if (keyStatus==0) {
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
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
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            etatCourant = 0;
        } else if (keyStatus != 1)
            etatCourant = 0;
        break;
    case 16:
        if (keyStatus==0) {
            robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
            etatCourant = 0;
        } else if (keyStatus != 8)
            etatCourant = 0;
        break;
    case 17:
        if (cntTouch_ > 15) {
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
                cntTouch_++;
            } else {
                etatCourant = 0;
            }
        }
        break;
    }
}

void Cybathlon::changeTouch()  // Activate or deactivate the use of capacitive sensors
{
    useTouchSensor_= !useTouchSensor_;
    if (useTouchSensor_) {
        std::cout << "Tactile mode is now activated" << std::endl;
    } else {
        std::cout << "Tactile mode is now de-activated" << std::endl;
    }
}
