#include "training_box.h"
#include "ui/visual/ledstrip.h"
#include <random>
#include <iostream>
#include <filesystem>

std::array<std::string, 6> TrainingBox::s_instructionAudioFiles;
std::array<LedStrip::color, 4> TrainingBox::s_gripColors;

TrainingBox::TrainingBox(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Training Box", .025)
    , robot_(robot)
{
    _menu->set_description("Training Box");
    _menu->set_code("train");

    emgTh_[0] = 4000;
    emgTh_[1] = 4000;
    emgTh_[2] = 3000;
    emgTh_[3] = 2500;
    emgTh_[4] = 1200;
    emgTh_[5] = 2500;

    filterCoef_[0] = 0.1881;
    filterCoef_[1] = 0.3428;
    filterCoef_[2] = 0.3428;
    filterCoef_[3] = 0.1881;

    s_gripColors = {LedStrip::yellow,
                    LedStrip::green,
                    LedStrip::blue,
                    LedStrip::red };

    s_instructionAudioFiles = {"fermer_main",
                               "ouvrir_main",
                               "poignet_droite",
                               "poignet_gauche",
                               "etendre_coude",
                               "plier_coude"};
}

TrainingBox::~TrainingBox()
{
    stop_and_join();
}

bool TrainingBox::setup()
{
    // Record myo data in txt file
    std::string filename = "myo_training";
    std::string suffix;
    int cnt = 0;
    std::string extension = ".txt";
    do {
        ++cnt;
        suffix = "_" + std::to_string(cnt);
    } while (std::filesystem::exists(filename + suffix + extension));
    file_ = std::ofstream(filename + suffix + extension);
    if (!file_.good()) {
        critical() << "Failed to open" << (filename + suffix + extension);
        return false;
    }

    ledColors_ = std::vector<LedStrip::color>(11, LedStrip::none);
    robot_->user_feedback.leds->set(LedStrip::none, 11);
    for (uint16_t i = 0; i < c_nElectrodes; i++) {
        emgValues_[i] = 0;
    }
    start_ = 1;
    startTime_ = clock::now(); 
    return true;
}

void TrainingBox::cleanup()
{
    robot_->user_feedback.leds->set(LedStrip::white, 11);
    start_ = 1;
}

void TrainingBox::loop(double, clock::time_point time)
{
    static int mode = 0;  // 0: Hand state machine. 1: single EMG prompt. 2: EMG sequence prompt
    static bool prevBtnPress = true;
    static bool btnPress = true;

    static uint16_t tmpEmg[c_nElectrodes][c_filterOrder + 1] = { {0} };
    static double tmpEmgFilt[c_nElectrodes] = {0.};
    static uint16_t emgFilt[c_nElectrodes] = {0};

    static bool publishEmg = true;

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
        for (int j = 0; j < c_filterOrder + 1; j++) {
            tmpEmgFilt[i] = tmpEmgFilt[i] + static_cast<double>(tmpEmg[i][j]) * filterCoef_[j];
        }
        emgFilt[i] = static_cast<uint16_t>(tmpEmgFilt[i]);
    }
    if (applyEmgFilter_) {
        for (int i = 0; i < c_nElectrodes; i++) {
            emgValues_[i] = emgFilt[i];
        }
    }

    // Publish EMG values every other loop cycle
    if (publishEmg) {
        for (uint16_t i = 0; i < c_nElectrodes; i++) {
            _mqtt.publish("sam/emg/time/" + std::to_string(i), std::to_string(emgValues_[i]));
            //std::cout << _electrodes[i] << "\t";
        }
        //std::cout << std::endl;
    }
    publishEmg = !publishEmg;

    if (start_) {
        currStateDuration = 0;
        needNewPrompt_ = true;
        targetSequence_.clear();
        start_ = 0;
    }

    btnPress = robot_->btn1;
    if (!btnPress && prevBtnPress) {  // On button release
        currStateDuration = 0;
        needNewPrompt_ = true;
        targetSequence_.clear();
        // Change mode
        mode = (mode + 1) % 3;
    }
    prevBtnPress = btnPress;  // Update short-term memory

    switch (mode) {
    case 0:
        handStateMachine(emgValues_[0], emgValues_[1]);
        break;
    case 1:
        promptRandomElectrode();
        break;
    case 2:
        promptRandomSequence();
        break;
    }

    // Update LEDs
    robot_->user_feedback.leds->set(ledColors_);

    // Record data
    file_ << timeWithDelta << "\t" << emgFilt[0] << "\t" << emgFilt[1] << "\t" << emgFilt[2] << "\t" << emgFilt[3] << "\t" << emgFilt[4] << "\t" << emgFilt[5] << "\t" << mode << std::endl;
}

void TrainingBox::handStateMachine(int emgBiceps, int emgTriceps)
{
    // N.B.: All durations are given in number of timesteps (ms divided by loop period)
    // Valid duration ranges for contraction and release phases
    // Min duration for contraction is already defined as a class constant
    const int contractMaxDuration = 240 / 25;
    const int releaseMinDuration = 80 / 25;
    const int releaseMaxDuration = 320 / 25;
    // Gains for converting EMG intensity into led value
    const double gainBiceps = 255 / (2. * emgTh_[0]);
    const double gainTriceps = 255 / (2. * emgTh_[1]);
    // Current state in state machine detecting multiple contractions
    static int currState = 0;
    // Index of current grip pattern, from 0 to 3
    static int globalCurrentGrip = 0;

    // Reset LED colors
    std::fill(ledColors_.begin(), ledColors_.end(), LedStrip::none);
    // Different labels for LEDs in this mode:
    // - Grip 1 - Yellow
    // - Grip 2 - Green
    // - Grip 3 - Blue
    // - Grip 4 - Red
    // - Biceps - Green to blue: contraction gauge. Red: triple contraction
    // - Triceps - Green to blue: contraction gauge. Red: triple contraction
    int ledValue; // Used to blend blue and green for contraction gauge

    // Biceps is contracting
    if (emgBiceps > emgTh_[0] && emgBiceps > emgTriceps) {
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
            // Mock variable-speed hand opening with a progressive change of colors (green to blue)
            ledValue = gainBiceps * (emgBiceps - emgTh_[0]);
            ledColors_[4] = LedStrip::color(0, 255 - ledValue, ledValue, 0);
            break;
        default:
            break;
        }
    // Triceps is contracting
    } else if (emgTriceps > emgTh_[1] && emgTriceps > emgBiceps) {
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
            ledValue = gainTriceps * (emgTriceps - emgTh_[1]);
            ledColors_[5] = LedStrip::color(0, 255 - ledValue, ledValue, 0);
        default:
            break;
        }
    // No contraction
    } else if (emgBiceps < emgTh_[0] && emgTriceps < emgTh_[1]) {
        switch (currState) {
        case 19: case 29:  // Held contraction just stopped
            currState = 0;  // Go back to neutral state
            currStateDuration = 0;
            // Corresponding LEDs have already been turned off
            break;
        case 11: case 21: case 12: case 22: case 13: case 23: // Contraction just stopped (first, second or third)
            if (currStateDuration < c_contractMinDuration) {  // Contraction was too short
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
                currState = 0;
                currStateDuration = 0;
                robot_->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
                // Light corresponding LED
                ledColors_[globalCurrentGrip] = s_gripColors[globalCurrentGrip];
            } else {
                currStateDuration++;
            }
            break;
        case 03: case 06:  // Third release ongoing (03 biceps, 06 triceps)
            if (currStateDuration > releaseMaxDuration) {  // Not followed by fourth contraction
                currState = 0;
                robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
                // Light corresponding LED: 4 for biceps, 5 for triceps
                ledColors_[(currState == 03 ? 4 : 5)] = LedStrip::red;
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
            } else {
                currStateDuration++;
            }
            break;
        default:
            break;
        }
    }
}

void TrainingBox::promptRandomElectrode()
{
    // Index of muscle site
    // 0: Hand closing (EMG0). 1: Hand opening (EMG1).
    // 2: Wrist pronation (EMG5). 3: Wrist supination (EMG3)
    // 4: Elbow extension (EMG4). 5: Elbow flexion (EMG2)
    static int targetMuscleSite;           // Which muscle site the user is prompted to contract
    static int contractedMuscleSite = -1;  // Which site is actually contracted

    if (needNewPrompt_) {
        // Select random electrode
        srand(std::time(nullptr));
        targetMuscleSite = rand() % 6;
        // Reset state
        needNewPrompt_ = false;
        currStateDuration = 0;
        contractedMuscleSite = -1;

        // Audio instruction indicating target muscle site
        std::string audioCmd = ("aplay -q sounds/" +
                                s_instructionAudioFiles[targetMuscleSite] +
                                ".wav");
        system(audioCmd.c_str());
    } else {
        contractedMuscleSite = detectContractedSite();
        if (contractedMuscleSite == targetMuscleSite) {  // Correct site
            ledColors_[targetMuscleSite] = LedStrip::green;
            currStateDuration++;
            if (currStateDuration > c_contractMinDuration) {
                robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
                needNewPrompt_ = true;
                currStateDuration = 0;
            }
        } else {  // Incorrect site
            currStateDuration = 0;
            ledColors_[targetMuscleSite] = LedStrip::red;
            if (contractedMuscleSite > -1)
                ledColors_[contractedMuscleSite] = LedStrip::yellow;
        }
    }
}

void TrainingBox::promptRandomSequence()
{
    const int waitDuration = 1000 / 25;
    static bool wait = true;
    // Prompt sequence gets longer as user succeeds
    static int promptLength = 1;
    // Index of prompt item to show or to contract
    static int currPromptItem = 0;
    // Which muscle site is actually contracted
    static int contractedMuscleSite = -1;

    if (wait) {  // Waiting state for LEDs to stay on for a while
        currStateDuration++;
        if (currStateDuration == waitDuration) {
            wait = false;
            currStateDuration = 0;
        }
    } else {
        if (needNewPrompt_) {  // Renew prompt sequence
            if (targetSequence_.size() == 0) {  // Generate items first
                srand(std::time(nullptr));
                for (int i = 0; i < promptLength; i++) {
                    int nextPromptItem = rand() % 6;
                    if (i > 0) {
                        while (nextPromptItem == targetSequence_[i - 1]) {
                            nextPromptItem = rand() % 6;
                        }
                    }
                    targetSequence_.push_back(nextPromptItem);
                }
                wait = true;
            } else {  // Then, show new sequence with LEDs and sounds
                int currLed = targetSequence_[currPromptItem];
                ledColors_[currLed] = LedStrip::blue;
                robot_->user_feedback.buzzer->makeNoise(Buzzer::STANDARD_BUZZ, 800 + currLed * 150);
                currPromptItem++;
                wait = true;
                if (currPromptItem < promptLength) {
                    currPromptItem = 0;
                    needNewPrompt_ = false;
                    contractedMuscleSite = -1;
                }
            }
        } else {  // User tries to reproduce sequence of contractions
            contractedMuscleSite = detectContractedSite();
            if (contractedMuscleSite == targetSequence_[currPromptItem]) {  // Correct site
                ledColors_[contractedMuscleSite] = LedStrip::green;
                currStateDuration++;
                if (currStateDuration > c_contractMinDuration) {  // Move on to next sequence item
                    currPromptItem++;
                    currStateDuration = 0;
                    if (currPromptItem < promptLength) {
                        robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
                    } else {  // Reached end of sequence
                        robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
                        wait = true;
                        currPromptItem = 0;
                        needNewPrompt_ = true;
                        contractedMuscleSite = -1;
                        targetSequence_.clear();
                    }
                }
            } else {  // Incorrect site
                currStateDuration = 0;
                ledColors_[targetSequence_[currPromptItem]] = LedStrip::red;
                if (contractedMuscleSite > -1)
                    ledColors_[contractedMuscleSite] = LedStrip::yellow;
                // Reset current attempt to reproduce sequence
                robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ, 500);
                wait = true;
                currPromptItem = 0;
            }
        }
    }
}

int TrainingBox::detectContractedSite()
{
    int ret = -1;

    if (emgValues_[2] > emgTh_[2] &&  // EMG2 activation
               emgValues_[3] < emgValues_[2] + 500 &&
               emgValues_[4] < emgValues_[2] &&
               emgValues_[5] < emgValues_[2] + 500 ) {
        ret = 5; // Elbow flexion
    } else if (emgValues_[4] > emgTh_[4] &&  // EMG4 activation
               emgValues_[2] < emgValues_[4] &&
               emgValues_[3] < emgValues_[4] - 500 &&
               emgValues_[5] < emgValues_[4]) {
        ret = 4; // Elbow extension
    } else if (emgValues_[5] > emgTh_[5] &&  // EMG5 activation
               emgValues_[2] < emgValues_[5] &&
               emgValues_[3] < emgValues_[5] + 500 &&
               emgValues_[4] < emgValues_[5]) {
        ret = 2;  // Wrist pronation
    } else if (emgValues_[3] > emgTh_[3] &&  // EMG3 activation
               emgValues_[2] < emgValues_[3] &&
               emgValues_[4] < emgValues_[3] &&
               emgValues_[5] < emgValues_[3] - 500) {
        ret = 3;  // Wrist supination
    } else if (emgValues_[0] > emgTh_[0] &&
               emgValues_[0] > emgValues_[1]) {
        ret = 0;  // Hand closing
    } else if (emgValues_[1] > emgTh_[1] &&
               emgValues_[1] > emgValues_[0]) {
        ret = 1;  // Hand opening
    }

    return ret;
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

    for (uint16_t i = 0; i < c_nElectrodes; i++) {
        if (emgValues_[i] > 60000) {
            emgValues_[i] = 0;
        }
    }
}
