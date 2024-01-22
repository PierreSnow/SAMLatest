#include "training_box.h"
#include "ui/visual/ledstrip.h"
#include <iostream>
#include <filesystem>
#include <algorithm>

TrainingBox::TrainingBox(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Training Box", 0.04)
    , robot_(robot)
{
    _menu->set_description("Training Box");
    _menu->set_code("train");

    // Prepare random number generation
    std::random_device rngSeed;
    const uint32_t seed = rngSeed();
    randNumGen_ = std::mt19937(seed);
    getRandTarget_ = std::uniform_int_distribution<uint32_t>(0, Cybathlon::c_nElectrodes - 1);
}

TrainingBox::~TrainingBox()
{
    stop_and_join();
}

bool TrainingBox::setup()
{
    // Record myo data in txt file
    std::string filename = "myo_training";
    std::string extension = ".txt";
    std::string suffix, path;
    int cnt = 0;
    do {
        ++cnt;
        suffix = "_" + std::to_string(cnt);
        path = filename + suffix + extension;
    } while (std::filesystem::exists(path));
    file_ = std::ofstream(path);
    if (!file_.good()) {
        critical() << "Failed to open" << (path);
        return false;
    }

    // Index of current grip pattern, from 0 to 3
    globalCurrentGrip_ = 0;  // First grip is default

    ledColors_ = std::vector<LedStrip::color>(Cybathlon::c_nElectrodes, LedStrip::none);
    ledColors_[0] = c_gripColors[0];  // Training box starts in state machine mode
    robot_->user_feedback.leds->set(ledColors_);

    for (int i = 0; i < Cybathlon::c_nElectrodes; i++) {
        emgValues_[i] = 0;
    }

    start_ = 1;
    startTime_ = clock::now(); 
    return true;
}

void TrainingBox::cleanup()
{
    robot_->user_feedback.leds->set(LedStrip::white, Cybathlon::c_nElectrodes);
    start_ = 1;
}

void TrainingBox::loop(double, clock::time_point time)
{
    static int mode = 0;  // 0: Hand state machine. 1: single EMG prompt. 2: EMG sequence prompt
    static bool prevBtnPress = true;
    static bool btnPress = true;

    // EMG acquisition parameters (coefficients and thresholds) are directly taken from Cybathlon class
    // (may cause issues after a change in number of electrodes!)
    static uint16_t tmpEmg[Cybathlon::c_nElectrodes][Cybathlon::c_filterOrder + 1] = { {0} };
    static double tmpEmgFilt[Cybathlon::c_nElectrodes] = {0.};
    static uint16_t emgFilt[Cybathlon::c_nElectrodes] = {0};

    static bool publishEmg = true;

    double timeWithDelta = std::chrono::duration_cast<std::chrono::microseconds>(time - startTime_).count();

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
    if (Cybathlon::c_applyEmgFilter) {
        for (int i = 0; i < Cybathlon::c_nElectrodes; i++) {
            emgValues_[i] = emgFilt[i];
        }
    }

    // Publish EMG values every other loop cycle
    if (publishEmg) {
        for (int iEmg = 0; iEmg < Cybathlon::c_nElectrodes; iEmg++) {
            _mqtt.publish("sam/emg/time/" + std::to_string(iEmg), std::to_string(emgValues_[iEmg]));
            //std::cout << emgValues_[i] << "\t";
        }
        //std::cout << std::endl;
    }
    publishEmg = !publishEmg;

    if (start_) {
        start_ = false;
        currStateDuration_ = 0;
    }

    btnPress = robot_->btn2;
    if (!btnPress && prevBtnPress) {  // Change mode on button release
        mode = (mode + 1) % 3;
        currStateDuration_ = 0;
        // Reset LEDs
        std::fill(ledColors_.begin(), ledColors_.end(), LedStrip::none);
        if (mode == 0) {
            globalCurrentGrip_ = 0;           // Reset current grip and
            ledColors_[0] = c_gripColors[0];  // light correspondind LED
        } else {
            needNewPrompt_ = true;
            targetSequence_.clear();
        }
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
    file_ << timeWithDelta;
    for (int iEmg = 0; iEmg < Cybathlon::c_nElectrodes; iEmg++) {
        file_ << "\t" << emgFilt[iEmg];
    }
    file_ << mode << std::endl;
}

void TrainingBox::handStateMachine(uint16_t emgBiceps, uint16_t emgTriceps)
{
    // Max value for LED RGB coordinates
    const double ledMax = 80.;
    // Gains for converting EMG intensity into RGB value
    const double gainBiceps = ledMax / Cybathlon::c_emgTh[0];
    const double gainTriceps = ledMax / Cybathlon::c_emgTh[1];
    // N.B.: All durations are given in number of timesteps (ms divided by loop period)
    // Valid duration ranges for contraction and release phases
    // Min duration for contraction is already defined as a class constant
    const int contractMaxDuration = 240 / 40;
    const int releaseMinDuration = 80 / 40;
    const int releaseMaxDuration = 320 / 40;
    // Current state in state machine detecting multiple contractions
    static int currState = 0;

    // Different labels for LEDs in this mode:
    // - Grip 1 - Yellow
    // - Grip 2 - Green
    // - Grip 3 - Blue
    // - Grip 4 - Red
    // - Biceps - Green to blue: contraction gauge. Red: triple contraction
    // - Triceps - Green to blue: contraction gauge. Red: triple contraction
    double ledGreen, ledBlue; // Used to blend blue and green for contraction gauge
    int currLed;

    // Biceps is contracting
    if (emgBiceps > Cybathlon::c_emgTh[0] && emgBiceps > emgTriceps) {
        switch (currState) {
        case 0:  // Neutral state
            currState = 11;  // Start first contraction
            currStateDuration_ = 1;
            break;
        case 11: case 12: case 13: // Contraction ongoing (first, second or third)
            if (currStateDuration_ > contractMaxDuration) {  // Contraction is too long
                currState = 19;  // Go to "held contraction" state
            } else {
                currStateDuration_++;  // Increase current contraction duration
            }
            break;
        case 01: case 02:  // Release just stopped (first or second)
            if (currStateDuration_ < releaseMinDuration) {  // Release was too short
                currState = 0;  // Go back to neutral state
                currStateDuration_ = 0;
            } else {
                currStateDuration_ = 1;  // Start next contraction
                currState = (currState == 01 ? 12 : 13);
            }
            break;
        case 19:  // Held contraction
            // Mock variable-speed hand opening with a progressive change of colors (green to blue)
            ledGreen = std::min(ledMax, gainBiceps * (emgBiceps - Cybathlon::c_emgTh[0]));
            ledBlue = std::max(0., std::min(ledMax, gainBiceps * (3 * Cybathlon::c_emgTh[0] - emgBiceps)));
            // RGB components are bound between 0 and ledMax for all EMG values over activation threshold
            ledColors_[4] = LedStrip::color(ledMax, ledGreen, ledBlue, 1);
            break;
        default:
            break;
        }
    // Triceps is contracting
    } else if (emgTriceps > Cybathlon::c_emgTh[1] && emgTriceps > emgBiceps) {
        switch (currState) {
        case 0:  // Neutral state
            currState = 21;  // Start first contraction
            currStateDuration_ = 1;
            break;
        case 21: case 22: case 23:  // Contraction ongoing (first, second or third)
            if (currStateDuration_ > contractMaxDuration) {
                currState = 29;  // Go to "held contraction" state
            } else {
                currStateDuration_++;
            }
            break;
        case 04: case 05: // Release just stopped (first or second)
            if (currStateDuration_ < releaseMinDuration) {  // Release was too short
                currState = 0;  // Go back to neutral state
                currStateDuration_ = 0;
            } else {
                currStateDuration_ = 1;  // Start next contraction
                currState = (currState == 04 ? 22 : 23);
            }
            break;
        case 29:  // Held contraction
            ledGreen = std::min(ledMax, gainTriceps * (emgTriceps - Cybathlon::c_emgTh[0]));
            ledBlue = std::max(0., std::min(ledMax, gainTriceps * (3 * Cybathlon::c_emgTh[0] - emgTriceps)));
            ledColors_[5] = LedStrip::color(ledMax, ledGreen, ledBlue, 1);
        default:
            break;
        }
    // No contraction
    } else if (emgBiceps < Cybathlon::c_emgTh[0] && emgTriceps < Cybathlon::c_emgTh[1]) {
        switch (currState) {
        case 19: case 29:  // Held contraction just stopped
            // Turn off corresponding LEDs
            ledColors_[4] = LedStrip::none;
            ledColors_[5] = LedStrip::none;
            // Reset state
            currState = 0;
            currStateDuration_ = 0;
            break;
        case 11: case 21: case 12: case 22: case 13: case 23: // Contraction just stopped (first, second or third)
            if (currStateDuration_ < c_contractMinDuration) {  // Contraction was too short
                currState = 0;  // Go back to neutral state
                currStateDuration_ = 0;
            } else {
                currStateDuration_ = 1;  // Start first release
                // Transition rule: 11-12-13 => 01, 02, 03 and 21-22-23 => 04, 05, 06
                currState -= (currState > 20 ? 17 : 10);
            }
            break;
        case 01: case 04:  // First release ongoing
            if (currStateDuration_ > releaseMaxDuration) {  // Release is too long
                currState = 0;  // Go back to neutral state
                currStateDuration_ = 0;
            } else {
                currStateDuration_++;
            }
            break;
        case 02: case 05:  // Second release ongoing
            if (currStateDuration_ > releaseMaxDuration) {  // Not followed by third contraction
                robot_->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
                // Turn off LED for previous grip
                ledColors_[globalCurrentGrip_] = LedStrip::none;
                // Determine new grip and light corresponding LED
                int defaultGrip = (2 * currState - 4) / 3;  // Grip 0 for biceps (02), grip 2 for triceps (05)
                globalCurrentGrip_ = (globalCurrentGrip_ == defaultGrip ? defaultGrip + 1 : defaultGrip);
                ledColors_[globalCurrentGrip_] = c_gripColors[globalCurrentGrip_];
                // Reset state
                currState = 0;
                currStateDuration_ = 0;
            } else {
                currStateDuration_++;
            }
            break;
        case 03: case 06:  // Third release ongoing (03 biceps, 06 triceps)
            robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
            // Light corresponding LED: 4 for biceps, 5 for triceps
            currLed = (currState == 03 ? 4 : 5);
            ledColors_[currLed] = LedStrip::green;
            robot_->user_feedback.leds->set(ledColors_);
            std::this_thread::sleep_for(std::chrono::milliseconds(800));
            ledColors_[currLed] = LedStrip::none;
            // Reset state
            currState = 0;
            currStateDuration_ = 0;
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
    static int targetMuscleSite = -1;      // Which muscle site the user is prompted to contract
    static int contractedMuscleSite = -1;  // Which site is actually contracted

    // Reset LED strip
    std::fill(ledColors_.begin(), ledColors_.end(), LedStrip::none);

    if (needNewPrompt_) {
        // Select at random a target different from previous target
        int newTarget = getRandTarget_(randNumGen_);
        while (newTarget == targetMuscleSite) {
            newTarget = getRandTarget_(randNumGen_);
        }
        targetMuscleSite = newTarget;
        // Light corresponding LED
        ledColors_[targetMuscleSite] = LedStrip::purple;
        robot_->user_feedback.leds->set(ledColors_);
        // Reset state
        needNewPrompt_ = false;
        currStateDuration_ = 0;
        contractedMuscleSite = -1;

        // Play audio instruction indicating target muscle site
        std::string audioCmd = ("aplay -q sounds/" +
                                c_instructionAudioFiles[targetMuscleSite] +
                                ".wav");
        system(audioCmd.c_str());
    } else {
        contractedMuscleSite = detectContractedSite();
        // Correct site
        if (contractedMuscleSite == targetMuscleSite) {
            currStateDuration_++;
            if (currStateDuration_ < c_contractMinDuration) {
                ledColors_[contractedMuscleSite] = LedStrip::green;
            } else {  // Contraction was held for enough time
                ledColors_[contractedMuscleSite] = LedStrip::blue;
                robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
                 std::this_thread::sleep_for(std::chrono::milliseconds(800));
                ledColors_[targetMuscleSite] = LedStrip::none;
                // Move on to new prompt
                needNewPrompt_ = true;
                currStateDuration_ = 0;
            }
        } else {  // Incorrect site
            currStateDuration_ = 0;
            ledColors_[targetMuscleSite] = LedStrip::red;
            if (contractedMuscleSite > -1)
                ledColors_[contractedMuscleSite] = LedStrip::yellow;
        }
    }
}

void TrainingBox::promptRandomSequence()
{
    const int waitDuration = 1000 / 40;
    static bool wait = false;
    // Length of current prompt sequence, will get longer as user succeeds
    static int promptLength = 1;
    // Index of prompt item to show or contract
    static int currPromptItem = 0;
    // Which muscle site is actually contracted
    static int contractedMuscleSite = -1;

    if (wait) {  // Waiting state for LEDs to stay on for a while
        currStateDuration_++;
        if (currStateDuration_ == waitDuration) {  // End of waiting period
            wait = false;
            currStateDuration_ = 0;
            // Reset LED strip before moving on
            std::fill(ledColors_.begin(), ledColors_.end(), LedStrip::none);
        }
    } else {
        if (needNewPrompt_) {  // Renew prompt sequence
            if (targetSequence_.size() == 0) {  // First, generate prompt items
                for (int i = 0; i < promptLength; i++) {
                    int nextPrompt = getRandTarget_(randNumGen_);
                    if (i > 0) {
                        while (nextPrompt == targetSequence_[i - 1]) {
                            nextPrompt = getRandTarget_(randNumGen_);
                        }
                    }
                    targetSequence_.push_back(nextPrompt);
                }
                currPromptItem = 0;
                wait = true;
            } else {  // Then, show new sequence with LEDs and sounds
                int currLed = targetSequence_[currPromptItem];
                ledColors_[currLed] = LedStrip::purple;
                robot_->user_feedback.buzzer->makeNoise(Buzzer::STANDARD_BUZZ, 1000 + currLed * 150);
                currPromptItem++;
                wait = true;
                if (currPromptItem == promptLength) {
                    currPromptItem = 0;
                    needNewPrompt_ = false;
                }
            }
        } else {  // User tries to reproduce sequence of contractions
            // Reset LED strip
            std::fill(ledColors_.begin(), ledColors_.end(), LedStrip::none);
            contractedMuscleSite = detectContractedSite();
            // Correct site
            if (contractedMuscleSite == targetSequence_[currPromptItem]) {
                currStateDuration_++;
                if (currStateDuration_ < c_contractMinDuration) {
                    ledColors_[contractedMuscleSite] = LedStrip::green;
                } else {  // Contraction was held for enough time
                    ledColors_[contractedMuscleSite] = LedStrip::blue;
                    currPromptItem++;  // Move on to next sequence item
                    currStateDuration_ = 0;
                    wait = true;
                    if (currPromptItem < promptLength) {
                        robot_->user_feedback.buzzer->makeNoise(Buzzer::STANDARD_BUZZ, 1000 + contractedMuscleSite * 150);
                    } else {  // Reached end of sequence
                        robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
                        promptLength++;  // Move on to longer prompt sequence
                        needNewPrompt_ = true;
                        targetSequence_.clear();
                        currPromptItem = 0;
                    }
                }
            } else {  // Incorrect site
                currStateDuration_ = 0;
                ledColors_[targetSequence_[currPromptItem]] = LedStrip::red;
                if (contractedMuscleSite > -1) {
                    ledColors_[contractedMuscleSite] = LedStrip::yellow;
                    // Reset current attempt to reproduce sequence
                    robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ, 600);
                    wait = true;
                    currPromptItem = 0;
                }
            }
        }
    }
}

int TrainingBox::detectContractedSite()
{
    // Default value -1 means no *individual* contracted site
    // A non-default value is returned only when a single site's contraction is
    // dominant, as defined below by the thresholds and intensity comparisons
    int ret = -1;

    if (emgValues_[2] > Cybathlon::c_emgTh[2] &&  // EMG2 activation
               emgValues_[3] < emgValues_[2] + 500 &&
               emgValues_[4] < emgValues_[2] &&
               emgValues_[5] < emgValues_[2] + 500 ) {
        ret = 5; // Elbow flexion
    } else if (emgValues_[4] > Cybathlon::c_emgTh[4] &&  // EMG4 activation
               emgValues_[2] < emgValues_[4] &&
               emgValues_[3] < emgValues_[4] - 500 &&
               emgValues_[5] < emgValues_[4]) {
        ret = 4; // Elbow extension
    } else if (emgValues_[5] > Cybathlon::c_emgTh[5] &&  // EMG5 activation
               emgValues_[2] < emgValues_[5] &&
               emgValues_[3] < emgValues_[5] + 500 &&
               emgValues_[4] < emgValues_[5]) {
        ret = 2;  // Wrist pronation
    } else if (emgValues_[3] > Cybathlon::c_emgTh[3] &&  // EMG3 activation
               emgValues_[2] < emgValues_[3] &&
               emgValues_[4] < emgValues_[3] &&
               emgValues_[5] < emgValues_[3] - 500) {
        ret = 3;  // Wrist supination
    } else if (emgValues_[0] > Cybathlon::c_emgTh[0] &&  // EMG0 activation
               emgValues_[0] > emgValues_[1]) {
        ret = 0;  // Hand closing
    } else if (emgValues_[1] > Cybathlon::c_emgTh[1] &&  // EMG1 activation
               emgValues_[1] > emgValues_[0]) {
        ret = 1;  // Hand opening
    }

    return ret;
}

void TrainingBox::readAllADC() // Optimized function to read all 8 electrodes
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
