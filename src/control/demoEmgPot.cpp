#include "demoEmgPot.h"
#include "utils/check_ptr.h"
#include <list>
#include <numeric>

DemoEmgPot::DemoEmgPot(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Demo EMG pot", 0.01)
    , robot_(robot)
    , lightBtn1_(7, GPIO::DIR_OUTPUT, GPIO::PULL_DOWN)   // Replace DIP 6
    , lightBtn2_(16, GPIO::DIR_OUTPUT, GPIO::PULL_DOWN)  // Replace DIP 8
{
    // GPIO state HIGH = jumper switch OFF = no wrist encoder = potentiometers are present
    if (!(robot_->hasNoEncoderFDS &&
          check_ptr(robot_->joints.wrist_pronation) &&
          check_ptr(robot_->joints.hand_rsl))) {
        throw std::runtime_error("DemoEmgPot is missing components");
    }

    _menu->set_code("emgpot");
    _menu->set_description("Demo EMG + pot");
    _menu->add_item(robot_->joints.wrist_pronation->menu());
    _menu->add_item(robot_->joints.hand_rsl->menu());
    _menu->add_item("handvel", "Set hand speed", [this](std::string arg) { if (arg.length() != 1) arg = "9"; handSpeed_ = std::stoi(arg); });

    // Turn off button lights
    updateBtnLights(false, false);

    wristActions_ = { [this]() { robot_->joints.wrist_pronation->forward(80); },   // Turn right (supination)
                      [this]() { robot_->joints.wrist_pronation->backward(80); },  // Turn left (pronation)
                      [this]() { robot_->joints.wrist_pronation->forward(0); } };  // Stop
    handActions_ = { [this]() { robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, handSpeed_); },  // Open
                     [this]() { robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, handSpeed_); },  // Close
                     [this]() { robot_->joints.hand_rsl->makeContraction(RSLHand::STOP); } };                      // Stop

    actionsArray_ = {wristActions_, handActions_};
}

DemoEmgPot::~DemoEmgPot()
{
    stop_and_join();
}

bool DemoEmgPot::setup()
{
    // Always start with hand as active joint
    activeJoint_ = 1;
    robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
    startTime_ = clock::now();

    return true;
}

void DemoEmgPot::cleanup()
{
    // Stop all actuators
    wristActions_[2]();
    handActions_[2]();
    activeJointState_ = SAM::Joints::STOP;
    updateBtnLights(false, false);
}

void DemoEmgPot::loop(double dt, clock::time_point time)
{
    // Short-term memory
    static std::list<int> prevStates(c_nPrevCocontract, 1);  // Store multiple previous co-contraction states
    static bool b_waitForRelease = false;  // Flag to wait for both signals to be released after co-contraction

    // Read button inputs
    int valBtn1 = robot_->btn1,  // Green button, on the right
        valBtn2 = robot_->btn2;  // Red button, on the left
    // Read analog inputs and compare EMG to thresholds
    readAdc(adcValues_);
    bool stateCh1 = valBtn1 == 0 || adcValues_[0] > adcValues_[2] * c_potGain,
         stateCh2 = valBtn2 == 0 || adcValues_[1] > adcValues_[3] * c_potGain;
    // Update button lights accordingly
    updateBtnLights(stateCh1, stateCh2);
    // Update co-contraction detection
    prevStates.pop_front();  // Remove oldest element
    prevStates.push_back(stateCh1 && stateCh2);
    // @SM Disable co-contraction toggle
    bool b_cocontractReached = false;  // (std::accumulate(prevStates.begin(), prevStates.end(), 0) >= c_nPrevCocontract);

    // New co-contraction was just registered
    if (b_cocontractReached && !b_waitForRelease){
        actionsArray_[activeJoint_][2]();       // Stop previously active joint
        activeJoint_ = 1 - activeJoint_;        // Toggle joint index
        activeJointState_ = SAM::Joints::STOP;  // New active joint should not be moving already
        // Reset short-term memory
        std::fill(prevStates.begin(), prevStates.end(), 0);
        b_waitForRelease = true;
        // Indicate co-contraction detection 
        robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    } else {
        // Both signals must be released before resuming control
        if (b_waitForRelease) {
            b_waitForRelease = stateCh1 || stateCh2;
        } else {
            // Two-way direct control
            if (stateCh1 && !stateCh2) {
                if (activeJointState_ != SAM::Joints::SUPIN_FLEX_OPEN) {
                    activeJointState_ = SAM::Joints::SUPIN_FLEX_OPEN;
                    actionsArray_[activeJoint_][0]();
                }
            } else if (stateCh2 && !stateCh1) {
                if (activeJointState_ != SAM::Joints::PRONAT_EXTEND_CLOSE) {
                    activeJointState_ = SAM::Joints::PRONAT_EXTEND_CLOSE;
                    actionsArray_[activeJoint_][1]();
                }
            } else {
                if (activeJointState_ != SAM::Joints::STOP) {
                    activeJointState_ = SAM::Joints::STOP;
                    actionsArray_[activeJoint_][2]();
                }
            }
        }
    }

    // Channel 2 on the left, channel 1 on the right
    std::cout << adcValues_[1] << "\t" << round(adcValues_[3] * c_potGain) << "\t| ";
    std::cout << adcValues_[0] << "\t" << round(adcValues_[2] * c_potGain) << "\t| ";
    std::cout << stateCh2 << "\t" << stateCh1 << std::endl;
}

void DemoEmgPot::updateBtnLights(bool light1, bool light2)
{
    lightBtn1_ = static_cast<int>(light1);
    lightBtn2_ = static_cast<int>(light2);
}

void DemoEmgPot::readAdc(uint16_t* values)
{
    /* Channel allocation
       EMG1 = A2C2
       EMG2 = A2C0
       POT1 = A1C2
       POT2 = A1C0 */
    const uint16_t config_global = ADS1015_REG_CONFIG_CQUE_NONE |     // Disable comparator (default)
                                   ADS1015_REG_CONFIG_CLAT_NONLAT |   // Non-latching (default)
                                   ADS1015_REG_CONFIG_CPOL_ACTVLOW |  // Alert/Rdy active low (default)
                                   ADS1015_REG_CONFIG_CMODE_TRAD |    // Traditional comparator (default)
                                   ADS1015_REG_CONFIG_DR_3300SPS |    // 3300 samples per second (ie 860sps for ADS1115)
                                   ADS1015_REG_CONFIG_MODE_SINGLE |   // Single-shot mode (default)
                                   robot_->sensors.adc1->getGain() |  // Set PGA/voltage range
                                   ADS1015_REG_CONFIG_OS_SINGLE;      // Set 'start single-conversion' bit

    const uint16_t config_c0 = config_global | ADS1015_REG_CONFIG_MUX_SINGLE_0; // Channel 0
    const uint16_t config_c2 = config_global | ADS1015_REG_CONFIG_MUX_SINGLE_2; // Channel 2

    robot_->sensors.adc2->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);
    robot_->sensors.adc1->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);

    while (!(robot_->sensors.adc1->readRegister(ADS1015_REG_POINTER_CONFIG) >> 15))
        ;

    values[0] = robot_->sensors.adc2->readRegister(ADS1015_REG_POINTER_CONVERT);
    values[2] = robot_->sensors.adc1->readRegister(ADS1015_REG_POINTER_CONVERT);

    robot_->sensors.adc2->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c0);
    robot_->sensors.adc1->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c0);

    while (!(robot_->sensors.adc1->readRegister(ADS1015_REG_POINTER_CONFIG) >> 15))
        ;

    values[1] = robot_->sensors.adc2->readRegister(ADS1015_REG_POINTER_CONVERT);
    values[3] = robot_->sensors.adc1->readRegister(ADS1015_REG_POINTER_CONVERT);

    for (int i = 0; i < 4; i++) {
        if (values[i] > 60000) {
            values[i] = 0;
        }
    }
}
