#include "demoEmgPot.h"
#include "utils/check_ptr.h"
#include <list>
#include <numeric>

DemoEmgPot::DemoEmgPot(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Demo EMG + pot", 0.01)
    , robot_(robot)
{
    if (!(check_ptr(robot_->joints.wrist_pronation) &&
          check_ptr(robot_->joints.hand_rsl))) {
        throw std::runtime_error("DemoEmgPot is missing components");
    }

    _menu->set_code("emgpot");
    _menu->set_description("Demo EMG + pot");
    _menu->add_item(robot_->joints.wrist_pronation->menu());
    _menu->add_item(robot_->joints.hand_rsl->menu());
    _menu->add_item("handvel", "Set hand speed", [this](std::string arg) { if (arg.length() != 1) arg = "4"; handSpeed_ = std::stoi(arg); });

    wristActions_ = { [this]() { robot_->joints.wrist_pronation->backward(80); },  // Turn right (supination)
                      [this]() { robot_->joints.wrist_pronation->forward(80); },   // Turn left (pronation)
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
    robot_->joints.wrist_pronation->set_calibrated(true);

    // Always start with wrist as active joint
    activeJoint_ = 0;
    startTime_ = clock::now();

    return true;
}

void DemoEmgPot::cleanup()
{
    // Stop all actuators
    wristActions_[2]();
    handActions_[2]();
    activeJointState_ = STOP;
}

void DemoEmgPot::loop(double dt, clock::time_point time)
{
    // Short-term memory
    static std::list<int> prevConsecStates(c_nPrevCocontract);  // Store multiple previous co-contraction states
    static bool b_waitForRelease = false;  // Flag to wait for both signals to be released after co-contraction

    // Read analog inputs and compare EMG to thresholds
    // @SM TODO
    bool stateCh1 = true,
         stateCh2 = false;
    // Update co-contraction detection
    prevConsecStates.pop_front();  // Remove oldest element
    prevConsecStates.push_back(stateCh1 && stateCh2);
    bool b_cocontractReached = (std::accumulate(prevConsecStates.begin(), prevConsecStates.end(), 0) >= c_nPrevCocontract);

    if (b_cocontractReached && !b_waitForRelease){  // Toggle active joint
        actionsArray_[activeJoint_][2]();  // Stop previously active joint
        activeJoint_ = 1 - activeJoint_;   // Change to next active joint
        activeJointState_ = STOP;          // New active joint should not be moving already
        // Reset short-term memory
        std::fill(prevConsecStates.begin(), prevConsecStates.end(), 0);
        b_waitForRelease = true;
        // Indicate co-contraction detection 
        robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    } else {
        if (b_waitForRelease) {
            // Both EMG channels must fall under thresholds before resuming control
            b_waitForRelease = stateCh1 || stateCh2;
        } else {
            if (stateCh1 && !stateCh2) {
                if (activeJointState_ != SUPIN_OR_OPEN) {
                    activeJointState_ = SUPIN_OR_OPEN;
                    actionsArray_[activeJoint_][0]();
                }
            } else if (stateCh2 && !stateCh1) {
                if (activeJointState_ != PRONAT_OR_CLOSE) {
                    activeJointState_ = PRONAT_OR_CLOSE;
                    actionsArray_[activeJoint_][1]();
                }
            } else {
                if (activeJointState_ != STOP) {
                    activeJointState_ = STOP;
                    actionsArray_[activeJoint_][2]();
                }
            }
        }
    }
}

void DemoEmgPot::readAdc(uint16_t* values)
{
    const uint16_t config_global = ADS1015_REG_CONFIG_CQUE_NONE |     // Disable comparator (default)
                                   ADS1015_REG_CONFIG_CLAT_NONLAT |   // Non-latching (default)
                                   ADS1015_REG_CONFIG_CPOL_ACTVLOW |  // Alert/Rdy active low (default)
                                   ADS1015_REG_CONFIG_CMODE_TRAD |    // Traditional comparator (default)
                                   ADS1015_REG_CONFIG_DR_3300SPS |    // 3300 samples per second (ie 860sps for ADS1115)
                                   ADS1015_REG_CONFIG_MODE_SINGLE |   // Single-shot mode (default)
                                   robot_->sensors.adc0->getGain() |  // Set PGA/voltage range
                                   ADS1015_REG_CONFIG_OS_SINGLE;      // Set 'start single-conversion' bit

    const uint16_t config_c0 = config_global | ADS1015_REG_CONFIG_MUX_SINGLE_0; // Channel 0
    const uint16_t config_c2 = config_global | ADS1015_REG_CONFIG_MUX_SINGLE_2; // Channel 2

    robot_->sensors.adc0->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);  // @SM check channels
    robot_->sensors.adc1->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);
    robot_->sensors.adc2->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);
    robot_->sensors.adc3->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);

    while (!(robot_->sensors.adc0->readRegister(ADS1015_REG_POINTER_CONFIG) >> 15))
        ;

    values[0] = robot_->sensors.adc0->readRegister(ADS1015_REG_POINTER_CONVERT);
    values[1] = robot_->sensors.adc1->readRegister(ADS1015_REG_POINTER_CONVERT);
    values[2] = robot_->sensors.adc2->readRegister(ADS1015_REG_POINTER_CONVERT);
    values[3] = robot_->sensors.adc3->readRegister(ADS1015_REG_POINTER_CONVERT);

    for (int i = 0; i < 4; i++) {
        if (values[i] > 60000) {
            values[i] = 0;
        }
    }
}
