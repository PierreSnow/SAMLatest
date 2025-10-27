#include "demoFds2.h"
#include "utils/check_ptr.h"
#include <list>
#include <numeric>

DemoFDS2::DemoFDS2(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Demo FDS2", 0.01)
    , robot_(robot)
{
    // This variant of DemoFDS is only available on FdS prototype with encoder and 12V rotator
    // GPIO state LOW = jumper switch ON = wrist encoder
    if (!(check_ptr(robot_->joints.wrist_pronation) &&
          robot_->joints.wrist_pronation->address() == 0x80 &&
          !robot_->hasNoEncoderFDS)) {
        throw std::runtime_error("Demo Fds2 is missing components");
    }

    // 02/09/25 Quick fix after DAC1 was replaced with DAC0 on this prototype's shield
    robot_->joints.hand_rsl->useDac0();
    std::cout << "DAC - Changed RSL input to DAC0" << std::endl;

    _menu->set_code("demofds2");
    _menu->set_description("Demo 2 Fête de la Science");
    _menu->add_item(robot_->joints.hand_rsl->menu());
    _menu->add_item("handvel", "Set hand speed", [this](std::string arg) { if (arg.length() != 1) arg = "6"; handSpeed_ = std::stoi(arg); });

    handActions_ = { [this]() { robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, handSpeed_); },  // Close
                     [this]() { robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, handSpeed_); },  // Open
                     [this]() { robot_->joints.hand_rsl->makeContraction(RSLHand::STOP); } };                      // Stop
}

DemoFDS2::~DemoFDS2()
{
    stop_and_join();
}

bool DemoFDS2::setup()
{
    robot_->user_feedback.leds->setBracelet(LedStrip::green);

    startTime_ = clock::now();

    return true;
}

void DemoFDS2::cleanup()
{
    // Stop hand
    handActions_[2]();
    robot_->user_feedback.leds->setBracelet(LedStrip::white);
}

void DemoFDS2::loop(double dt, clock::time_point time)
{
    // Short-term memory
    static int prevRightValue = 1, prevLeftValue = 1;  // HIGH state when button not pressed (default)

    // Read pin states and detect rising edge
    int leftValue = robot_->btn1, rightValue = robot_->btn2;
    // Detect falling and rising edges
    bool b_rightPbEdge = (rightValue == 0 && prevRightValue == 1);
    bool b_leftPbEdge = (leftValue == 0 && prevLeftValue == 1);
    bool b_justReleased = (rightValue == 1 && leftValue == 1 && (prevRightValue == 0 || prevLeftValue == 0));

    if (b_rightPbEdge) {
        handActions_[0]();
        std::cout << "Right" << std::endl;
    } else if (b_leftPbEdge) {
        handActions_[1]();
        std::cout << "Left" << std::endl;
    } else if (b_justReleased) {
        handActions_[2]();
        std::cout << "Release" << std::endl;
    }

    // Update short-term memory
    prevRightValue = rightValue, prevLeftValue = leftValue;
}
