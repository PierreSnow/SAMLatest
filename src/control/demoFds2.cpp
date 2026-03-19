#include "demoFds2.h"
#include "utils/check_ptr.h"
#include <list>
#include <numeric>

DemoFDS2::DemoFDS2(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Demo FDS2", c_period / 1000.)
    , robot_(robot)
{
    // This variant of DemoFDS is only available on FdS prototype with encoder and 12V rotator
    // GPIO state LOW = jumper switch ON = wrist encoder
    if (!(check_ptr(robot_->joints.hand_taska) &&
          check_ptr(robot_->joints.wrist_pronation) &&
          robot_->joints.wrist_pronation->address() == 0x80 &&
          !robot_->hasNoEncoderFDS)) {
        throw std::runtime_error("Demo Fds2 is missing components");
    }

    _menu->set_code("demofds2");
    _menu->set_description("Demo 2 Fête de la Science");
    _menu->add_item(robot_->joints.hand_taska->menu());
    _menu->add_item("handvel", "Set hand speed", [this](std::string arg) { if (arg.length() != 1) arg = "6"; handSpeed_ = std::stoi(arg); });

    wristActions_ = { [this]() { robot_->joints.wrist_pronation->forward(127); },   // Turn right (supination)
                      [this]() { robot_->joints.wrist_pronation->backward(127); },  // Turn left (pronation)
                      [this]() { robot_->joints.wrist_pronation->forward(0); } };   // Stop
    handActions_ = { [this]() { robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 2, handSpeed_); },  // Close
                     [this]() { robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 1, handSpeed_); },  // Open
                     [this]() { robot_->joints.hand_taska->makeContraction(TaskaHand::STOP); } };                      // Stop
    actionsArray_ = { wristActions_, handActions_ };
}

DemoFDS2::~DemoFDS2()
{
    stop_and_join();
}

bool DemoFDS2::setup()
{
    // Start with hand as active joint
    activeJoint_ = 1;
    robot_->user_feedback.leds->setBracelet(c_activeJointColors[1]);

    startTime_ = clock::now();
    robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);

    return true;
}

void DemoFDS2::cleanup()
{
    // Stop all actuators
    wristActions_[2]();
    handActions_[2]();
    robot_->user_feedback.leds->setBracelet(LedStrip::white);
}

void DemoFDS2::loop(double dt, clock::time_point time)
{
    // Short-term memory
    static std::list<int> prevConsecCopress(c_nPrevCopress);  // Store multiple previous copress states
    static bool b_waitForRelease = false;  // Signal to wait for both buttons to be released after copress

    // Read pin states and detect rising edge
    int rightPbValue = robot_->btn1, leftPbValue = robot_->btn2;
    // Update copress detection
    bool b_isCopress = (1 - rightPbValue) && (1 - leftPbValue);
    prevConsecCopress.pop_front();  // Remove oldest element
    prevConsecCopress.push_back(b_isCopress);
    bool b_copressCountReached = (std::accumulate(prevConsecCopress.begin(), prevConsecCopress.end(), 0) >= c_nPrevCopress);

    if (b_copressCountReached && !b_waitForRelease){  // Toggle active joint
        actionsArray_[activeJoint_][2]();  // Stop previously active joint
        activeJoint_ = 1 - activeJoint_;   // Change to next active joint
        robot_->user_feedback.leds->setBracelet(c_activeJointColors[activeJoint_]);
        // Reset short-term memory
        std::fill(prevConsecCopress.begin(), prevConsecCopress.end(), 0);
        b_waitForRelease = true;
        // Indicate copress detection 
        robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    } else {
        if (b_waitForRelease) {
            b_waitForRelease = (rightPbValue * leftPbValue != 1);  // Both pins at HIGH means both buttons released
        } else {
            if (b_isCopress) {  // Do not put joint in motion if both buttons are pressed
                actionsArray_[activeJoint_][2]();
            } else {
                driveJoint(rightPbValue, leftPbValue, actionsArray_[activeJoint_]);
            }
        }
    }
}

void DemoFDS2::driveJoint(int rightValue, int leftValue, std::array<std::function<void(void)>, 3> jointActions)
{
    // Short-term memory
    static int prevRightValue = 1, prevLeftValue = 1;  // HIGH state when button not pressed (default)

    // Detect falling and rising edges
    bool b_rightPbEdge = (rightValue == 0 && prevRightValue == 1);
    bool b_leftPbEdge = (leftValue == 0 && prevLeftValue == 1);
    bool b_justReleased = (rightValue == 1 && leftValue == 1 && (prevRightValue == 0 || prevLeftValue == 0));

    if (b_rightPbEdge) {
        jointActions[0]();
        std::cout << "Right" << std::endl;
    } else if (b_leftPbEdge) {
        jointActions[1]();
        std::cout << "Left" << std::endl;
    } else if (b_justReleased) {
        jointActions[2]();
        std::cout << "Release" << std::endl;
    }

    // Update short-term memory
    prevRightValue = rightValue, prevLeftValue = leftValue;
}
