#include "demoFds2.h"
#include "utils/check_ptr.h"
#include <list>
#include <numeric>

DemoFDS2::DemoFDS2(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Demo FDS2", 0.01)
    , robot_(robot)
{
    if (!check_ptr(robot_->joints.hand_taska)) {
        throw std::runtime_error("Demo Fds2 is missing components");
    }

    _menu->set_code("demofds2");
    _menu->set_description("Demo 2 Fête de la Science");
    _menu->add_item(robot_->joints.hand_taska->menu());
    _menu->add_item("handvel", "Set hand speed", [this](std::string arg) { if (arg.length() != 1) arg = "4"; handSpeed_ = std::stoi(arg); });

    handActions_ = { [this]() { robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 2, handSpeed_); },  // Open
                     [this]() { robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 1, handSpeed_); },  // Close
                     [this]() { robot_->joints.hand_taska->makeContraction(TaskaHand::STOP); } };                      // Stop
}

DemoFDS2::~DemoFDS2()
{
    stop_and_join();
}

bool DemoFDS2::setup()
{
    // Start in mode A
    b_isModeA_ = true;
    robot_->user_feedback.leds->setBracelet(c_colorModeA);
    robot_->joints.hand_taska->setGripPattern(c_gripModeA);

    cnt_ = 0;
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
    static std::list<int> prevConsecCopress(c_nPrevCopress);  // Store multiple previous copress states
    static bool b_waitForRelease = false;  // Signal to wait for both buttons to be released after copress

    // Read pin states and detect rising edge
    int leftPbValue = robot_->btn1, rightPbValue = robot_->btn2;
    // Update copress detection
    bool b_isCopress = (1 - rightPbValue) && (1 - leftPbValue);
    prevConsecCopress.pop_front();  // Remove oldest element
    prevConsecCopress.push_back(b_isCopress);
    bool b_copressCountReached = (std::accumulate(prevConsecCopress.begin(), prevConsecCopress.end(), 0) >= c_nPrevCopress);

    if (b_copressCountReached && !b_waitForRelease){  // Toggle mode
        b_isModeA_ = !b_isModeA_;
        // Stop previously active joint
        handActions_[2]();
        // Indicate copress detection 
        robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
        // Change LED color
        robot_->user_feedback.leds->setBracelet((b_isModeA_ ? c_colorModeA : c_colorModeB));
        // Change hand posture
        robot_->joints.hand_taska->setGripPattern(b_isModeA_ ? c_gripModeA : c_gripModeB);
        // Wait for posture change to finish
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        // Reset short-term memory
        std::fill(prevConsecCopress.begin(), prevConsecCopress.end(), 0);
        b_waitForRelease = true;
    } else {
        if (b_waitForRelease) {
            b_waitForRelease = (rightPbValue * leftPbValue != 1);  // Both pins at HIGH means both buttons released
        } else {
            if (b_isCopress) {  // Do not put joint in motion if both buttons are pressed
                handActions_[2]();
            } else {
                driveJoint(rightPbValue, leftPbValue);
            }
        }
    }

    if (cnt_ % 50 == 0) {
        double timeDelta = (time - startTime_).count() / 1000000.;
        printf("%.1f\n", timeDelta);
    }

    cnt_++;
}

void DemoFDS2::driveJoint(int rightValue, int leftValue)
{
    // Short-term memory
    static int prevRightValue = 1, prevLeftValue = 1;  // HIGH state when button not pressed (default)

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
