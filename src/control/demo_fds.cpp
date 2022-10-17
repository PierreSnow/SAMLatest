#include "demo_fds.h"
#include "ui/visual/ledstrip.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <filesystem>
#include <list>
#include <numeric>

DemoFDS::DemoFDS(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Demo FDS", 0.01)
    , robot_(robot)
    , lambdaW_(5)
    , thresholdW_(4. * M_PI / 180.)
    , pinRight_(19, GPIO::DIR_INPUT,GPIO::PULL_UP)
    , pinLeft_(6, GPIO::DIR_INPUT,GPIO::PULL_UP)
    , pinToggle_(26, GPIO::DIR_INPUT,GPIO::PULL_UP)
{
    if (!check_ptr(robot_->joints.wrist_pronation, robot_->joints.hand_rsl, robot_->sensors.yellow_imu)) {
        throw std::runtime_error("Compensation IMU Control is missing components");
    }

    _menu->set_description("DemoFDS");
    _menu->set_code("demofds");
    _menu->add_item("tare", "Tare IMU", [this](std::string) { this->tareImu(); });

    _menu->add_item(robot_->joints.wrist_pronation->menu());
    _menu->add_item(robot_->joints.hand->menu());
}

DemoFDS::~DemoFDS()
{
    robot_->joints.wrist_pronation->forward(0);
    stop_and_join();
}

void DemoFDS::tareImu()
{
    robot_->sensors.yellow_imu->send_command_algorithm_init_then_tare();

    debug() << "Wait for IMU to set...";

    std::this_thread::sleep_for(std::chrono::seconds(3));
    robot_->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
}

void DemoFDS::displayPin()
{
    int rightValue = pinRight_;
    int leftValue = pinLeft_;
    int toggleValue = pinToggle_;
    debug() << "PinRight: " << rightValue;
    debug() << "PinLeft: " << leftValue;
    debug() << "PinToggle: " << toggleValue;
    debug() << "Mode: " << (b_isImuMode_ ? "IMU" : "Push-buttons");
}

void DemoFDS::resetBeforeToggle()
{
    wristActions_[2]();  // Stop both actuators for safety
    handActions_[2]();
    cnt_ = 0;  // Reset reference frame initialization counter
    // Indicate toggle detection 
    robot_->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    startTime_ = clock::now();  // Reset timer
}

void DemoFDS::driveJoint(bool rightPbEdge, bool leftPbEdge, bool justReleased, std::vector<std::function<void(void)>> jointActions)
{
    if (rightPbEdge) {
        jointActions[0]();
        std::cout << "Right" << std::endl;
    } else if (leftPbEdge) {
        jointActions[1]();
        std::cout << "Left" << std::endl;
    } else if (justReleased) {
        jointActions[2]();
        std::cout << "Stop" << std::endl;
    }
}

bool DemoFDS::setup()
{
    robot_->joints.wrist_pronation->set_encoder_position(0);
    cnt_ = 0;
    b_isImuMode_ = false;     // Always start in push-button mode
    b_isWristActive_ = true;  // Always start with wrist as active joint

    auto robot = robot_;
    wristActions_ = { [robot]() { robot->joints.wrist_pronation->forward(80); },   // Turn right
                      [robot]() { robot->joints.wrist_pronation->backward(80); },  // Turn left
                      [robot]() { robot->joints.wrist_pronation->forward(0); } };  // Stop
    handActions_ = { [robot]() { robot->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, 5); },  // Open @SM check EMG-action correspondence
                     [robot]() { robot->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, 5); },   // Close
                     [robot]() { robot->joints.hand_rsl->makeContraction(RSLHand::STOP); } };  // Stop

    startTime_ = clock::now();

    return true;
}

void DemoFDS::loop(double dt, clock::time_point time)
{
    static LedStrip::color imuModeColor = LedStrip::green;
    static LedStrip::color pbModeColor = LedStrip::blue;

    if (cnt_ % 50 == 0) {  // Periodically output elapsed time in ms
        double timeWithDelta = (time - startTime_).count() / 1000000.;
        std::cout << timeWithDelta << std::endl;
    }

    // Read pin to check later if mode is toggled
    static int prevToggleValue = 0;
    int toggleValue = pinToggle_;
    // Check which mode is running
    if (b_isImuMode_ == false) {
        // Check for falling edge to detect if mode is toggled
        if ((toggleValue == 0) && (prevToggleValue == 1)) {
            b_isImuMode_ = true;
            robot_->user_feedback.leds->set(imuModeColor, 11);
            resetBeforeToggle();
            robot_->joints.wrist_pronation->set_encoder_position(0);

            actionLoopImu();
        } else {
            actionLoopPb();
        }
    } else {
        if ((toggleValue == 0) && (prevToggleValue == 1)) {
            b_isImuMode_ = false;
            b_isWristActive_ = false;
            robot_->user_feedback.leds->set(pbModeColor, 11);
            resetBeforeToggle();

            actionLoopPb();
        } else {
            actionLoopImu();
        }
    }
    prevToggleValue = toggleValue;  // Update short-term memory
    ++cnt_;
}

void DemoFDS::actionLoopImu()
{
    // Duration of initialization phase: how many timesteps to use to compute IMU reference frame
    int initCnt_ = 10;

    // Read and reformat current IMU orientation
    double qFA[4];
    Eigen::Quaterniond qFARecord;
    robot_->sensors.yellow_imu->get_quat(qFA);
    qFARecord.w() = qFA[0];
    qFARecord.x() = qFA[1];
    qFARecord.y() = qFA[2];
    qFARecord.z() = qFA[3];

    if (cnt_ == 0) {  // Initialization phase has just begun
        lawImu_.initialization();
    } else if (cnt_ <= initCnt_) {  // Store current orientation
        lawImu_.initialPositions(qFARecord, cnt_, initCnt_);
        // Reference frame will be computed as average of stored orientations
    } else {
        // Compute angular velocity to compensate measured IMU orientation offset
        lawImu_.rotationMatrices(qFARecord);
        lawImu_.controlLawWrist(lambdaW_, thresholdW_);
        double wristVel = lawImu_.returnWristVel_deg();

        if (wristVel == 0) {
            robot_->joints.wrist_pronation->forward(0);
        } else if (wristVel > 0) {
            robot_->joints.wrist_pronation->forward(wristVel);
        } else {
            robot_->joints.wrist_pronation->backward(- wristVel);
        }
    }
}

void DemoFDS::actionLoopPb()
{
    // Short-term memory
    static int prevRightPbValue = 1, prevLeftPbValue = 1;  // HIGH state when button not pressed
    static std::list<int> prevConsecCopress(c_nPrevCopress);  // List for storing multiple previous copress states
    static bool b_waitForRelease = false;  // Whether to wait for buttons to be released after copress
    // Possible actions for currently active joint
    static std::vector<std::function<void(void)>> actions = wristActions_;

    // Read pin states
    int rightPbValue = pinRight_;
    int leftPbValue = pinLeft_;
    // Detect falling and rising edges
    bool b_rightPbEdge = (rightPbValue == 0 && prevRightPbValue == 1);  
    bool b_leftPbEdge = (leftPbValue == 0 && prevLeftPbValue == 1);
    bool b_justReleased = rightPbValue == 1 && leftPbValue == 1 && (prevRightPbValue == 0 || prevLeftPbValue == 0);

    // Update copress detection
    prevConsecCopress.pop_front();  // Remove oldest element
    prevConsecCopress.push_back((1 - rightPbValue) * (1 - leftPbValue));
    bool b_isCopress = (std::accumulate(prevConsecCopress.begin(), prevConsecCopress.end(), 0) >= c_nPrevCopress);

    if (b_isCopress and !b_waitForRelease){
        actions[2]();  // Stop active joint
        // Toggle active joint and update corresponding actions
        b_isWristActive_ = !b_isWristActive_;
        actions = (b_isWristActive_ ? wristActions_ : wristActions_);
        // Reset short-term memory
        std::fill(prevConsecCopress.begin(), prevConsecCopress.end(), 0);
        b_waitForRelease = true;
        // Indicate copress detection 
        robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    } else {
        if (b_waitForRelease) {
            b_waitForRelease = (rightPbValue * leftPbValue != 1);  // Both pins at HIGH means both buttons released
        } else {
            driveJoint(b_rightPbEdge, b_leftPbEdge, b_justReleased, actions);
        }
    }

    // Update short-term memory
    prevRightPbValue = rightPbValue; prevLeftPbValue = leftPbValue;
}

void DemoFDS::cleanup()
{
    wristActions_[2]();  // Stop both actuators for safety
    handActions_[2]();
}
