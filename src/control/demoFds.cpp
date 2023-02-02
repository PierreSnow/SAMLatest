#include "demoFds.h"
#include "ui/visual/ledstrip.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <filesystem>
#include <list>
#include <numeric>

LedStrip::color DemoFDS::s_imuModeColor = LedStrip::red, DemoFDS::s_pbModeColor = LedStrip::green;

DemoFDS::DemoFDS(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Demo FDS", 0.01)
    , robot_(robot)
    , lambdaLawImu_(2.)
    , threshLawImu_(6. * M_PI / 180.)
    , pinRight_(19, GPIO::DIR_INPUT, GPIO::PULL_UP)  // Replace btn1,
    , pinLeft_(6, GPIO::DIR_INPUT, GPIO::PULL_UP)    // btn2 and
    , pinMode_(26, GPIO::DIR_INPUT, GPIO::PULL_UP)   // btn3
{
    bool jointsCheck = check_ptr(robot_->joints.wrist_pronation, robot_->joints.hand_rsl);
    bool imuCheck = check_ptr(robot_->sensors.yellow_imu);
    if (!imuCheck) {
        imuDevice_ = std::make_unique<BNO055>("/dev/i2c-1", 0x61);  // @SM change address
        imuCheck = false;  // @SM Check that connection is correctly running
    } else {
        imuDevice_ = nullptr;
    }

    if (!(jointsCheck && imuCheck)) {
        throw std::runtime_error("Demo FdS is missing components");
    }

    _menu->set_code("demofds");
    _menu->set_description("Demo Fête de la Science");
    _menu->add_item("tare", "Tare IMU", [this](std::string) { this->tareImu(); });
    _menu->add_item(robot_->joints.wrist_pronation->menu());
    _menu->add_item(robot_->joints.hand_rsl->menu());
    if (robot_->joints.wrist_flexion) {
        _menu->add_item(robot_->joints.wrist_flexion->menu());
    }

    lawImu_.setParams(lambdaLawImu_, threshLawImu_);

    wristActions_ = { [robot]() { robot->joints.wrist_pronation->set_velocity_safe(60); },   // Turn right (supination)
                      [robot]() { robot->joints.wrist_pronation->set_velocity_safe(-60); },  // Turn left (pronation)
                      [robot]() { robot->joints.wrist_pronation->set_velocity_safe(0); } };  // Stop
    handActions_ = { [robot]() { robot->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, 4); },  // Open
                     [robot]() { robot->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, 4); },  // Close
                     [robot]() { robot->joints.hand_rsl->makeContraction(RSLHand::STOP); } };             // Stop
    actionsArray_ = {wristActions_, handActions_, nullptr};

    if (robot_->joints.wrist_flexion) {
        flexorActions_ = {[robot]() { robot->joints.wrist_flexion->set_velocity_safe(25); },   // Turn right (extension)
                          [robot]() { robot->joints.wrist_flexion->set_velocity_safe(-25); },  // Turn left (flexion)
                          [robot]() { robot->joints.wrist_flexion->set_velocity_safe(0); } };  // Stop
        actionsArray_[2] = flexorActions_;
        nJoints_ = 3;
    } else {
        nJoints_ = 2;
    }
}

DemoFDS::~DemoFDS()
{
    stop_and_join();
}

bool DemoFDS::setup()
{
    // robot_->joints.wrist_pronation->calibrate();  // @SM skip pronation calibration to avoid pulling on cables
    robot_->joints.wrist_pronation->set_encoder_position(0);
    robot_->joints.wrist_pronation->set_calibrated(true);
    if (robot_->joints.wrist_flexion) {
        robot_->joints.wrist_flexion->calibrate();
    }

    // Determine which mode will be active when loop starts
    int modeValue = pinMode_;
    b_isImuMode_ = (modeValue == 1);
    // Light LED strip accordingly
    robot_->user_feedback.leds->set(b_isImuMode_ ? s_imuModeColor : s_pbModeColor, 11);
    // Always start with wrist as active joint
    activeJoint_ = 0;

    cnt_ = 0;
    startTime_ = clock::now();

    return true;
}

void DemoFDS::cleanup()
{
    // Stop all actuators
    wristActions_[2]();
    handActions_[2]();
    if (robot_->joints.wrist_flexion) {
        flexorActions_[2]();
    }
    robot_->user_feedback.leds->set(LedStrip::white, 11);
}

void DemoFDS::loop(double dt, clock::time_point time)
{
    static int prevModeValue = b_isImuMode_;

    /*if (cnt_ % 50 == 0) {  // Periodically output elapsed time in ms
        double timeWithDelta = (time - startTime_).count() / 1000000.;
        std::cout << timeWithDelta << std::endl;
    }*/

    // Read pin value to check if mode has been toggled
    int modeValue = pinMode_;
    b_isImuMode_ = (modeValue == 1);
    if (modeValue != prevModeValue) {
        resetBeforeToggle();
        if (b_isImuMode_) {
            robot_->user_feedback.leds->set(s_imuModeColor, 11);
            robot_->joints.wrist_pronation->set_encoder_position(0);
        } else {
            robot_->user_feedback.leds->set(s_pbModeColor, 11);
        }
    }
    prevModeValue = modeValue;  // Update short-term memory

    if (b_isImuMode_) {
        actionLoopImu();
    } else {
        actionLoopPb();
    }

    cnt_++;
}

void DemoFDS::driveJoint(int rightValue, int leftValue, std::array<std::function<void(void)>, 3> jointActions)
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
        std::cout << "Stop" << std::endl;
    }

    // Update short-term memory
    prevRightValue = rightValue, prevLeftValue = leftValue;
}

void DemoFDS::actionLoopPb()
{
    // Short-term memory
    static std::list<int> prevConsecCopress(c_nPrevCopress);  // Store multiple previous copress states
    static bool b_waitForRelease = false;  // Signal to wait for both buttons to be released after copress
    // Possible actions for currently active joint
    static std::array<std::function<void(void)>, 3> actions = wristActions_;

    // Read pin states and detect rising edge
    int rightPbValue = pinRight_, leftPbValue = pinLeft_;
    // Update copress detection
    prevConsecCopress.pop_front();  // Remove oldest element
    prevConsecCopress.push_back((1 - rightPbValue) * (1 - leftPbValue));
    bool b_isCopress = (std::accumulate(prevConsecCopress.begin(), prevConsecCopress.end(), 0) >= c_nPrevCopress);

    if (b_isCopress && !b_waitForRelease){
        actions[2]();  // Stop active joint
        // Toggle active joint and update corresponding actions
        activeJoint_ = (activeJoint_ + 1) % nJoints_;
        actions = actionsArray_[activeJoint_];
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
            driveJoint(rightPbValue, leftPbValue, actions);
        }
    }
}

void DemoFDS::actionLoopImu()
{
    // Duration of initialization phase: how many timesteps to use to compute IMU reference frame
    const int bufferSizeImu = 10;

    // Read current forearm orientation from IMU
    Eigen::Quaterniond quatRecord = getQuatFromImu();

    if (cnt_ == 0) {  // Initialization phase has just begun
        lawImu_.initialization();
    } else if (cnt_ <= bufferSizeImu) {  // Store current orientation
        lawImu_.initialPositions(quatRecord, cnt_, bufferSizeImu);
        // Reference frame will be computed as average of stored orientations
    } else {
        // Compute angular velocities to compensate measured IMU orientation offset
        double currPronoSupPos = robot_->joints.wrist_pronation->read_encoder_position() / c_encoderPronoSupGain;
        lawImu_.computeJointAngles(quatRecord);
        lawImu_.computeJointVelocities(currPronoSupPos);
        double pronoSupVel = lawImu_.getPronoSupVel(), flexVel = lawImu_.getFlexExtVel();

        // Operate wrist pronation accordingly
        robot_->joints.wrist_pronation->set_velocity_safe(pronoSupVel);
        // Then wrist flexion if applicable
        if (robot_->joints.wrist_flexion) {
            robot_->joints.wrist_flexion->set_velocity_safe(flexVel);
        }
        // In parallel, operate hand with buttons
        int rightPbValue = pinRight_, leftPbValue = pinLeft_;
        driveJoint(rightPbValue, leftPbValue, handActions_);

        if (cnt_ % 20 == 0) {
            std::cout << lawImu_.getPronoSupAng() << "\t" << lawImu_.getFlexExtAng() << std::endl;
        }
    }
}

void DemoFDS::resetBeforeToggle()
{
    // Stop all actuators for safety
    wristActions_[2]();
    handActions_[2]();
    if (robot_->joints.wrist_flexion) {
        flexorActions_[2]();
    }
    cnt_ = 0;  // Reset reference frame initialization counter
    // Indicate toggle detection 
    robot_->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    startTime_ = clock::now();  // Reset timer
}

Eigen::Quaterniond DemoFDS::getQuatFromImu()
{
    Eigen::Quaterniond ret;
    if (imuDevice_) {
        // @SM Implement for BNO055
    } else {
        double quat[4];
        robot_->sensors.yellow_imu->get_quat(quat);
        ret = Eigen::Quaterniond(quat[0], quat[1], quat[2], quat[3]);
    }

    return ret;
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
    int modeValue = pinMode_;
    debug() << "PinRight: " << rightValue;
    debug() << "PinLeft: " << leftValue;
    debug() << "PinMode: " << modeValue;
    debug() << "Mode: " << (modeValue == 1 ? "IMU" : "Push-buttons");
}
