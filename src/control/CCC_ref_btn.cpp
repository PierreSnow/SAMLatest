#include "CCC_ref_btn.h"
#include "utils/check_ptr.h"
#include <list>
#include <numeric>

CCC_ref_btn::CCC_ref_btn(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("CCC_ref_btn", 0.01)
    , robot_(robot)
{
    b_useExternalImu = check_ptr(robot_->sensors.yellow_imu);
    bool checkImu = check_ptr(robot_->sensors.bnoImu) || b_useExternalImu;

    if (!(check_ptr(robot_->joints.wrist_pronation, robot_->joints.hand_rsl) && checkImu)) {
        throw std::runtime_error("CCC_ref_btn is missing components");
    } else if (b_useExternalImu) {
        robot_->sensors.yellow_imu->send_command_algorithm_init_then_tare();
    }

    _menu->set_code("CCC_ref_btn");
    _menu->set_description("CCC_ref_btn (change reference through button)");
    _menu->add_item(robot_->joints.wrist_pronation->menu());
    _menu->add_item(robot_->joints.hand_rsl->menu());
    _menu->add_item("handvel", "Set hand speed", [this](std::string arg) { if (arg.length() != 1) arg = "1"; handSpeed_ = std::stoi(arg); });

    lawImu_.setParams(2., 5. * M_PI / 180.);

    wristActions_ = { [this]() { robot_->joints.wrist_pronation->backward(80); },  // Turn right (supination)
                      [this]() { robot_->joints.wrist_pronation->forward(80); },   // Turn left (pronation)
                      [this]() { robot_->joints.wrist_pronation->forward(0); } };  // Stop
    handActions_ = { [this]() { robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, handSpeed_); },  // Open
                     [this]() { robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, handSpeed_); },  // Close
                     [this]() { robot_->joints.hand_rsl->makeContraction(RSLHand::STOP); } };                      // Stop
    actionsArray_ = { wristActions_, handActions_ };
}

CCC_ref_btn::~CCC_ref_btn()
{
    stop_and_join();
}

bool CCC_ref_btn::setup()
{
    robot_->joints.wrist_pronation->set_encoder_position(0);
    robot_->joints.wrist_pronation->set_calibrated(true);

    // Determine which mode will be active when loop starts
    int modeValue = robot_->btn3;
    b_isImuMode_ = (modeValue == 1);  // CCC mode ON when switch is OPEN
    // Light LED strip accordingly
    robot_->user_feedback.leds->set(b_isImuMode_ ? c_imuModeColor : c_pbModeColor, 11);
    // Always start with wrist as active joint
    activeJoint_ = 0;

    tareImu();
    cnt_ = 0;
    startTime_ = clock::now();

    return true;
}

void CCC_ref_btn::cleanup()
{
    // Stop all actuators
    wristActions_[2]();
    handActions_[2]();
    robot_->user_feedback.leds->set(LedStrip::white, 11);
}

void CCC_ref_btn::loop(double dt, clock::time_point time)
{
    static int prevModeValue = b_isImuMode_;

    // Read pin value to check if mode has been toggled
    int modeValue = robot_->btn3;
    b_isImuMode_ = (modeValue == 1);
    if (modeValue != prevModeValue) {
        resetBeforeToggle();
        if (b_isImuMode_) {
            robot_->user_feedback.leds->set(c_imuModeColor, 10);
            robot_->joints.wrist_pronation->set_encoder_position(0);
        } else {
            robot_->user_feedback.leds->set(c_pbModeColor, 10);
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

void CCC_ref_btn::driveJoint(int rightValue, int leftValue, std::array<std::function<void(void)>, 3> jointActions)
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

void CCC_ref_btn::actionLoopPb()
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

    if (b_copressCountReached && !b_waitForRelease){  // Toggle active joint
        actionsArray_[activeJoint_][2]();  // Stop previously active joint
        activeJoint_ = 1 - activeJoint_;   // Change to next active joint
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

void CCC_ref_btn::actionLoopImu()
{
    // Read current forearm orientation from IMU
    getQuatFromImu();
    // Compute angular velocities to compensate measured IMU orientation offset
    lawImu_.computeJointAngles(quatRecord_);
    lawImu_.computeJointVelocities();
    double pronoSupVel = lawImu_.getPronoSupVel();

    /* Operate wrist pronation accordingly
       N.B. On this prototype, the shield's orientation differs from that of other prototypes,
       changing the IMU reference frame to:
       * X pointing backward, along forearm's axis
       * Y pointing right
       * Z pointing upward, vertically
       As a result, a positive wrist rotator velocity indicates pronation (instead of supination) */
    uint8_t absVel = static_cast<uint8_t>(std::min(127., abs(pronoSupVel) * 1.27));
    if (pronoSupVel < 0) {  // Supination
        robot_->joints.wrist_pronation->backward(absVel);
    } else {                // Pronation
        robot_->joints.wrist_pronation->forward(absVel);
    }

    // In parallel, operate hand with buttons
    int leftPbValue = robot_->btn1, rightPbValue = robot_->btn2;
    driveJoint(rightPbValue, leftPbValue, handActions_);

        //change reference posture if any button is pressed
    if (rightPbValue == 0 && leftPbValue == 0) {  // If any of the buttons is pressed
        tareImu();
    }

    if (cnt_ % 50 == 0) {
        printf("%.1f°\t%.1f°\t%u\n\n", lawImu_.getPronoSupAng(), lawImu_.getFlexExtAng(), absVel);
    }
}

void CCC_ref_btn::getQuatFromImu()
{
    double quat[4];

    if (b_useExternalImu) {
        robot_->sensors.yellow_imu->get_quat(quat);
    } else {
        robot_->sensors.bnoImu->getQuat(quat);
    }

    quatRecord_ = Eigen::Quaterniond(quat[0], quat[1], quat[2], quat[3]).normalized();
    if (b_useExternalImu) {
        // Somehow, this fixes discrepancies with BNO reference frame
        // Was the yellow x-IMU sensor configured to output its inverse orientation?
        quatRecord_ = quatRecord_.conjugate();
    }
}

void CCC_ref_btn::tareImu()
{
    lawImu_.initialization();
    for (int iBuf = 1; iBuf <= LawImu2Dof::c_bufferSize; iBuf++) {
        getQuatFromImu();
        lawImu_.initialPositions(quatRecord_, iBuf == LawImu2Dof::c_bufferSize);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

void CCC_ref_btn::resetBeforeToggle()
{
    // Stop all actuators for safety
    wristActions_[2]();
    handActions_[2]();
    if (b_isImuMode_) {
        tareImu();  // Reset reference frame
    }
    // Indicate toggle detection 
    robot_->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    startTime_ = clock::now();  // Reset timer
}
