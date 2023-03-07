#include "manipCCC.h"
#include "ui/visual/ledstrip.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <filesystem>
#include <list>
#include <numeric>

LedStrip::color ManipCCC::s_1DoFColor = LedStrip::blue, ManipCCC::s_2DoFColor = LedStrip::green;

ManipCCC::ManipCCC(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Manip CCC", 0.01)
    , robot_(robot)
    , lambdaLawImu_(2.)
    , threshLawImu_(6. * M_PI / 180.)
    , pinMode_(26, GPIO::DIR_INPUT, GPIO::PULL_UP)   // Replace btn3
{
    bool jointsCheck = check_ptr(robot_->joints.wrist_pronation, robot_->joints.wrist_flexion);
    bool imuCheck = check_ptr(robot_->sensors.yellow_imu);
    if (!imuCheck) {
        imuDevice_ = std::make_unique<BNO055>("/dev/i2c-1", BNO055::i2cAddr1);
        imuCheck = imuDevice_->initDevice(false);
    } else {
        imuDevice_ = nullptr;
    }

    if (!(jointsCheck && imuCheck)) {
        throw std::runtime_error("Manip CCC is missing components");
    }

    _menu->set_code("manipccc");
    _menu->set_description("Manip CCC 1 vs 2 DdL");
    _menu->add_item("tare", "Tare IMU", [this](std::string) { this->tareImu(); });
    _menu->add_item(robot_->joints.wrist_pronation->menu());
    _menu->add_item(robot_->joints.wrist_flexion->menu());

    lawImu_.setParams(lambdaLawImu_, threshLawImu_);
}

ManipCCC::~ManipCCC()
{
    stop_and_join();
}

bool ManipCCC::setup()
{
    // robot_->joints.wrist_pronation->calibrate();  // @SM skip pronation calibration to avoid pulling on wires
    robot_->joints.wrist_pronation->set_encoder_position(0);
    robot_->joints.wrist_pronation->set_calibrated(true);
    robot_->joints.wrist_flexion->calibrate();

    // Determine which mode will be active when loop starts
    int modeValue = pinMode_;
    b_is1DoFMode_ = (modeValue == 1);
    // Light LED strip accordingly
    robot_->user_feedback.leds->set(b_is1DoFMode_ ? s_1DoFColor : s_2DoFColor, 11);

    // Set reference frame for IMU
    tareImu();

    cnt_ = 0;
    startTime_ = clock::now();

    return true;
}

void ManipCCC::cleanup()
{
    // Stop all actuators
    robot_->joints.wrist_pronation->forward(0);
    robot_->joints.wrist_flexion->forward(0);
    robot_->user_feedback.leds->set(LedStrip::white, 11);
}

void ManipCCC::loop(double dt, clock::time_point time)
{
    static int prevModeValue = b_is1DoFMode_;

    if (cnt_ % 50 == 0) {  // Periodically output elapsed time in ms
        double timeWithDelta = (time - startTime_).count() / 1000000.;
        std::cout << timeWithDelta << "\t";
    }

    // Read pin value to check if mode has been toggled
    int modeValue = pinMode_;
    b_is1DoFMode_ = (modeValue == 1);
    if (modeValue != prevModeValue) {
        resetBeforeToggle();
        robot_->user_feedback.leds->set(b_is1DoFMode_ ? s_1DoFColor : s_2DoFColor, 11);
    }
    prevModeValue = modeValue;  // Update short-term memory

    actionLoop();

    cnt_++;
}

void ManipCCC::actionLoop()
{
    // Read current forearm orientation from IMU
    getQuatFromImu();

    // Compute angular velocities to compensate measured IMU orientation offset
    double currPronoSupPos = robot_->joints.wrist_pronation->read_encoder_position() / c_encoderPronoSupGain;
    lawImu_.computeJointAngles(quatRecord_);
    lawImu_.computeJointVelocities(currPronoSupPos);
    double pronoSupVel = lawImu_.getPronoSupVel(), flexVel = lawImu_.getFlexExtVel();

    // Operate wrist pronation accordingly
    robot_->joints.wrist_pronation->set_velocity_safe(pronoSupVel);
    // Then wrist flexion if applicable
    if (!b_is1DoFMode_) {
        robot_->joints.wrist_flexion->set_velocity_safe(flexVel);
    }

    if (cnt_ % 50 == 0) {
        std::cout << lawImu_.getPronoSupAng() << "\t" << lawImu_.getFlexExtAng() << std::endl;
    }
}

void ManipCCC::resetBeforeToggle()
{
    // Stop all actuators for safety
    robot_->joints.wrist_pronation->forward(0);
    robot_->joints.wrist_flexion->forward(0);
    // Indicate toggle detection 
    robot_->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    startTime_ = clock::now();  // Reset timer
}

void ManipCCC::getQuatFromImu()
{
    double quat[4];
    if (check_ptr(imuDevice_)) {
        imuDevice_->getQuat(quat);
    } else {
        robot_->sensors.yellow_imu->get_quat(quat);
    }

    quatRecord_ = Eigen::Quaterniond(quat[0], quat[1], quat[2], quat[3]);
    quatRecord_ = quatRecord_.normalized();
}

void ManipCCC::tareImu()
{
    int size;

    lawImu_.initialization();

    for (int iBuf = 1; iBuf <= c_bufferSizeImu; iBuf++) {
        getQuatFromImu();
        size = (iBuf == c_bufferSizeImu ? c_bufferSizeImu : 0);
        lawImu_.initialPositions(quatRecord_, size);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}
