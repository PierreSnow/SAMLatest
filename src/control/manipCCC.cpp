#include "manipCCC.h"
#include "ui/visual/ledstrip.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <filesystem>
#include <list>
#include <numeric>

ManipCCC::ManipCCC(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Manip CCC", 0.01)
    , robot_(robot)
{
    b_useExternalImu = check_ptr(robot_->sensors.yellow_imu);
    bool checkImu = check_ptr(robot_->sensors.bnoImu) || b_useExternalImu;

    if (!(check_ptr(robot_->joints.wrist_pronation,
                    robot_->joints.wrist_flexion,
                    robot_->joints.hand_rsl)
          && checkImu)) {
        throw std::runtime_error("Manip CCC is missing components");
    } else if (b_useExternalImu) {
        robot_->sensors.yellow_imu->send_command_algorithm_init_then_tare();
    }

    _menu->set_code("manipc");
    _menu->set_description("Manip CCC 1 vs 2 DoF");
    _menu->add_item("toggle", "Toggle 2nd DoF", [this](std::string) { this->toggleSecondDoF(); });
    _menu->add_item("tare", "Tare IMU", [this](std::string) { this->tareImu(); });
    _menu->add_item(robot_->joints.wrist_pronation->menu());
    _menu->add_item(robot_->joints.wrist_flexion->menu());

    // Set to single-DoF mode on start
    b_is2DoFMode_ = false;

    lawImu_.setParams(2., 5. * M_PI / 180.);  // Parameters for IMU-based control law
    // Conversion gain: turn a 1° angular deviation into a 2°/s angular velocity
    // Threshold: trigger a movement only for angular deviations over 6°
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
    if (!robot_->joints.wrist_flexion->is_calibrated())
        robot_->joints.wrist_flexion->calibrate();

    // Light LED strip according to mode
    robot_->user_feedback.leds->set(b_is2DoFMode_ ? c_2DoFColor : c_1DoFColor, 10);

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
    robot_->user_feedback.leds->set(LedStrip::white, 10);
}

void ManipCCC::loop(double dt, clock::time_point time)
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
    if (b_is2DoFMode_) {
        robot_->joints.wrist_flexion->set_velocity_safe(flexVel);
    }

    if (cnt_ % 50 == 0) {
        double timeDelta = (time - startTime_).count() / 1000000.;
        printf("%.1f\t\t%.2f\t%.2f\n", timeDelta, lawImu_.getPronoSupAng(), lawImu_.getFlexExtAng());
    }

    cnt_++;
}

void ManipCCC::toggleSecondDoF()
{
    // Toggle mode and LED color
    b_is2DoFMode_ = !b_is2DoFMode_;
    robot_->user_feedback.leds->set(b_is2DoFMode_ ? c_2DoFColor : c_1DoFColor, 10);
    // Stop all actuators for safety
    robot_->joints.wrist_pronation->forward(0);
    robot_->joints.wrist_flexion->forward(0);
    // Indicate toggle detection
    std::cout << (b_is2DoFMode_ ? "2" : "1") << "-DoF mode active" << std::endl;
    robot_->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    startTime_ = clock::now();  // Reset timer
}

void ManipCCC::getQuatFromImu()
{
    double quat[4];

    if (b_useExternalImu) {
        robot_->sensors.yellow_imu->get_quat(quat);
    } else {
        robot_->sensors.bnoImu->getQuat(quat);
    }

    quatRecord_ = Eigen::Quaterniond(quat[0], quat[1], quat[2], quat[3]).normalized();
    if (b_useExternalImu) {
        quatRecord_ = quatRecord_.conjugate();
    }
}

void ManipCCC::tareImu()
{
    lawImu_.initialization();
    for (int iBuf = 1; iBuf <= LawImu2Dof::c_bufferSize; iBuf++) {
        getQuatFromImu();
        lawImu_.initialPositions(quatRecord_, iBuf == LawImu2Dof::c_bufferSize);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}
