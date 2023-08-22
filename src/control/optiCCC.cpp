#include "optiCCC.h"
#include "ui/visual/ledstrip.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <filesystem>
#include <list>
#include <numeric>

OptiCCC::OptiCCC(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Opti CCC", 0.025)
    , robot_(robot)
{
    if (!(check_ptr(robot_->joints.wrist_pronation,
                    robot_->joints.wrist_flexion,
                    robot_->joints.hand_rsl,
                    robot_->sensors.optitrack))) {
        throw std::runtime_error("Opti CCC is missing components");
    }

    _menu->set_code("optic");
    _menu->set_description("Opti CCC 1 vs 2 DoF");
    _menu->add_item("toggle", "Toggle 2nd DoF", [this](std::string) { this->toggleSecondDoF(); });
    _menu->add_item("tare", "Tare orientation", [this](std::string) { this->tareOpti(); });
    _menu->add_item(robot_->joints.wrist_pronation->menu());
    _menu->add_item(robot_->joints.wrist_flexion->menu());

    // Set to single-DoF mode on start
    b_is2DoFMode_ = false;

    lawImu_.setParams(2., 5. * M_PI / 180.);  // Parameters for orientation-based control law
    // Conversion gain: turn a 1° angular deviation into a 2°/s angular velocity
    // Threshold: trigger a movement only for angular deviations over 6°
}

OptiCCC::~OptiCCC()
{
    stop_and_join();
}

bool OptiCCC::setup()
{
    // robot_->joints.wrist_pronation->calibrate();  // @SM skip pronation calibration to avoid pulling on wires
    robot_->joints.wrist_pronation->set_encoder_position(0);
    robot_->joints.wrist_pronation->set_calibrated(true);
    if (!robot_->joints.wrist_flexion->is_calibrated())
        robot_->joints.wrist_flexion->calibrate();

    // Light LED strip according to mode
    robot_->user_feedback.leds->set(b_is2DoFMode_ ? c_2DoFColor : c_1DoFColor, 10);

    // Check presence of rigid body from OptiTrack
    robot_->sensors.optitrack->update();
    optitrack_data_t data = robot_->sensors.optitrack->get_last_data();
    if (data.nRigidBodies != 1) {
        std::cout << "Incorrect number of rigid bodies: found " << data.nRigidBodies << "instead of 1." << std::endl;
        robot_->user_feedback.buzzer->makeNoise(Buzzer::ERROR_BUZZ);
        return false;
    }

    // Set reference frame for CCC
    tareOpti();

    cnt_ = 0;
    startTime_ = clock::now();

    return true;
}

void OptiCCC::cleanup()
{
    // Stop all actuators
    robot_->joints.wrist_pronation->forward(0);
    robot_->joints.wrist_flexion->forward(0);
    robot_->user_feedback.leds->set(LedStrip::white, 10);
}

void OptiCCC::loop(double dt, clock::time_point time)
{
    // Read current forearm orientation from Optitrack listener
    getQuatFromOpti();

    // Compute angular velocities to compensate measured orientation offset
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

void OptiCCC::toggleSecondDoF()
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

void OptiCCC::getQuatFromOpti()
{
    robot_->sensors.optitrack->update();
    optitrack_data_t data = robot_->sensors.optitrack->get_last_data();

    quatRecord_ = Eigen::Quaterniond(data.rigidBodies[0].qw,
                                     data.rigidBodies[0].qx,
                                     data.rigidBodies[0].qy,
                                     data.rigidBodies[0].qz).normalized();
}

void OptiCCC::tareOpti()
{
    lawImu_.initialization();
    for (int iBuf = 1; iBuf <= LawImu2Dof::c_bufferSize; iBuf++) {
        getQuatFromOpti();
        lawImu_.initialPositions(quatRecord_, iBuf == LawImu2Dof::c_bufferSize);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}
