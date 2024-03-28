#include "cybBench.h"
#include "ui/visual/ledstrip.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <iostream>

CybBench::CybBench(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("CybBench", 0.04)
    , robot_(robot)
{
    if (!check_ptr(robot_->joints.elbow_flexion) || robot_->joints.elbow_flexion->address() != 0x83) {
        throw std::runtime_error("CybBench prototype is missing components");
    }

    _menu->set_description("CybBench");
    _menu->set_code("cybb");
    _menu->add_item("vel", "Set elbow speed", [this](std::string arg) { if (arg.length() != 1) arg = "1"; elbowSpeed_ = std::stoi(arg); });
}

CybBench::~CybBench()
{
    stop_and_join();
}

void CybBench::cleanup()
{
    robot_->joints.elbow_flexion->forward(0);
    robot_->user_feedback.leds->setBracelet(LedStrip::white);
}

bool CybBench::setup()
{
    if (!robot_->joints.elbow_flexion->is_calibrated())
        robot_->joints.elbow_flexion->calibrate();

    robot_->joints.elbow_flexion->set_velocity_safe(-10);
    bool hasReachedZero = false;
    while (!hasReachedZero) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        hasReachedZero = robot_->joints.elbow_flexion->read_encoder_position() > 30000;  // Roughly 5°
    }
    robot_->joints.elbow_flexion->set_velocity_safe(elbowSpeed_);

    return true;
}

void CybBench::loop(double dt, clock::time_point time)
{
    static int loopCnt = 0;

    double timeWithDelta = std::chrono::duration_cast<std::chrono::milliseconds>(time - startTime_).count();

    std::cout << timeWithDelta << "\t" << loopCnt << "\t";
    std::cout << robot_->joints.elbow_flexion->read_encoder_position() / 5700. << std::endl;
    loopCnt++;
}
