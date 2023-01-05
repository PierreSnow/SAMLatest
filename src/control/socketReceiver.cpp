#include "socketReceiver.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <algorithm>

SocketReceiver::SocketReceiver(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("socket_receiver", 0.1)  // 100ms period to prevent buffering of Bluetooth commands
    , robot_(robot)
{
    if (!check_ptr(robot_->joints.elbow_flexion, robot_->joints.wrist_pronation, robot_->joints.hand_taska)) {
        throw std::runtime_error("Socket Receiver is missing components");
    }

    int port = 45458;  // Bind UDP socket to listen on dedicated port
    if (!socket_.bind("0.0.0.0", port)) {
        critical() << "Failed to bind on port" << port;
    }

    _menu->set_description("Socket receiver");
    _menu->set_code("sr");

    _menu->add_item(robot_->joints.wrist_pronation->menu());
    _menu->add_item(robot_->joints.elbow_flexion->menu());
    _menu->add_item(robot_->joints.hand_taska->menu());
}

SocketReceiver::~SocketReceiver()
{
    socket_.close();
    stop_and_join();
}

bool SocketReceiver::setup()
{
    if (!robot_->joints.hand_taska->isconnected()) {
        robot_->joints.hand_taska->connect(TaskaHand::c_TaskaRight);
        if (!robot_->joints.hand_taska->isconnected())
            robot_->joints.hand_taska->connect(TaskaHand::c_TaskaLeft);
    }

    resetHandPosition();
    robot_->joints.elbow_flexion->calibrate();
    info() << "SocketReceiver: Starting";

    return true;
}

void SocketReceiver::cleanup()
{
    robot_->joints.hand_taska->makeContraction(TaskaHand::STOP);
    robot_->joints.wrist_pronation->forward(0);
    robot_->joints.elbow_flexion->set_velocity_safe(0);
}

void SocketReceiver::loop(double, clock::time_point)
{
    if (socket_.available()) {
        std::vector<std::byte> buf = socket_.receive();
        if (buf.size() > 0) {
            // Should only receive single-byte messages
            int cmd = static_cast<int>(buf[0]);
            std::cout << "Received: " << cmd << std::endl;
            handleCommand(cmd);
        }
    }
}

void SocketReceiver::handleCommand(int cmdAsInt)
{
    static Command prevCmd = NO_MOTION;  // Short-term memory
    static int prevCmdJoint = 0;

    debug() << cmdAsInt;
    Command cmd = static_cast<Command>(cmdAsInt);
    bool stopPrevCmd = false;

    // Corresponding joint type is given by second digit
    int cmdJoint = cmdAsInt / 10;

    if (cmdJoint < 2) {  // Individual finger motion
        int fingerToMove = cmdAsInt / 2;
        int direction = 1 - 2 * (cmdAsInt % 2);  // 1: Close; -1: Open
        // Angular position increment is about 5% of total range: 255 / 5 = 51
        int newGoalPos = fingersGoalPos_[fingerToMove] + direction * 5;
        uint8_t boundedGoalPos = std::max(0, std::min(255, newGoalPos));
        if (fingersGoalPos_[fingerToMove] != boundedGoalPos) {
            fingersGoalPos_[fingerToMove] = boundedGoalPos;
            robot_->joints.hand_taska->moveOneFinger(static_cast<TaskaHand::FINGER>(fingerToMove),
                                                     boundedGoalPos, 30);
        }
        stopPrevCmd = prevCmdJoint > 1;
    } else if (prevCmd != cmd) {
        switch (cmdJoint) {
        case 2:  // Grip motion involving multiple fingers
            robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, (cmd == GRIP_CLOSE ? 2 : 1), 3);
            stopPrevCmd = prevCmdJoint != 2;  // If previous command was not grip-related
            break;
        case 3:  // Wrist motion
            if (cmd == WRIST_RIGHT) {
                robot_->joints.wrist_pronation->forward(90);
            } else {
                robot_->joints.wrist_pronation->backward(90);
            }
            stopPrevCmd = prevCmdJoint != 3;  // If previous command was not wrist-related
            break;
        case 4:  // Elbow motion
            robot_->joints.elbow_flexion->set_velocity_safe(cmd == ELBOW_EXTEND ? 15. : -15.);
            stopPrevCmd = prevCmdJoint != 4;  // If previous command was not elbow-related
            break;
        case 5:  // Hand reset
            resetHandPosition();
            break;
        case 6: case 9:  // Stop all joints
            robot_->joints.hand_taska->makeContraction(TaskaHand::STOP);
            robot_->joints.wrist_pronation->forward(0);
            robot_->joints.elbow_flexion->set_velocity_safe(0);
            break;
        }
    }

    if (stopPrevCmd) {
        switch (prevCmdJoint) {
        case 2:
            robot_->joints.hand_taska->makeContraction(TaskaHand::STOP);
            break;
        case 3:
            robot_->joints.wrist_pronation->forward(0);
            break;
        case 4:
            robot_->joints.elbow_flexion->set_velocity_safe(0);
            break;
        }
    }

    prevCmd = cmd;
    prevCmdJoint = cmdJoint;

    if (cmd == STOP_LOOP) {
        MenuBackend::broker.handle_input("stop");
    }
}

void SocketReceiver::resetHandPosition()
{
    robot_->joints.hand_taska->setGripPattern(TaskaHand::GRIP::GRIP_OPPOSITION);
    fingersGoalPos_ = {10, 10, 10, 10, 10, 5};
}
