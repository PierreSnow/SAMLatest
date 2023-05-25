#include "socketReceiver.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <algorithm>

SocketReceiver::SocketReceiver(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("socket_receiver", 0.1)
    , robot_(robot)
{
    if (!check_ptr(robot_->joints.wrist_pronation, robot_->joints.hand_taska)) {
        throw std::runtime_error("Socket Receiver is missing components");
    }

    int port = 45458;  // Bind UDP socket to listen on dedicated port
    if (!socket_.bind("0.0.0.0", port)) {
        critical() << "Failed to bind on port" << port;
    }

    _menu->set_description("Socket receiver");
    _menu->set_code("sr");

    _menu->add_item(robot_->joints.wrist_pronation->menu());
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

    resetFingerPositions();
    info() << "SocketReceiver: Starting";

    return true;
}

void SocketReceiver::cleanup()
{
    robot_->joints.hand_taska->makeContraction(TaskaHand::STOP);
    robot_->joints.wrist_pronation->forward(0);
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

void SocketReceiver::handleCommand(int cmd)
{
    // Short-term memory
    static int prevCmdMotion = 6;
    static int prevCmd = 60;

    bool stopPrevCmd = false;
    std::vector<TaskaHand::FINGER> vecFingers;
    std::set<TaskaHand::FINGER> fingersDiff;

    // Corresponding motion type is given by second digit
    int cmdMotion = cmd / 10;

    if (prevCmd != cmd) {  // Update motor behavior only when a change of commands occurs
        switch (cmdMotion) {
        case 0: case 1: case 2:  // Grip motion (3 types)
            moveFingerSet(c_grips[cmdMotion], cmd % 2, 70);
            if (cmdMotion == 2) {
                moveFingerSet(fingersDiff, true, 100);  // Close as fast as possible
                robot_->joints.hand_taska->moveOneFinger(TaskaHand::FINGER::THUMB_ROTATOR, 0, 100);
            } else {
                robot_->joints.hand_taska->moveOneFinger(TaskaHand::FINGER::THUMB_ROTATOR, 255, 100);
            }
            // If previous command was a different grip or not grip-related
            stopPrevCmd = prevCmdMotion != cmdMotion;
            break;
        case 3:  // Wrist motion
            if (cmd == 31) {
                robot_->joints.wrist_pronation->forward(50);
            } else {
                robot_->joints.wrist_pronation->backward(50);
            }
            stopPrevCmd = prevCmdMotion != 3;  // If previous command was not wrist-related
            break;
        case 5:  // Reset motion: fully open all fingers
            resetFingerPositions();
            stopPrevCmd = true;
            break;
        case 6: case 9:  // Stop all joints that may be in motion
            // Send null-speed commands to stop all  fingers
            moveFingerSet(c_fistGrip, true, 0);
            robot_->joints.hand_taska->moveOneFinger(TaskaHand::FINGER::THUMB_ROTATOR, 0, 0);
            robot_->joints.wrist_pronation->forward(0);
            break;
        default:
            break;
        }
    }

    if (stopPrevCmd) {
        switch (prevCmdMotion) {
        case 0: case 1: case 2:   // If some fingers were previously moving
            if (cmdMotion < 3) {  // and some have just been put in motion
                // Compute the difference in finger sets to identify the ones to stop
                std::set_difference(c_grips[prevCmdMotion].begin(), c_grips[prevCmdMotion].end(),
                                    c_grips[cmdMotion].begin(), c_grips[cmdMotion].end(),
                                    std::inserter(vecFingers, vecFingers.begin()));
                std::cout << vecFingers.size() << std::endl;
                fingersDiff = std::set<TaskaHand::FINGER>(vecFingers.begin(), vecFingers.end());
                if (fingersDiff.size() > 0 && cmd != 21) {
                    moveFingerSet(fingersDiff, true, 0);  // Stop
                }
            } else if (cmdMotion != 5) {
                // Stop all fingers unless they are currently going to their reset positions
                moveFingerSet(c_fistGrip, true, 0);
            }
            break;
        case 3:
            robot_->joints.wrist_pronation->forward(0);
            break;
        default:
            break;
        }
    }

    prevCmdMotion = cmdMotion;
    prevCmd = cmd;

    if (cmd == 90) {
        MenuBackend::broker.handle_input("stop");
    }
}

void SocketReceiver::moveFingerSet(std::set<TaskaHand::FINGER> fingers, bool open, uint8_t speed)
{
    std::set<TaskaHand::FINGER>::iterator it;
    for (it = fingers.begin(); it != fingers.end(); it++) {
        robot_->joints.hand_taska->moveOneFinger(*it, open ? 0 : 255, speed);
    }
}

void SocketReceiver::resetFingerPositions()
{
    for (int i = 0; i < 6; i++) {
        robot_->joints.hand_taska->moveOneFinger(static_cast<TaskaHand::FINGER>(i), 70, 100);
    }
}
