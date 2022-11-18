#include "socketReceiver.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"

SocketReceiver::SocketReceiver(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("matlab_receiver", 0.1)
    , robot_(robot)
{
    if (!check_ptr(robot_->joints.elbow_flexion, robot_->joints.wrist_pronation, robot_->joints.hand_taska)) {
        throw std::runtime_error("Socket Receiver is missing components");
    }

    _menu->set_description("Socket receiver");
    _menu->set_code("mr");

    int port = 45456;
    if (!socket_.bind("0.0.0.0", 45456)) {
        critical() << "Failed to bind on port" << port;
    }

    _menu->add_item(robot_->joints.wrist_pronation->menu());
    _menu->add_item(robot_->joints.elbow_flexion->menu());
    _menu->add_item(robot_->joints.hand->menu());
}

SocketReceiver::~SocketReceiver()
{
    stop_and_join();
}

bool SocketReceiver::setup()
{
    robot_->joints.elbow_flexion->calibrate();
    robot_->joints.hand->take_ownership();
    robot_->joints.hand->init_sequence();
    info() << "SocketReceiver: Starting";
    return true;
}

void SocketReceiver::loop(double, clock::time_point)
{
    if (socket_.available()) {
        std::vector<std::byte> buf = socket_.receive();
        std::cout << static_cast<int>(buf[0]) << " - " << buf.size() << std::endl;
        handle_command(static_cast<Command>(buf[0]));
    }
}

void SocketReceiver::cleanup()
{
    socket_.close();
}

void SocketReceiver::handle_command(Command cmd)
{
    debug() << static_cast<Command>(cmd);
    bool isHandCmd = true, isWristCmd = false, isElbowCmd = false;
    switch (cmd) {
    case NONE:
        break;
    case REINITIALIZE_HAND_POSITION:
        robot_->joints.hand_taska->setGripPattern(TaskaHand::GRIP::GRIP_OPENPALM);
        break;
    case THUMB_UP:
        robot_->joints.hand_taska->moveOneFinger(TaskaHand::FINGER::THUMB_ROTATOR, 100, 0);
        break;
    case THUMB_DOWN:
        robot_->joints.hand_taska->moveOneFinger(TaskaHand::FINGER::THUMB_ROTATOR, 100, 255);
        break;
    case THUMB_FLEXION_UP:
        robot_->joints.hand_taska->moveOneFinger(TaskaHand::FINGER::THUMB, 100, 0);
        break;
    case THUMB_FLEXION_DOWN:
        robot_->joints.hand_taska->moveOneFinger(TaskaHand::FINGER::THUMB, 100, 255);
        break;
    case FOREFINGER_UP:
        robot_->joints.hand_taska->moveOneFinger(TaskaHand::FINGER::INDEX_FINGER, 100, 0);
        break;
    case FOREFINGER_DOWN:
        robot_->joints.hand_taska->moveOneFinger(TaskaHand::FINGER::INDEX_FINGER, 100, 255);
        break;
    case MIDDLE_FINGER_UP:
        robot_->joints.hand_taska->moveOneFinger(TaskaHand::FINGER::MIDDLE_FINGER, 100, 0);
        break;
    case MIDDLE_FINGER_DOWN:
        robot_->joints.hand_taska->moveOneFinger(TaskaHand::FINGER::MIDDLE_FINGER, 100, 255);
        break;
    case RING_FINGER_UP:
        robot_->joints.hand_taska->moveOneFinger(TaskaHand::FINGER::RING_FINGER, 100, 0);
        break;
    case RING_FINGER_DOWN:
        robot_->joints.hand_taska->moveOneFinger(TaskaHand::FINGER::RING_FINGER, 100, 255);
        break;
    case LITTLEFINGER_DOWN:
        robot_->joints.hand_taska->moveOneFinger(TaskaHand::FINGER::LITTLE_FINGER, 100, 0);
        break;
    case LITTLEFINGER_UP:
        robot_->joints.hand_taska->moveOneFinger(TaskaHand::FINGER::LITTLE_FINGER, 100, 255);
        break;
    case HAND_UP:
        robot_->joints.hand_taska->moveAllFingers({0, 0, 0, 0, 0, 0},
                                                  {100, 100, 100, 100, 100, 100});
        break;
    case HAND_DOWN:
        robot_->joints.hand_taska->moveAllFingers({255, 255, 255, 255, 255, 255},
                                                  {100, 100, 100, 100, 100, 100});
        break;
    case OPEN_GRIP:
        robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 1, 6);
        break;
    case CLOSE_GRIP:
        robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 2, 6);
        break;
    case WRIST_UP:
        isWristCmd = true;
        isHandCmd = false;
        robot_->joints.wrist_pronation->forward(60);
        break;
    case WRIST_DOWN:
        isWristCmd = true;
        isHandCmd = false;
        robot_->joints.wrist_pronation->backward(60);
        break;
    case ELBOW_UP:
        isElbowCmd = true;
        isHandCmd = false;
        robot_->joints.elbow_flexion->set_velocity_safe(-30);
        break;
    case ELBOW_DOWN:
        isElbowCmd = true;
        isHandCmd = false;
        robot_->joints.elbow_flexion->set_velocity_safe(30);
        break;
    }

    if (!isHandCmd) {
        robot_->joints.hand->move(TouchBionicsHand::STOP);
    }
    if (!isWristCmd) {
        robot_->joints.wrist_pronation->forward(0);
    }
    if (!isElbowCmd) {
        robot_->joints.elbow_flexion->set_velocity_safe(0);
    }
}
