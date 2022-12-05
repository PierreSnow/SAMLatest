#ifndef SOCKET_RECEIVER_H
#define SOCKET_RECEIVER_H

#include "sam/sam.h"
#include "utils/socket.h"
#include "utils/threaded_loop.h"

class SocketReceiver : public ThreadedLoop {
public:
    enum Command {
        STOP_ROBOT,
        THUMB_CLOSE,
        THUMB_OPEN,
        THUMB_ROTATOR_DOWN,
        THUMB_ROTATOR_UP,
        INDEX_FINGER_CLOSE,
        INDEX_FINGER_OPEN,
        MIDDLE_FINGER_CLOSE,
        MIDDLE_FINGER_OPEN,
        RING_FINGER_CLOSE,
        RING_FINGER_OPEN,
        LITTLE_FINGER_CLOSE,
        LITTLE_FINGER_OPEN,
        GRIP_CLOSE,
        GRIP_OPEN,
        REINITIALIZE_HAND_POSITION = 20,
        WRIST_LEFT = 30,
        WRIST_RIGHT = 31,
        ELBOW_FLEX = 40,
        ELBOW_EXTEND = 41
    };

    explicit SocketReceiver(std::shared_ptr<SAM::Components> robot);
    ~SocketReceiver() override;

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    void handle_command(Command cmd);

    Socket socket_;
    std::shared_ptr<SAM::Components> robot_;
};

#endif // SOCKETRECEIVER_H
