#ifndef SOCKET_RECEIVER_H
#define SOCKET_RECEIVER_H

#include "sam/sam.h"
#include "utils/socket.h"
#include "utils/threaded_loop.h"

class SocketReceiver : public ThreadedLoop {
public:
    enum Command {
        NONE,
        THUMB_DOWN,
        THUMB_UP,
        THUMB_FLEXION_DOWN,
        THUMB_FLEXION_UP,
        FOREFINGER_DOWN,
        FOREFINGER_UP,
        MIDDLE_FINGER_DOWN,
        MIDDLE_FINGER_UP,
        RING_FINGER_DOWN,
        RING_FINGER_UP,
        LITTLEFINGER_DOWN,
        LITTLEFINGER_UP,
        OPEN_GRIP,
        CLOSE_GRIP,
        REINITIALIZE_HAND_POSITION = 19,
        HAND_DOWN = 20,
        HAND_UP = 21,
        WRIST_DOWN = 30,
        WRIST_UP = 31,
        ELBOW_UP = 40,
        ELBOW_DOWN = 41,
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
