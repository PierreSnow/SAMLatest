#ifndef SOCKET_RECEIVER_H
#define SOCKET_RECEIVER_H

#include "sam/sam.h"
#include "utils/socket.h"
#include "utils/threaded_loop.h"
#include <unordered_set>

class SocketReceiver : public ThreadedLoop {
public:
    explicit SocketReceiver(std::shared_ptr<SAM::Components> robot);
    ~SocketReceiver() override;

private:
    static inline const std::unordered_set<TaskaHand::FINGER>
    c_fistGrip = {TaskaHand::FINGER::INDEX_FINGER,
                 TaskaHand::FINGER::MIDDLE_FINGER,
                 TaskaHand::FINGER::RING_FINGER,
                 TaskaHand::FINGER::LITTLE_FINGER,
                 TaskaHand::FINGER::THUMB};
    static inline const std::unordered_set<TaskaHand::FINGER>
    c_pincerGrip = {TaskaHand::FINGER::INDEX_FINGER,
                    TaskaHand::FINGER::THUMB};
    static inline const std::unordered_set<TaskaHand::FINGER>
    c_pointerGrip = {TaskaHand::FINGER::INDEX_FINGER};

    static inline const std::array<std::unordered_set<TaskaHand::FINGER>, 3>
    c_grips = { c_fistGrip, c_pincerGrip, c_pointerGrip };

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    void handleCommand(int cmdAsInt);
    void moveFingerSet(std::unordered_set<TaskaHand::FINGER> fingers, bool open, uint8_t speed=50);
    void resetFingerPositions();

    Socket socket_;
    std::shared_ptr<SAM::Components> robot_;
};

#endif // SOCKETRECEIVER_H
