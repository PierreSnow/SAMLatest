#ifndef SOCKET_RECEIVER_H
#define SOCKET_RECEIVER_H

#include "sam/sam.h"
#include "utils/socket.h"
#include "utils/threaded_loop.h"
#include <set>

/* 
   0:  Close fist grip
   1:  Open fist grip
   10: Close pincer grip
   11: Open pincer grip
   21: Open pointer grip
   30: Turn wrist left
   31: Turn wrist right
   50: Reset hand posture
   60: Stop moving
   90: Stop and close connection
 */

class SocketReceiver : public ThreadedLoop {
public:
    explicit SocketReceiver(std::shared_ptr<SAM::Components> robot);
    ~SocketReceiver() override;

private:
    static inline const std::set<TaskaHand::FINGER>
        c_fistGrip = {TaskaHand::FINGER::INDEX_FINGER,
                      TaskaHand::FINGER::MIDDLE_FINGER,
                      TaskaHand::FINGER::RING_FINGER,
                      TaskaHand::FINGER::LITTLE_FINGER,
                      TaskaHand::FINGER::THUMB};
    static inline const std::set<TaskaHand::FINGER>
        c_pincerGrip = {TaskaHand::FINGER::INDEX_FINGER,
                        TaskaHand::FINGER::THUMB};
    static inline const std::set<TaskaHand::FINGER>
        c_pointerGrip = {TaskaHand::FINGER::INDEX_FINGER};
    static inline const std::set<TaskaHand::FINGER>
        c_oppositePointerGrip = {TaskaHand::FINGER::MIDDLE_FINGER,
                                TaskaHand::FINGER::RING_FINGER,
                                TaskaHand::FINGER::LITTLE_FINGER,
                                TaskaHand::FINGER::THUMB};

    static inline const std::array<std::set<TaskaHand::FINGER>, 3>
        c_grips = { c_fistGrip, c_pincerGrip, c_pointerGrip };

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    void handleCommand(int cmdAsInt);
    void moveFingerSet(std::set<TaskaHand::FINGER> fingers, bool open, uint8_t speed=50, bool excludeThumb=false);
    void resetFingerPositions();

    Socket socket_;
    std::shared_ptr<SAM::Components> robot_;
};

#endif // SOCKETRECEIVER_H
