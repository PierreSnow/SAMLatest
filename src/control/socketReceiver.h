#ifndef SOCKET_RECEIVER_H
#define SOCKET_RECEIVER_H

#include "sam/sam.h"
#include "utils/socket.h"
#include "utils/threaded_loop.h"
#include <set>

class SocketReceiver : public ThreadedLoop {
public:
    explicit SocketReceiver(std::shared_ptr<SAM::Components> robot);
    ~SocketReceiver() override;

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    Socket socket_;
    std::shared_ptr<SAM::Components> robot_;
};

#endif // SOCKETRECEIVER_H
