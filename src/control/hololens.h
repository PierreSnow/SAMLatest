#ifndef HOLOLENS_H
#define HOLOLENS_H

#include "sam/sam.h"
#include "utils/socket.h"
#include "utils/threaded_loop.h"
#include <netinet/in.h>

class Hololens : public ThreadedLoop
{
public:
    explicit Hololens(std::shared_ptr<SAM::Components> robot);
    ~Hololens() override;

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    OscError sendIntMessage(const char * addressPattern, int number);
    OscError sendOscContents(OscMessage oscContents);

    OscError processHololensData(char* addressPattern);
    OscError processHandMessage(char* addressPattern);
    OscError processWristMessage(char* addressPattern);
    OscError processElbowMessage(char* addressPattern);

    std::shared_ptr<SAM::Components> _robot;
    Socket _socket;
    struct sockaddr_in _addrTo;
    OscSlipDecoder _oscSlipDecoder;
    OscMessage _oscMessage;
    OscTimeTag _oscTimeTag;

    std::mutex _mutex; //interprocess_semaphore  data_access_mutex;

    bool _handEnabled;
    bool _wristEnabled;
    bool _elbowEnabled;
};

#endif // HOLOLENS_H
