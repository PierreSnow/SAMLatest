#ifndef HOLOLENS_H
#define HOLOLENS_H

#include "sam/sam.h"
#include "cybathlon.h"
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

    void myoControl();
    void readAllADC();
    void processHand(uint16_t emgBiceps, uint16_t emgTriceps, int16_t wristButtonsLevel);

    std::shared_ptr<SAM::Components> robot_;
    Socket _socket;
    struct sockaddr_in _addrTo;
    OscSlipDecoder _oscSlipDecoder;
    OscMessage _oscMessage;
    OscTimeTag _oscTimeTag;
    std::mutex _mutex; //interprocess_semaphore  data_access_mutex;

    bool _hololensEnabled = false;
    bool _handEnabled;
    bool _wristEnabled;
    bool _elbowEnabled;
    int _handCurrent;
    int _handCnt;
    int _previousWristAngle;
    bool _commandsent = false;

    int16_t emgValues_[Cybathlon::c_nElectrodes];
};

#endif // HOLOLENS_H
