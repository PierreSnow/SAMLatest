#ifndef KTECHMG4005V2_H
#define KTECHMG4005V2_H

#include "utils/canopen/message.h"
#include "utils/canopen/socket.h"
#include "utils/interfaces/menu_user.h"
#include <string>
#include "roboclaw/roboclaw.h"
#include "KtechActuator.h"

class KtechMG4005v2 : public KtechActuator{
public:
    KtechMG4005v2(std::string name); 
    virtual ~KtechMG4005v2() {}   

protected:

private:

};

#endif // ACTUATOR_H