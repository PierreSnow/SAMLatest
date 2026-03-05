#ifndef KTECHMF9010_H
#define KTECHMF9010_H

#include "utils/canopen/message.h"
#include "utils/canopen/socket.h"
#include "utils/interfaces/menu_user.h"
#include <string>
#include "roboclaw/roboclaw.h"
#include "KtechActuator.h"

class KtechMF9010 : public KtechActuator{
public:
    KtechMF9010();
    double get_current(){return current_;}
    void set_current_max(double current_max){current_max_ = current_max;}
    double set_current_safe(double ma);

protected:

private:
    double current_max_ = 2000.0; // cmd lktech
    double current_ = 0.0; // mA


};

#endif // KTECHMF9010_H
