#ifndef KTECHMG8016EI6_H
#define KTECHMG8016EI6_H

#include "utils/canopen/message.h"
#include "utils/canopen/socket.h"
#include "utils/interfaces/menu_user.h"
#include <string>
#include "roboclaw/roboclaw.h"
#include "KtechActuator.h"

class KtechMG8016Ei6 : public KtechActuator{
public:
    KtechMG8016Ei6();
    double get_current(){return current_;}
    void set_current_max(double current_max){current_max_ = current_max;}
    double set_current_safe(double ma);

protected:

private:
    // current
    double current_max_ = 2000.0; // mA
    double current_ = 0.0; // mA

    bool check_angle_limits(double deg);
};

#endif // ACTUATOR_H
