#ifndef CHARACBOWDEN_H
#define CHARACBOWDEN_H

#include "components/internal/actuators/KtechMG4010i36.h"
#include "components/internal/actuators/roboclaw/roboclaw.h"
#include <cmath>

namespace CharacBowden {

class CharacKtechActuator : public KtechMG4010i36{
public:

    CharacKtechActuator();

};

class SlaveMeasure : public RC::RoboClaw, public MenuUser
{
public:

    SlaveMeasure();
    double MeasurePosition();

};

}

#endif 