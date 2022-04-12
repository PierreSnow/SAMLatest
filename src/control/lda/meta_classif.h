#ifndef METACLASSIF_H
#define METACLASSIF_H

#include "sam/sam.h"
#include "utils/threaded_loop.h"
#include <fstream>

#include "mav.h"
#include "thresholds.h"
#include "learn.h"

class MetaClassif : public MenuUser
{
public:
    MetaClassif(std::shared_ptr<SAM::Components> robot);
    ~MetaClassif() override;

    /*bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;*/

    std::unique_ptr<MAV> _mav;
    std::unique_ptr<Thresholds> _thresholds;
    std::unique_ptr<Learn> _learn;

    std::shared_ptr<SAM::Components> _robot;

    std::string _username;

private:
    /*void start_mav();
    void start_thresholds();
    void start_learning();

    int _mode = 0;*/


};

#endif // METACLASSIF_H