#include "meta_classif.h"
#include <filesystem>
#include <iostream>

MetaClassif::MetaClassif(std::shared_ptr<SAM::Components> robot)
    : MenuUser("lda", "Meta Classif", [this]() {})
    , _robot(robot)
    , _username("test")
{
    try {
        _mav = std::make_unique<MAV>(_robot, _username);
    } catch (std::exception&) {
    }
    try {
        _thresholds = std::make_unique<Thresholds>(_robot, _username);
    } catch (std::exception&) {
    }
    try {
        _learn = std::make_unique<Learn>(_robot, _username);
    } catch (std::exception&) {
    }
    _menu->add_submenu_from_user(_mav);
    _menu->add_submenu_from_user(_thresholds);
    _menu->add_submenu_from_user(_learn);

    /*_menu->add_item("mav", "Get means and variance", [this](std::string) {this->start_mav();});
    _menu->add_item("thresholds", "Get thresholds values", [this](std::string) {this->start_thresholds();});
    _menu->add_item("learn", "6 classes learning", [this](std::string) {this->start_learning();});*/
}

MetaClassif::~MetaClassif()
{

}

/*bool MetaClassif::setup()
{
    if (_robot->sensors.myoband) {
        if (!_robot->sensors.myoband->connected()) {
            std::cout << "pas de myoband connecté" << std::endl;
            return false;
        }
    } else {
        std::cout << "pas de myoband" << std::endl;
        return false;
    }

    switch (_mode)
    {
    case 1:
        //do mav
        break;
    
    case 2:
        //do thresholds
        break;

    case 3:
        //do learning
        break;
    
    default:
        break;
    }
    
    return true;
}

void MetaClassif::loop(double, clock::time_point time)
{
    static std::array<double, NUMCHANNELS> inputs = {0};
    // get new input
    if (_robot->sensors.myoband) {
        if (_robot->sensors.myoband->connected()) {
            std::vector<int8_t> emgs = _robot->sensors.myoband->get_emgs();
            if (emgs.size() < 8)
                return;
            for (uint16_t i = 0; i < NUMCHANNELS; i++) {
                inputs[i]=emgs[i];
            }
        }
    }

    switch (_mode)
    {
    case 1:
        //do mav
        break;
    
    case 2:
        //do thresholds
        break;

    case 3:
        //do learning
        break;
    
    default:
        break;
    }
}

void MetaClassif::cleanup()
{
    switch (_mode)
    {
    case 1:
        //do mav
        break;
    
    case 2:
        //do thresholds
        break;

    case 3:
        //do learning
        break;
    
    default:
        break;
    }
}

void MetaClassif::start_mav() {
    _mode = 1;
    start();
}

void MetaClassif::start_thresholds() {
    _mode = 2;
    start();
}

void MetaClassif::start_learning() {
    _mode = 3;
    start();
}*/