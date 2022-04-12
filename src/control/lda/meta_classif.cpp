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
}

MetaClassif::~MetaClassif()
{

}
