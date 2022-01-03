#ifndef EPOS_FACTORY_H
#define EPOS_FACTORY_H

#include <map>
#include <string>
#include <memory>
#include "utils/canopen/socket.h"

class EPOSFactory {
public:
    static std::shared_ptr<CANopen::Socket> get(std::string can_name);

private:
    EPOSFactory();
    static std::map<std::string, std::shared_ptr<CANopen::Socket>> _map;
};

#endif // EPOS_FACTORY_H
