#include "epos_factory.h"

std::map<std::string, std::shared_ptr<CANopen::Socket>> EPOSFactory::_map;

EPOSFactory::EPOSFactory()
{
}

std::shared_ptr<CANopen::Socket> EPOSFactory::get(std::string can_name)
{
    if (_map.find(can_name) == _map.end()) {
        std::shared_ptr<CANopen::Socket> sock = std::make_shared<CANopen::Socket>(can_name);
        if (!sock->bind()) 
        {
            throw std::runtime_error("Couldn't bind with " + can_name);
        }
        _map.emplace(can_name, sock);
        return sock;
    }
    return _map.at(can_name);
}
