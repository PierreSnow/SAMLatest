#include "epos_factory.h"
#include <iostream>

std::map<std::string, std::shared_ptr<CANopenEPOS::Socket>> EPOSFactory::_map;

EPOSFactory::EPOSFactory()
{
}

std::shared_ptr<CANopenEPOS::Socket> EPOSFactory::get(std::string can_name)
{
    if (_map.find(can_name) == _map.end()) {
        std::shared_ptr<CANopenEPOS::Socket> sock = std::make_shared<CANopenEPOS::Socket>(can_name);
        std::cout << can_name << " created" << std::endl;
        int ret = sock->bind();
        std::cout << ret << " bind success" << std::endl;
        if (ret != 0)
        {
            std::cerr << "Couldn't bind with " << can_name << std::endl;
            throw std::runtime_error("Couldn't bind with " + can_name);
        }
        _map.emplace(can_name, sock);
        return sock;
    }
    return _map.at(can_name);
}
