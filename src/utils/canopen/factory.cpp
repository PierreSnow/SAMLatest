#include "factory.h"
#include <iostream>

// Manage a map of open CAN sockets, so that several
// daisy-chained devices can use the same socket
std::shared_ptr<CANopen::Socket> CanFactory::getSocket(std::string name)
{
    // Check if socket with given name is already open
    if (openSocketsMap.find(name) == openSocketsMap.end()) {
        // First, close CAN interface at given name
        std::string cmdBase = std::string("ip link set ") + name;
        if (system((cmdBase + " down").c_str()) != 0) {
            throw std::runtime_error("Failed to close CAN interface " + name);
        }
        // Then, re-open CAN interface
        if (system((cmdBase + " up type can bitrate 1000000").c_str()) != 0) {
            throw std::runtime_error("Failed to open CAN interface " + name);
        }
        // Finally, bind CAN socket
        std::shared_ptr<CANopen::Socket> sock = std::make_shared<CANopen::Socket>(name);
        if (sock->bind() != 0) {
            throw std::runtime_error("Failed to bind CAN socket to " + name);
        } else {
            // Add newly opened socket to shared map
            openSocketsMap.emplace(name, sock);
            std::cout << "CAN - Socket bound to " << name << std::endl;
            return sock;
        }
    } else {
        std::cout << "CAN - Reusing " << name << std::endl;
        return openSocketsMap.at(name);
    }
}
