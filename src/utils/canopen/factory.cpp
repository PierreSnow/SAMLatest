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

// Manage a map of pending messages, stored in ID-specific FIFO queues
void CanFactory::makeMsgQueue(uint32_t canId)
{
    // Make new queue only if no queue exists yet at corresponding CAN ID
    if (pendingMessages.find(canId) == pendingMessages.end()) {
        std::vector<CANopen::Message> queue = {};
        pendingMessages.emplace(canId, queue);
    } else {
        std::string err = "Conflicting CAN ID " + canId;
        throw std::runtime_error(err);
    }
}

void CanFactory::pushMessage(CANopen::Message msg)
{
    if (pendingMessages.find(msg.can_id) == pendingMessages.end()) {
        std::string err = "No queue to push in for CAN ID " + std::to_string(msg.can_id);
        throw std::runtime_error(err);
    } else {
        // Add current message to existing queue at corresponding ID
        pendingMessages.at(msg.can_id).push_back(msg);
    }
}

CANopen::Message CanFactory::pullMessage(uint32_t canId)
{
    CANopen::Message res;

    if (pendingMessages.find(canId) == pendingMessages.end()) {
        std::string err = "No queue to pull from for CAN ID " + std::to_string(canId);
        throw std::runtime_error(err);
    } else {
        if (pendingMessages.at(canId).size() > 0) {
            // Return oldest message in queue at corresponding ID
            res = pendingMessages.at(canId).front();
            pendingMessages.erase(pendingMessages.begin());
        } else {
            std::string err = "Empty queue for CAN ID " + canId;
            throw std::runtime_error(err);
        }
    }

    return res;
}