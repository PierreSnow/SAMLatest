#ifndef FACTORY_H
#define FACTORY_H

#include "message.h"
#include "socket.h"
#include <map>

// This class only implement static members
class CanFactory {

public:
    static std::shared_ptr<CANopen::Socket> getSocket(std::string name);
    static void makeMsgQueue(uint32_t canId);
    static void pushMessage(CANopen::Message msg);
    static CANopen::Message pullMessage(uint32_t canId);

private:
    static inline std::map<std::string, std::shared_ptr<CANopen::Socket>>
        openSocketsMap = {};
    static inline std::map<uint32_t, std::vector<CANopen::Message>>
        pendingMessages = {};
};

#endif // FACTORY_H