#ifndef FACTORY_H
#define FACTORY_H

#include "message.h"
#include "socket.h"
#include <map>

// This class only implement static members
class CanFactory {

public:
    static std::shared_ptr<CANopen::Socket> getSocket(std::string name);

private:
    static inline std::map<std::string, std::shared_ptr<CANopen::Socket>>
        openSocketsMap = {};
};

#endif // FACTORY_H