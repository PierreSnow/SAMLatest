#ifndef FACTORY_H
#define FACTORY_H

#include "message.h"
#include "socket.h"
#include <map>
#include "utils/check_ptr.h"

class CanFactory {

public:
    static std::shared_ptr<CANopenEPOS::Socket> getSocket(std::string name);

private:
    static inline std::map<std::string, std::shared_ptr<CANopenEPOS::Socket>>
        openSocketsMap = {};
};

#endif // FACTORY_H