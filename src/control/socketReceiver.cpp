#include "socketReceiver.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <algorithm>

SocketReceiver::SocketReceiver(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("socket_receiver", 0.02)
    , robot_(robot)
{

    int port = 45459;// 45458;  // Bind UDP socket to listen on dedicated port
    if (!socket_.bind("0.0.0.0", port)) {
        critical() << "Failed to bind on port" << port;
    }

    _menu->set_description("Socket receiver");
    _menu->set_code("sr");
}

SocketReceiver::~SocketReceiver()
{
    socket_.close();
    stop_and_join();
}

bool SocketReceiver::setup()
{
    info() << "SocketReceiver: Starting";
    return true;
}

void SocketReceiver::cleanup()
{
    return;
}

void SocketReceiver::loop(double, clock::time_point)
{
    if (!socket_.available()) return;

    std::vector<std::byte> buf = socket_.receive();
    if (buf.size() != 6) return;                      // ignore anything else
    
    for (size_t i = 0; i < buf.size(); ++i) {
        if (static_cast<int>(buf[i]) == 0) {
            std::cout << "Button " << i << " is pressed" << std::endl;
        }
    }
}
