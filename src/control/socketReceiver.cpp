#include "socketReceiver.h"
#include "utils/check_ptr.h"

SocketReceiver::SocketReceiver(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("socket_receiver", 0.02)
    , robot_(robot)
{
    int port = 45458;  // Bind UDP socket to listen on dedicated port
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
    return true;
}

void SocketReceiver::cleanup()
{
}

void SocketReceiver::loop(double, clock::time_point)
{
    if (socket_.available()) {
        std::vector<std::byte> buf = socket_.receive();
        if (buf.size() == 6) {
            // Should only receive six-byte packets from MKR1000
            for (std::byte b : buf) {
                std::cout << static_cast<int>(b) << "\t";
            }
            std::cout << std::endl;
        } else {
            std::cout << "Received " << buf.size() << " bytes instead of 6" << std::endl;
        }
    } else {
        std::cout << "No packet unavailable" << std::endl;
    }
}
