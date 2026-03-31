#include "socket.h"
#include <arpa/inet.h>
#include <iostream>
#include <netinet/in.h>
#include <stdexcept>
#include <sys/socket.h>
#include <unistd.h>
#include <string>
#include <cstring>

Socket::Socket()
    : _sock_fd(socket(AF_INET, SOCK_DGRAM, 0))
    , _new_fd(0)
{
    if (_sock_fd < 0) {
        throw std::runtime_error("Failed to create socket");
    }

    // SO_REUSEADDR: allows multiple sockets to bind the same port,
    // which is required for multicast (several clients on same machine).
    int reuse = 1;
    if (setsockopt(_sock_fd, SOL_SOCKET, SO_REUSEADDR,
                   &reuse, sizeof(reuse)) < 0) {
        std::cout << "Socket: SO_REUSEADDR failed errno=" << errno << std::endl;
    }
}

bool Socket::bind(std::string address, int port)
{
    struct sockaddr_in s;
    memset(&s, 0, sizeof(s));
    // inet_addr() already returns network byte order — do NOT wrap with htonl()
    s.sin_addr.s_addr = inet_addr(address.c_str());
    s.sin_family = AF_INET;
    s.sin_port   = htons(static_cast<in_port_t>(port));
    errno = 0;
    int r = ::bind(_sock_fd, reinterpret_cast<struct sockaddr*>(&s), sizeof(s));
    std::cout << address << ":" << std::to_string(port) << " bind=" << errno << std::endl;
    return r == 0;
}

bool Socket::joinMulticast(const std::string& multicastGroup,
                           const std::string& localInterface)
{
    struct ip_mreq mreq;
    memset(&mreq, 0, sizeof(mreq));

    // Multicast group address (e.g. 239.255.42.99)
    mreq.imr_multiaddr.s_addr = inet_addr(multicastGroup.c_str());

    // Local interface to receive multicast on
    // Use INADDR_ANY (0.0.0.0) to let the kernel pick the right NIC,
    // or specify the exact local IP (e.g. "10.0.0.1") for a specific NIC.
    mreq.imr_interface.s_addr = inet_addr(localInterface.c_str());

    errno = 0;
    int r = setsockopt(_sock_fd, IPPROTO_IP, IP_ADD_MEMBERSHIP,
                       &mreq, sizeof(mreq));
    if (r < 0) {
        std::cout << "Socket::joinMulticast " << multicastGroup
                  << " failed errno=" << errno << std::endl;
        return false;
    }
    std::cout << "Socket::joinMulticast " << multicastGroup
              << " on " << localInterface << " OK" << std::endl;
    return true;
}

bool Socket::available()
{
    return recv(_sock_fd, _buf, _buf_sz, MSG_DONTWAIT | MSG_PEEK) > 0;
}

std::vector<std::byte> Socket::receive()
{
    ssize_t n = ::recv(_sock_fd, _buf, _buf_sz, MSG_DONTWAIT);
    if (n > 0) {
        return std::vector<std::byte>(_buf, _buf + n);
    } else {
        return std::vector<std::byte>();
    }
}

std::vector<std::byte> Socket::receive(struct sockaddr& addr)
{
    socklen_t fromlen = sizeof(addr);
    ssize_t n = ::recvfrom(_sock_fd, _buf, _buf_sz, MSG_DONTWAIT,
                            &addr, &fromlen);
    if (n > 0) {
        return std::vector<std::byte>(_buf, _buf + n);
    } else {
        return std::vector<std::byte>();
    }
}

bool Socket::send(const char* message, size_t message_length,
                  const struct sockaddr_in dest_addr)
{
    errno = 0;
    ssize_t r = ::sendto(_sock_fd, message, message_length, 0,
                         (struct sockaddr*)&dest_addr, sizeof dest_addr);
    if (r < 0) {
        std::cout << "Socket::send failed errno=" << errno << std::endl;
    }
    return r >= 0;
}

bool Socket::close()
{
    ::shutdown(_sock_fd, 0);
    return ::close(_sock_fd) == 0;
}