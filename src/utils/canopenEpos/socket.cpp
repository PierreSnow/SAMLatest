#include "socket.h"
#include <linux/can/raw.h>
#include <net/if.h>
#include <iostream>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <fcntl.h>
#include "utils/log/log.h"

namespace CANopenEPOS
{
	Socket::Socket(std::string can_name)
		: ifname_(can_name)
	{
		if ((socket_fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW)) < 0)
		{
			std::cout << "Error while opening socket: " << strerror(errno) << std::endl;
			throw std::runtime_error("Error while opening socket");
		}

        struct timeval timeout;
        timeout.tv_sec = 0;
        timeout.tv_usec = 500000;
        if (setsockopt (socket_fd_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof timeout) < 0)
            std::cout << "Failed to set timeout" << std::endl;

		/*if (fcntl(socket_fd_, F_SETFL, O_NONBLOCK) < 0)
		{
			std::cout << "Failed to set socket non-blocking" << std::endl;
		}*/
	}

	Socket::~Socket()
	{
		close();
	}

	int Socket::close()
	{
		if (::close(socket_fd_) < 0)
		{
			std::cout << "Problem when closing can socket" << std::endl;
			return 1;
		}
		else
		{
			return 0;
		}
	}

	void Socket::set_filter(uint32_t can_id, uint32_t can_filter)
	{
		struct can_filter rfilter[1];

		rfilter[0].can_id = can_id;
		rfilter[0].can_mask = can_filter;
		setsockopt(socket_fd_, SOL_CAN_RAW, CAN_RAW_FILTER, &rfilter, sizeof(rfilter));
	};

	int Socket::bind()
	{
		std::cout << "start bind" << std::endl;
		struct ifreq ifr;
		strcpy(ifr.ifr_name, ifname_.c_str());
		std::cout << ioctl(socket_fd_, SIOCGIFINDEX, &ifr) << std::endl;
		if (ioctl(socket_fd_, SIOCGIFINDEX, &ifr) < 0)
		{
			std::cout << "CAN - Failed to determine the interface index: " << strerror(errno) << std::endl;
			return -errno;
		}
		else
		{
			struct sockaddr_can addr;
			addr.can_family = AF_CAN;
			addr.can_ifindex = ifr.ifr_ifindex;

			std::cout << "CAN - The interface index is here : " << addr.can_ifindex << std::endl;

			if (int ret = ::bind(socket_fd_, (struct sockaddr *)&addr, sizeof(addr)) < 0)
			{
				std::cout << "CAN - not working bind" << std::endl;
				int err = errno;
				std::cout << "Failed to bind socket: " << strerror(errno) << " (errno=" << err << ")" << std::endl;
				return -errno;
			}
			std::cout << "bind success" << std::endl;
		}
		std::cout << "bind success" << std::endl;
		return 0;
	}

	bool Socket::send(CANopenEPOS::Message msg)
	{
		struct can_frame cf = msg;
		int32_t n = -1;
		//std::unique_lock lock(socket_mutex_);
		n = write(socket_fd_, &cf , sizeof(struct can_frame));

		if (n < static_cast<ssize_t>(sizeof(struct can_frame)))
		{
			std::string err_msg = "Failed to send message: " + std::string(strerror(errno)) + " (n=" + std::to_string(n) + ")";
			debug(err_msg);
			throw std::runtime_error(err_msg);
		}
		return 0;
	}

    int Socket::read(Message & ans)
	{
		int nbytes;
		struct can_frame frame;

		nbytes = ::read(socket_fd_, &frame, sizeof(struct can_frame));

        if (nbytes > 0 && nbytes < static_cast<int>(sizeof(struct can_frame))) {
            debug("CANopen::Socket::receive: incomplete CAN frame");
        } else if (nbytes > 0) {
            ans = frame;
            info("Received: " + ans.to_string());
        }
        return nbytes;
	}

} // namespace CANopen