#include "socket.h"
#include <linux/can/raw.h>
#include <net/if.h>
#include <iostream>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <fcntl.h>

namespace CANopen
{
	Socket::Socket()
		: ifname_("can0")
	{
		if ((socket_fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW)) < 0)
		{
			std::cout << "Error while opening socket: " << strerror(errno) << std::endl;
			throw std::runtime_error("Error while opening socket");
		}

		if (fcntl(socket_fd_, F_SETFL, O_NONBLOCK) < 0)
		{
			std::cout << "Failed to set socket non-blocking" << std::endl;
		}
	}

	Socket::~Socket()
	{
	}

	int Socket::close()
	{
		if (::close(socket_fd_) < 0)
		{
			std::cout << "Problem at close" << std::endl;
			return 1;
		}
		else
		{
			std::cout << "closing" << std::endl;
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
		struct ifreq ifr;
		strcpy(ifr.ifr_name, ifname_.c_str());
		if (ioctl(socket_fd_, SIOCGIFINDEX, &ifr) < 0)
		{
			std::cout << "Failed to determine the interface index: " << strerror(errno) << std::endl;
			return -errno;
		}
		else
		{
			struct sockaddr_can addr;
			addr.can_family = AF_CAN;
			addr.can_ifindex = ifr.ifr_ifindex;

			if (::bind(socket_fd_, (struct sockaddr *)&addr, sizeof(addr)) < 0)
			{
				std::cout << "Failed to bind socket: " << strerror(errno) << std::endl;
				return -errno;
			}
		}
		return 0;
	}

	int Socket::send()
	{
		struct can_frame frame;
		frame.can_id = 0x602;
		frame.can_dlc = 8;
		frame.data[0] = 0x22;
		frame.data[1] = 0x33;
		frame.data[2] = 0xA2;
		frame.data[3] = 0x01;
		frame.data[4] = 0x10;
		frame.data[5] = 0x27;
		frame.data[6] = 0x00;
		frame.data[7] = 0x00;

		int32_t n = -1;
		//std::unique_lock lock(socket_mutex_);
		n = write(socket_fd_, &frame, sizeof(struct can_frame));
		std::cout << n << std::endl;
		std::cout << static_cast<ssize_t>(sizeof(struct can_frame)) << std::endl;

		if (n < static_cast<ssize_t>(sizeof(struct can_frame)))
		{
			std::string err_msg = "Failed to send message: " + std::string(strerror(errno)) + " (n=" + std::to_string(n) + ")";
			std::cout << err_msg << std::endl;
			throw std::runtime_error(err_msg);
		}
		else
		{
			std::cout << "envoi ok" << std::endl;
		}
		return 0;
	}

} // namespace CANopen
