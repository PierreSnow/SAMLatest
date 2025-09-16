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

namespace CANopen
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
		struct ifreq ifr;
		strcpy(ifr.ifr_name, "can0");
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

			if (::bind(socket_fd_, (struct sockaddr *)&addr, sizeof(addr)) < 0)
			{
				std::cout << "Failed to bind socket: " << strerror(errno) << std::endl;
				return -errno;
			}
		}
		return 0;
	}

	bool Socket::send(CANopen::Message msg)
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
		if (nbytes > 0) 
		
		{
			if (nbytes < static_cast<int>(sizeof(struct can_frame))) 
			
			{
				std::cout << "[DEBUG]: CANopen::Socket::receive: incomplete CAN frame" << std::endl;
			} 
			
			else 
			
			{
				// Assuming Message can be assigned a full frame or requires specific data extraction
				uint32_t can_id = frame.can_id & CAN_SFF_MASK; // Use CAN_SFF_MASK for standard frames
				//std::cout << "Received: " << std::hex << can_id << std::endl; 

				//if (frame.data[0] == 0x92) 
				//{
					// 反馈MultiAngle
					//if (frame.data[7] == 0xFF)
					//{ 
						//int32_t combined_value_1 = ((~frame.data[3]& 0xFF)<< 16)| ((~frame.data[2]& 0xFF)<< 8)| (~frame.data[1]& 0xFF); // 定义一个变量来存储 combined_value 的十进制表示 
						// std::cout << "Master Angle Position: " << std::dec << -combined_value_1 << std::endl;
						//return -combined_value_1;
					//}
					//else
					//{
						//int32_t combined_value_1 = ((frame.data[3])<< 16)| ((frame.data[2])<< 8)| (frame.data[1]); // 定义一个变量来存储 combined_value 的十进制表示 
						// std::cout << "Master Angle Position: " << std::dec << combined_value_1 << std::endl;
						//return combined_value_1;						
					//}
				//} 
				if (frame.data[0] == 0xA2)
				{
					//int32_t combined_value_1 =((frame.data[7])<< 8)| (frame.data[6]); // 定义一个变量来存储 combined_value 的十进制表示 
					//int32_t combined_value_2 =((frame.data[5])<< 8)| (frame.data[4]);
					//int32_t combined_value = ((frame.data[7])<< 24)|((frame.data[6])<< 16)|((frame.data[5])<< 8)| ((frame.data[4]))| (frame.data[1]);
					int32_t combined_value = ((frame.data[7])<< 24)|((frame.data[6])<< 16)|((frame.data[5])<< 8)| ((frame.data[4]))| (frame.data[1]);
					return combined_value; 

				}	
				
				if (frame.data[0] == 0x9C)
				{
					//int32_t combined_value_1 =((frame.data[7])<< 8)| (frame.data[6]); // 定义一个变量来存储 combined_value 的十进制表示 
					//int32_t combined_value_2 =((frame.data[5])<< 8)| (frame.data[4]);
					//int32_t combined_value = ((frame.data[7])<< 24)|((frame.data[6])<< 16)|((frame.data[5])<< 8)| ((frame.data[4]))| (frame.data[1]);
					//int32_t combined_value = ((frame.data[7])<< 24)|((frame.data[6])<< 16)|((frame.data[3])<< 8)| ((frame.data[2]));
					int32_t combined_value = ((frame.data[7])<< 24)|((frame.data[6])<< 16)|((frame.data[5])<< 8)| ((frame.data[4]));
					return combined_value; 

				}	

				if (frame.data[0] == 0xA1)
				{
					//int32_t combined_value_1 =((frame.data[7])<< 8)| (frame.data[6]); // 定义一个变量来存储 combined_value 的十进制表示 
					int32_t combined_value =((frame.data[3])<< 8)| (frame.data[2]);
					//int32_t combined_value = ((frame.data[7])<< 24)|((frame.data[6])<< 16)|((frame.data[5])<< 8)| ((frame.data[4]))| (frame.data[1]);
					//int32_t combined_value = ((frame.data[3])<< 24)| ((frame.data[2])<< 16)| ((frame.data[5])<< 8)| ((frame.data[4]))|(frame.data[1]);

					return combined_value; 

				}		
				
				if (frame.data[0] == 0x8C)
				{
					//int32_t combined_value_1 =((frame.data[7])<< 8)| (frame.data[6]); // 定义一个变量来存储 combined_value 的十进制表示 
					int32_t combined_value = frame.data[1];
					//int32_t combined_value = ((frame.data[7])<< 24)|((frame.data[6])<< 16)|((frame.data[5])<< 8)| ((frame.data[4]))| (frame.data[1]);
					//int32_t combined_value = ((frame.data[3])<< 24)| ((frame.data[2])<< 16)| ((frame.data[5])<< 8)| ((frame.data[4]))|(frame.data[1]);

					return combined_value; 

				}					
				/* 反馈电流数据 Torque current set to be 100 已验证OK
				uint16_t combined_value_1 = (frame.data[3] << 8) | frame.data[2]; // 定义一个变量来存储 combined_value 的十进制表示 
				int decimal_value_1 = static_cast<int>(combined_value_1);
    			std::cout << "Torque Current: " << std::dec << decimal_value_1 << std::endl;
				
				// 反馈速度数据 已验证OK
				uint16_t combined_value_2 = (frame.data[5] << 8) | frame.data[4]; // 定义一个变量来存储 combined_value 的十进制表示 
				int decimal_value_2 = static_cast<int>(combined_value_2);
				std::cout << "Motor speed: " << std::dec << decimal_value_2 << std::endl;

				// 反馈编码器数据 已验证OK
				uint16_t combined_value_3 = (frame.data[7] << 8) | frame.data[6]; // 定义一个变量来存储 combined_value 的十进制表示 
				int decimal_value_3 = static_cast<int>(combined_value_3);
				std::cout << "Encoder: " << std::dec << decimal_value_3 << std::endl;*/
		
			}
		} 
		else 
		{
			std::cout << "Error reading from CAN socket" << std::endl;
		}
		return nbytes;
	}

} // namespace CANopen