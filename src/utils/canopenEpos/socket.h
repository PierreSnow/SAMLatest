#ifndef _CANOPENEPOS_SOCKET_H_
#define _CANOPENEPOS_SOCKET_H_

#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include "utils/canopenEpos/message.h"

namespace CANopenEPOS
{

class Socket
{

public:
  Socket(std::string can_name);
  ~Socket();

  void set_filter(uint32_t can_id, uint32_t can_filter);
  int bind();
  int close();
  int read(Message & ans);
  bool send(CANopenEPOS::Message msg);

private:
  int socket_fd_; //file descriptor
  std::mutex socket_mutex_;

  std::string ifname_; // CAN interface name

  bool receive_thread_condition_;
  std::thread receive_thread_;
};
} // namespace CANopen

#endif // _CANOPEN_SOCKET_H_