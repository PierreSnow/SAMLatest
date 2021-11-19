#ifndef _CANOPEN_SOCKET_H_
#define _CANOPEN_SOCKET_H_

#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace CANopen
{

class Socket
{

public:
  Socket();
  ~Socket();

  void set_filter(uint32_t can_id, uint32_t can_filter);
  int bind();
  int send();
  int close();

private:
  int socket_fd_; //Can socket
  //std::mutex socket_mutex_;
  //std::mutex socket_cv_mutex_;
  //std::condition_variable socket_cv_;

  std::string ifname_; // CAN interface name

  bool receive_thread_condition_;
  std::thread receive_thread_;
};
} // namespace CANopen

#endif // _CANOPEN_SOCKET_H_
