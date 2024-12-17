#ifndef _CANOPEN_MESSAGE_H_
#define _CANOPEN_MESSAGE_H_
#include <cstdint>
#include <linux/can.h>
#include <linux/version.h>
//#include <spdlog/spdlog.h>
#include <stdexcept>
#include <string>

#if LINUX_VERSION_CODE >= KERNEL_VERSION(5, 11, 0)
#define CAN_FRAME_PAYLOAD_LENGTH len
#else
#define CAN_FRAME_PAYLOAD_LENGTH can_dlc
#endif

namespace CANopen
{
class Message : public can_frame  //继承can.h中提供的can_frame类
{
public:
  enum class FunctionCode : uint32_t {
    NMT = 0,
    Emergency = 0x80,
    Sync = 0x80,
    TimeStamp = 0x100,
    PDO1Transmit = 0x180,
    PDO1Receive = 0x200,
    PDO2Transmit = 0x280,
    PDO2Receive = 0x300,
    PDO3Transmit = 0x380,
    PDO3Receive = 0x400,
    PDO4Transmit = 0x480,
    PDO4Receive = 0x500,
    SDOTransmit = 0x600,
    SDOReceive = 0x580,
    Heartbeat = 0x700
  };

  Message();
  Message(const can_frame &other);
  Message(uint32_t cob_id);
  Message(uint32_t cob_id, const uint8_t *payload, const std::size_t sz);
  virtual ~Message() = default;

  FunctionCode function_code() const;
  uint8_t node_id() const;
  virtual std::string to_string() const;


};

} // namespace CANopen

#endif // _CANOPEN_MESSAGE_H_
