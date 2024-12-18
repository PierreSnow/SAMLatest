#include "message.h"
#include <iomanip>
#include <sstream>
#include <string.h>

namespace CANopen
{

Message::Message()
{
  can_id = 0;
  memset(data, 0, 8);
}

Message::Message(const can_frame &other)
    : can_frame(other)
{
}

Message::Message(uint32_t cob_id)
    : Message()
{
  can_id = cob_id;
}

Message::Message(uint32_t cob_id, const uint8_t *payload, const std::size_t sz)
    : Message(cob_id)
{
  if (sz > 8) {
    throw std::runtime_error("Payload is too large");
  }
  can_dlc = 8;  // 这个不加会出问题
  memcpy(data, payload, sz);
}

Message::FunctionCode Message::function_code() const
{
  return static_cast<FunctionCode>(can_id & 0xff80);
}

uint8_t Message::node_id() const
{
  return can_id & 0x7f;
}

std::string Message::to_string() const
{
  std::stringstream ss;
  ss << "[0x" << std::setfill('0') << std::setw(3) << std::hex << static_cast<uint32_t>(function_code()) << "]";
  ss << " [0x" << std::setfill('0') << std::setw(2) << std::hex << static_cast<unsigned int>(node_id()) << "]";
  ss << " [" << static_cast<unsigned int>(CAN_FRAME_PAYLOAD_LENGTH) << "]";
  if (CAN_FRAME_PAYLOAD_LENGTH > 0) {
    ss << " [0x";
    for (std::size_t i = 0; i < CAN_FRAME_PAYLOAD_LENGTH; ++i) {
      ss << " " << std::setfill('0') << std::setw(2) << std::hex << static_cast<unsigned int>(data[i]);
    }
    ss << "]";
  }
  return ss.str();
}

} // namespace CANopen
