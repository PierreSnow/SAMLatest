#include "nmt.h"

namespace CANopenEPOS
{

NMTMessage::NMTMessage(const can_frame &other)
    : Message(other)
{
}

NMTMessage::NMTMessage(Command code, uint8_t node_id)
    : Message(0)
{
  data[0] = static_cast<uint8_t>(code);
  data[1] = node_id;
  CAN_FRAME_PAYLOAD_LENGTH = reserved_bytes();
}

std::size_t NMTMessage::reserved_bytes() const
{
  return 2;
}

} // namespace CANopen
