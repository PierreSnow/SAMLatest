#ifndef _CANOPEN_EPOS_NMT_MESSAGE_H_
#define _CANOPEN_EPOS_NMT_MESSAGE_H_

#include "message.h"

namespace CANopenEPOS
{
class NMTMessage : public Message
{
public:
  enum class Command : uint8_t {
    GoToOperational = 0x01,
    GoToStopped = 0x02,
    GoToPreOperational = 0x80,
    GoToResetNode = 0x81,
    GoToResetCommunication = 0x82
  };

  enum class State : uint8_t {
    Initialising = 0x00,
    Stopped = 0x04,
    Operational = 0x05,
    PreOperational = 0x7f,
  };

  NMTMessage() = default;
  NMTMessage(const can_frame &other);
  NMTMessage(Command code, uint8_t node_id);

protected:
  virtual std::size_t reserved_bytes() const;
};

} // namespace CANopen

#endif // _CANOPEN_NMT_MESSAGE_H_
