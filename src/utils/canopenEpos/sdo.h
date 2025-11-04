#ifndef _CANOPENEPOS_SDO_MESSAGE_H_
#define _CANOPENEPOS_SDO_MESSAGE_H_

#include "message.h"
#include <array>

namespace CANopenEPOS
{
class SDOMessage : public Message
{
public:
  enum class FunctionCode : uint32_t {
    SDOReceive= static_cast<uint32_t>(Message::FunctionCode::SDOReceive),
    SDOTransmit = static_cast<uint32_t>(Message::FunctionCode::SDOTransmit)
  };

  enum class Direction {
    Read,
    Write
  };

  enum class CCS : uint8_t { //client command specifier
    WriteObject= 1,
    ReadObject= 2,
    WriteAnswer = 3,
    AbortTransfer = 4
  };

  SDOMessage() = default;
  SDOMessage(const can_frame &other);
  SDOMessage(FunctionCode fn, uint8_t node_id, CCS spec, uint8_t n, uint8_t e, uint8_t s, uint16_t index, uint8_t subindex, uint32_t value);
  SDOMessage(FunctionCode fn, uint8_t node_id, uint8_t cs, uint16_t index, uint8_t subindex, uint32_t value);

  CCS ccs() const;
  uint8_t n() const;
  uint8_t e() const;
  uint8_t s() const;
  uint16_t index() const;
  uint8_t subindex() const;
  uint32_t valueAsUnsignedInt32() const;
  int32_t valueAsInt32() const;
  std::array<uint8_t,4> valueAsArray() const;

  void set_ccs(CCS ccs);
  void set_n(uint8_t n);
  void set_e(uint8_t e);
  void set_s(uint8_t s);
  void set_value(uint32_t value);

  bool is_abort() const;
  uint32_t get_abort_code() const;
  std::string get_abort_message() const;
};

} // namespace CANopen

#endif // _CANOPEN_SDO_MESSAGE_H_
