#include "sdo.h"
#include <iomanip>
#include <sstream>
//#include <stdexcept>

namespace CANopen
{

SDOMessage::SDOMessage(const can_frame &other)
    : Message(other)
{
}

SDOMessage::SDOMessage(FunctionCode fn, uint8_t node_id, CCS spec, uint8_t n, uint8_t e, uint8_t s, uint16_t index, uint8_t subindex, uint32_t value)
{
  if (fn != FunctionCode::SDOReceive && fn != FunctionCode::SDOTransmit) {
    std::stringstream addr_hex;
    addr_hex << std::hex << static_cast<uint32_t>(fn);
    throw std::runtime_error("SDOMessage: wrong function code (0x" + addr_hex.str() + ")");
  }
  can_id = static_cast<uint32_t>(fn) + node_id;
  CAN_FRAME_PAYLOAD_LENGTH = CAN_MAX_DLC;
  if ((e & 0x01)!=1 && (s & 0x01)!=1)
  {
    n = 0;
  }
  data[0] = static_cast<uint8_t>((static_cast<uint8_t>(spec) & 0x03) << 5 | (n & 0x02) << 2 | (e & 0x01) << 1 | (s & 0x01));
  data[1] = static_cast<uint8_t>(index & 0xFF);
  data[2] = static_cast<uint8_t>(index >> 8);
  data[3] = subindex;
  data[4] = static_cast<uint8_t>(value & 0xFF);
  data[5] = static_cast<uint8_t>((value >> 8) & 0xFF);
  data[6] = static_cast<uint8_t>((value >> 16) & 0xFF);
  data[7] = static_cast<uint8_t>((value >> 24) & 0xFF);
}

SDOMessage::SDOMessage(FunctionCode fn, uint8_t node_id, uint8_t cs, uint16_t index, uint8_t subindex, uint32_t value)
{
  if (fn != FunctionCode::SDOReceive && fn != FunctionCode::SDOTransmit) {
    std::stringstream addr_hex;
    addr_hex << std::hex << static_cast<uint32_t>(fn);
    throw std::runtime_error("SDOMessage: wrong function code (0x" + addr_hex.str() + ")");
  }
  can_id = static_cast<uint32_t>(fn) + node_id;
  CAN_FRAME_PAYLOAD_LENGTH = CAN_MAX_DLC;
  data[0] = cs; //direct command specifier
  data[1] = static_cast<uint8_t>(index & 0xFF);
  data[2] = static_cast<uint8_t>(index >> 8);
  data[3] = subindex;
  data[4] = static_cast<uint8_t>(value & 0xFF);
  data[5] = static_cast<uint8_t>((value >> 8) & 0xFF);
  data[6] = static_cast<uint8_t>((value >> 16) & 0xFF);
  data[7] = static_cast<uint8_t>((value >> 24) & 0xFF);
}

SDOMessage::CCS SDOMessage::get_ccs()
{
  return static_cast<CCS>((data[0] >> 5) & 0x07);
}

uint8_t SDOMessage::get_n() const
{
  return (data[0] >> 2) & 0x03;
}

uint8_t SDOMessage::get_e() const
{
  return (data[0] >> 1) & 0x01;
}

uint8_t SDOMessage::get_s() const
{
  return data[0] & 0x01;
}

uint16_t SDOMessage::get_index() const
{
  return (data[2] << 8) | data[1];
}

uint8_t SDOMessage::get_subindex() const
{
  return data[3];
}

uint32_t SDOMessage::get_value() const
{
  uint32_t value;
  value = (data[7] << 24) | (data[6] << 16) | (data[5] << 8) | data[4];
  return value;
}

void SDOMessage::set_ccs(CCS ccs)
{
  data[0] &= ~0xe0;
  data[0] |= (static_cast<uint8_t>(ccs) & 0x07) << 5;
}

void SDOMessage::set_n(uint8_t n)
{
  data[0] &= ~0x1c;
  data[0] |= (n & 0x03) << 2;
}

void SDOMessage::set_e(uint8_t e)
{
  data[0] &= ~0x02;
  data[0] |= (e & 0x01) << 1;
}

void SDOMessage::set_s(uint8_t s)
{
  data[0] &= ~0x01;
  data[0] |= s & 0x01;
}

void SDOMessage::set_value(uint32_t value)
{
  data[4] = static_cast<uint8_t>(value & 0xFF);
  data[5] = static_cast<uint8_t>((value >> 8) & 0xFF);
  data[6] = static_cast<uint8_t>((value >> 16) & 0xFF);
  data[7] = static_cast<uint8_t>((value >> 24) & 0xFF);
}

bool SDOMessage::is_abort() const
{
  return data[0] == 0x80;
}

std::string SDOMessage::get_abort_message() const
{
  std::stringstream ss;
  if (is_abort()) {
    ss << "SDO aborted " << std::hex << get_index() << "/" << static_cast<unsigned int>(get_subindex()) << ": ";
    switch (get_value()) {
    case 0x06020000:
      ss << "Object does not exist in the object dictionary.";
      break;
    case 0x06040041:
      ss << "Object cannot be mapped to a PDO.";
      break;
    case 0x06070010:
      ss << "Data type does not match, length of service parameter does not match.";
      break;
    case 0x06090011:
      ss << "Sub-index does not exist.";
      break;
    case 0x06090030:
      ss << "Invalid value for parameter (download only).";
      break;
    case 0x06090031:
      ss << "Value of parameter written too high (download only).";
      break;
    case 0x06090032:
      ss << "Value of parameter written too low (download only).";
      break;
    case 0x08000000:
      ss << "General error.";
      break;
    case 0x08000022:
      ss << "Data cannot be transferred or stored to the application because of the present device state.";
            break;
    default:
      ss << "Unknown (" << std::setw(8) << std::setfill('0') << get_value() << ")";
      break;
    }
  }
  return ss.str();
}

} // namespace CANopen
