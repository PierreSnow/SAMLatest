#include "sdo.h"
#include <iomanip>
#include <sstream>
//#include <stdexcept>

namespace CANopenEPOS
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

SDOMessage::CCS SDOMessage::ccs() const
{
  return static_cast<CCS>((data[0] >> 5) & 0x07);
}

uint8_t SDOMessage::n() const
{
  return (data[0] >> 2) & 0x03;
}

uint8_t SDOMessage::e() const
{
  return (data[0] >> 1) & 0x01;
}

uint8_t SDOMessage::s() const
{
  return data[0] & 0x01;
}

uint16_t SDOMessage::index() const
{
  return (data[2] << 8) | data[1];
}

uint8_t SDOMessage::subindex() const
{
  return data[3];
}

uint32_t SDOMessage::valueAsUnsignedInt32() const
{
  uint32_t value;
  value = (data[7] << 24) | (data[6] << 16) | (data[5] << 8) | data[4];
  return value;
}

int32_t SDOMessage::valueAsInt32() const
{
  int32_t value;
  value = (data[7] << 24) | (data[6] << 16) | (data[5] << 8) | data[4];
  return value;
}

std::array<uint8_t,4> SDOMessage::valueAsArray() const
{
    std::array<uint8_t,4> value;
    for (int i=0 ; i<4; i++) {
        value[i] = data[i+4];
    }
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

// Prints the name of the CANopen communication error (abort codes).
// See 'EPOS4 Firmare Specification' or the CANopen Communication Profile CiA 301 for more details on the cause of the error.
std::string SDOMessage::get_abort_message() const 
{
  std::stringstream ss;
  if (is_abort()) {
    ss << "SDO aborted " << std::hex << index() << "/" << static_cast<unsigned int>(subindex()) << ": ";
    switch (valueAsUnsignedInt32()) {
    case 0x00000000:
      ss << "No error";
      break;
    case 0x05030000:
      ss << "Toggle error";
      break;
    case 0x05040000:
      ss << "SDO timeout";
      break;
    case 0x05040001:
      ss << "Command unknown";
      break;
    case 0x05040004:
      ss << "CRC error";
      break;
    case 0x06010000:
      ss << "Access error";
      break;
    case 0x06010001:
      ss << "Write only error";
      break;
    case 0x06010002:
      ss << "Read only error";
      break;
    case 0x06010003:
      ss << "Subindex cannot be written";
      break;
    case 0x06010004:
      ss << "SDO complete access not supported";
      break;
    case 0x06020000:
      ss << "Object does not exist error";
      break;      
    case 0x06040041:
      ss << "PDO mapping error";
      break;
    case 0x06040042:
      ss << "PDO length error";
      break;
    case 0x06040043:
      ss << "General parameter error";
      break; 
    case 0x06040047:
      ss << "General internal compatibility error";
      break;
    case 0x06060000:
      ss << "Hardware error";
      break;    
    case 0x06070010:
      ss << "Service parameter error";
      break;
    case 0x06070013:
      ss << "Service parameter too short error";
      break;
    case 0x06090011:
      ss << "Sub-index error";
      break;
    case 0x06090030:
      ss << "Value range error";
      break;
    case 0x08000000:
      ss << "General error";
      break;
    case 0x08000020:
      ss << "Transfer or store error";
      break;
    case 0x08000022:
      ss << "Wrong device state error";
      break;
    case 0x0F00FFBE:
      ss << "Password error";
      break;
    case 0x0F00FFBF:
      ss << "Illegal command error";
      break;
    case 0x0F00FFC0:
      ss << "Wrong NMT state error";
      break;
    default:
      ss << "Unknown (" << std::setw(8) << std::setfill('0') << valueAsUnsignedInt32() << ")";
      break;
    }
  }
  return ss.str();
}

} // namespace CANopen
