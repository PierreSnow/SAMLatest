#include "epos.h"
#include "utils/log/log.h"
#include <chrono>
#include <iostream>

EPOS::EPOS()
    : _node_id(2)
{
    _last_message = CANopenEPOS::SDOMessage();
}

EPOS::~EPOS(){}

void EPOS::init(std::string can_name, uint8_t node_id)
{
    //if (system("ip link set can0 down") != 0) {
    //    std::cerr << "Failed to set CAN interface down." << std::endl;
    //}
//
    //if (system("ip link set can0 up type can bitrate 1000000") != 0) {
    //    std::cerr << "Failed to set CAN interface bitrate and bring it up." << std::endl;
    //}
    _can_socket = EPOSFactory::get(can_name);
    _node_id = node_id;

    int cnt = 0;
    bool success = 0;
    do {
        success = readStatusWord();
        cnt++;
    } while (success==0 && cnt <3);
    if (!success) {
        throw std::runtime_error("Impossible to join EPOS with node ID " + _node_id);
    }
}

bool EPOS::sendMessage(const CANopenEPOS::SDOMessage msg)
{
    bool success = false;
    _can_socket->send(msg);

    CANopenEPOS::SDOMessage ans{};
    int n = _can_socket->read(ans);
    std::cout << "Received SDO message from node " << static_cast<int>(ans.node_id()) << std::endl;
    std::cout << "n = " << n << std::endl;
    if (n == static_cast<int>(sizeof(struct can_frame))) {
        if (ans.function_code() == CANopenEPOS::Message::FunctionCode::SDOReceive) {
            if (ans.is_abort()) {
                std::cout << "Received SDO abort: " << std::endl;
                exit(0);
            } else {
                switch (msg.ccs()) {
                    case CANopenEPOS::SDOMessage::CCS::ReadObject : //If a read command was sent
                        if (ans.ccs() == CANopenEPOS::SDOMessage::CCS::ReadObject
                            && ans.node_id() == msg.node_id()
                            && ans.index() == msg.index()
                            && ans.subindex() == msg.subindex())
                        {
                            success = true;
                            _last_message = ans;
                        }
                        break;
                    case CANopenEPOS::SDOMessage::CCS::WriteObject : //If a write command was sent
                        if (ans.ccs() == CANopenEPOS::SDOMessage::CCS::WriteAnswer
                            && ans.node_id() == msg.node_id()
                            && ans.index() == msg.index()
                            && ans.subindex() == msg.subindex())
                        {
                            success = true;
                            _last_message = ans;
                        }
                        break;
                    default :
                        break;
                }
            }
        } else {
            std::cout << "Didn't receive a SDO answer" << std::endl;
        }
    } else {
        std::cout << "Received incomplete CAN frame" << std::endl;
        std::string err_msg = "Failed to send message: " + std::string(strerror(errno)) + " (n=" + std::to_string(n) + ")";
        std::cerr << err_msg << std::endl;
    }
    return success;
}

bool EPOS::sendNMT(const CANopenEPOS::NMTMessage msg)
{
    return _can_socket->send(msg);
}

bool EPOS::readStatusWord()
{
    auto fn = CANopenEPOS::SDOMessage::FunctionCode::SDOTransmit;
    return sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x40, 0x6041, 0x00, 0));
}

bool EPOS::writeControlWord(uint32_t value)
{
    auto fn = CANopenEPOS::SDOMessage::FunctionCode::SDOTransmit;
    return sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x22, 0x6040, 0x00, value));
}

bool EPOS::SetOperationMode(int8_t Mode)
{
    auto fn = CANopenEPOS::SDOMessage::FunctionCode::SDOTransmit;
    return sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x22, 0x6060, 0x00, Mode));
}

bool EPOS::GetOperationMode(int8_t & Mode)
{
    Mode = 0;
    auto fn = CANopenEPOS::SDOMessage::FunctionCode::SDOTransmit;
    if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x40, 0x6060, 0x00, 0)))
    {
        Mode = _last_message.valueAsInt32();
        return true;
    }
    return false;
}

bool EPOS::ResetDevice(){
    return sendNMT(CANopenEPOS::NMTMessage(CANopenEPOS::NMTMessage::Command::GoToResetNode, _node_id));
}

bool EPOS::SetState(State State){
    return writeControlWord(static_cast<uint32_t>(State));
}

bool EPOS::SetEnableState(){
    if (writeControlWord(0x06)) {
            auto t1 = std::chrono::steady_clock::now();
            while(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t1).count() < 1) {
                //just wait for 1ms
            }
        return SetState(State::EnableState);
    }
    return false;
}

bool EPOS::SetDisableState(){
    return SetState(State::DisableState);
}

bool EPOS::SetQuickStopState(){
    return SetState(State::QuickStopState);
}

bool EPOS::ClearFault()
{
    return writeControlWord(0x80);
}

bool EPOS::GetEnableState(bool & IsEnabled){
    if (readStatusWord()) {
        std::array<uint8_t,4> value = _last_message.valueAsArray();
        IsEnabled = (value[1] & 0b01101111)==0b00100111;
        return true;
    }
    return false;
}

bool EPOS::GetDisableState(bool & IsDisabled){
    if (readStatusWord()) {
        std::array<uint8_t,4> value = _last_message.valueAsArray();
        IsDisabled = (value[1] & 0b01101111)==0b00100011;
        return true;
    }
    return false;
}

bool EPOS::GetQuickStopState(bool & IsQuickStopped){
    if (readStatusWord()) {
        std::array<uint8_t,4> value = _last_message.valueAsArray();
        IsQuickStopped = (value[1] & 0b01101111)==0b00000111;
        return true;
    }
    return false;
}

bool EPOS::GetFaultState(bool & IsInFault){
    if (readStatusWord()) {
        std::array<uint8_t,4> value = _last_message.valueAsArray();
        IsInFault = static_cast<bool>(value[1] & 0b00001000);
        return true;
    }
    return false;
}

bool EPOS::GetNbOfDeviceError(uint8_t & NbDeviceError)
{
    NbDeviceError = 0;
    auto fn = CANopenEPOS::SDOMessage::FunctionCode::SDOTransmit;
    if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x40, 0x30D1, 0x00, 0)))
    {
        NbDeviceError = _last_message.valueAsUnsignedInt32();
        return true;
    }
    return false;
}

bool EPOS::GetDeviceErrorCode(uint8_t ErrorNumber, uint32_t & ErrorCode)
{
    if (ErrorNumber > 5) {
        std::cout<<"Only the last five errors are stored"<<std::endl;
    } else {
        auto fn = CANopenEPOS::SDOMessage::FunctionCode::SDOTransmit;
        if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x40, 0x1003, ErrorNumber, 0)))
        {
            ErrorCode = _last_message.valueAsUnsignedInt32();
            return true;
        }
    }
    return false;
}

bool EPOS::GetMovementState(int32_t & TargetReached)
{
    if (readStatusWord()) {
        std::array<uint8_t,4> value = _last_message.valueAsArray();
        TargetReached = static_cast<bool>(value[2] & 0b00000100);
        return true;
    }
    return false;
}

bool EPOS::GetPositionIs(int32_t & PositionIs){
    PositionIs = 0;
    auto fn = CANopenEPOS::SDOMessage::FunctionCode::SDOTransmit;
    if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x40, 0x6064, 0x00, 0)))
    {
        PositionIs = _last_message.valueAsInt32();
        return true;
    }
    return false;
}

bool EPOS::GetVelocityIs(int32_t & VelocityIs){
    VelocityIs = 0;
    auto fn = CANopenEPOS::SDOMessage::FunctionCode::SDOTransmit;
    if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x40, 0x606C, 0x00, 0)))
    {
        VelocityIs = _last_message.valueAsInt32();
        return true;
    }
    return false;
}

bool EPOS::GetVelocityIsAveraged(int32_t & VelocityIsAveraged){
    VelocityIsAveraged = 0;
    auto fn = CANopenEPOS::SDOMessage::FunctionCode::SDOTransmit;
    if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x40, 0x30D3, 0x01, 0)))
    {
        VelocityIsAveraged = _last_message.valueAsInt32();
        return true;
    }
    return false;
}

bool EPOS::GetCurrentIs(int32_t & CurrentIs){
    CurrentIs = 0;
    auto fn = CANopenEPOS::SDOMessage::FunctionCode::SDOTransmit;
    if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x40, 0x30D1, 0x02, 0)))
    {
        CurrentIs = _last_message.valueAsInt32();
        return true;
    }
    return false;
}

bool EPOS::GetCurrentIsAveraged(int32_t & CurrentIsAveraged){
    CurrentIsAveraged = 0;
    auto fn = CANopenEPOS::SDOMessage::FunctionCode::SDOTransmit;
    if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x40, 0x30D1, 0x01, 0)))
    {
        CurrentIsAveraged = _last_message.valueAsInt32();
        return true;
    }
    return false;
}

bool EPOS::WaitForTargetReached(uint32_t Timeout){
    auto t1 = std::chrono::steady_clock::now();
    bool TargetReached = false;
    auto t2 = std::chrono::steady_clock::now();
    auto dt = std::chrono::duration_cast<std::chrono::milliseconds>(t2-t1).count();

    while (dt<Timeout && TargetReached==false) {
        if (readStatusWord()) {
            std::array<uint8_t,4> value = _last_message.valueAsArray();
            TargetReached = static_cast<bool>(value[2] & 0b00000100);
        }
        t2 = std::chrono::steady_clock::now();
        dt = std::chrono::duration_cast<std::chrono::milliseconds>(t2-t1).count();
    }
    return true;
}

bool EPOS::ActivateProfilePositionMode()
{
    return SetOperationMode(0x01);
}

bool EPOS::SetPositionProfile(uint32_t ProfileVelocity, uint32_t ProfileAcceleration, uint32_t ProfileDeceleration)
{
    auto fn = CANopenEPOS::SDOMessage::FunctionCode::SDOTransmit;
    if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x22, 0x6081, 0x00, ProfileVelocity))) {
        if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x22, 0x6083, 0x00, ProfileAcceleration))) {
            return sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x22, 0x6084, 0x00, ProfileDeceleration));
        }
    }
    return false;
}

bool EPOS::GetPositionProfile(uint32_t & ProfileVelocity, uint32_t & ProfileAcceleration, uint32_t & ProfileDeceleration)
{
    ProfileVelocity = 0;
    ProfileAcceleration = 0;
    ProfileDeceleration = 0;
    auto fn = CANopenEPOS::SDOMessage::FunctionCode::SDOTransmit;
    if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x40, 0x6081, 0x00, 0))) {
        ProfileVelocity = _last_message.valueAsUnsignedInt32();
        if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x40, 0x6083, 0x00, 0))) {
            ProfileAcceleration = _last_message.valueAsUnsignedInt32();
            if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x40, 0x6084, 0x00, 0))) {
                ProfileDeceleration = _last_message.valueAsUnsignedInt32();
                return true;
            }
        }
    }
    return false;
}

bool EPOS::MoveToPosition(int32_t TargetPosition, bool Absolute, bool Immediately)
{
    auto fn = CANopenEPOS::SDOMessage::FunctionCode::SDOTransmit;
    if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x22, 0x607A, 0x00, TargetPosition))) {
        bool success;
        if (Absolute) //absolute position
        {
            if (Immediately) //start immediately
            {
                success = writeControlWord(0x003F);
            } else { //waits to end of last positioning
                success = writeControlWord(0x001F);
            }
        } else { //relative position
            if (Immediately) //start immediately
            {
                success = writeControlWord(0x007F);
            } else { //waits to end of last positioning
                success = writeControlWord(0x005F);
            }
        }
        if (success) {
            auto t1 = std::chrono::steady_clock::now();
            while(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t1).count() < 1) {
                //just wait for 1ms
            }
            //Toggle "New Setpoint" to start positioning
            return writeControlWord(0x000F);
        }
    }
    return false;
}

bool EPOS::GetTargetPosition(int32_t & TargetPosition)
{
    TargetPosition = 0;
    auto fn = CANopenEPOS::SDOMessage::FunctionCode::SDOTransmit;
    if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x40, 0x607A, 0x00, 0))) {
        TargetPosition= _last_message.valueAsInt32();
        return true;
    }
    return false;
}

bool EPOS::HaltPositionMovement()
{
    return writeControlWord(0x010F);
}

bool EPOS::ActivateProfileVelocityMode()
{
    return SetOperationMode(0x03);
}

bool EPOS::SetVelocityProfile(uint32_t ProfileAcceleration, uint32_t ProfileDeceleration)
{
    auto fn = CANopenEPOS::SDOMessage::FunctionCode::SDOTransmit;
    if (!sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x22, 0x6083, 0x00, ProfileAcceleration))) {
        return sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x22, 0x6084, 0x00, ProfileDeceleration));
    }
    return false;
}

bool EPOS::GetVelocityProfile(uint32_t & ProfileAcceleration, uint32_t & ProfileDeceleration)
{
    ProfileAcceleration = 0;
    ProfileDeceleration = 0;
    auto fn = CANopenEPOS::SDOMessage::FunctionCode::SDOTransmit;
    if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x40, 0x6083, 0x00, 0))) {
        ProfileAcceleration = _last_message.valueAsUnsignedInt32();
        if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x40, 0x6084, 0x00, 0))) {
            ProfileDeceleration = _last_message.valueAsUnsignedInt32();
            return true;
        }
    }
    return false;
}

bool EPOS::MoveWithVelocity(int32_t TargetVelocity)
{
    auto fn = CANopenEPOS::SDOMessage::FunctionCode::SDOTransmit;
    //Set target velocity
    if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x22, 0x60FF, 0x00, TargetVelocity))) {
        //Start move
        return writeControlWord(0x000F);
    }
    return false;
}

bool EPOS::GetTargetVelocity(int32_t & TargetVelocity)
{
    TargetVelocity = 0;
    auto fn = CANopenEPOS::SDOMessage::FunctionCode::SDOTransmit;
    if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x40, 0x60FF, 0x00, 0))) {
        TargetVelocity = _last_message.valueAsInt32();
        return true;
    }
    return false;
}

bool EPOS::HaltVelocityMovement()
{
    return writeControlWord(0x010F);
}

bool EPOS::ActivateHomingMode()
{
    return SetOperationMode(0x06);
}

bool EPOS::SetHomingParameter(uint32_t HomingAcceleration, uint32_t SpeedSwitch, uint32_t SpeedIndex, int32_t HomeOffset, uint32_t CurrentThreshold, int32_t HomePosition)
{
    auto fn = CANopenEPOS::SDOMessage::FunctionCode::SDOTransmit;
    if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x22, 0x609A, 0x00, HomingAcceleration))) {
        if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x22, 0x6099, 0x01, SpeedSwitch))) {
            if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x22, 0x6099, 0x02, SpeedIndex))) {
                if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x22, 0x30B1, 0x00, HomeOffset))) {
                    if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x22, 0x30B2, 0x00, CurrentThreshold))) {
                        return sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x22, 0x30B0, 0x00, HomePosition));
                    }
                }
            }
        }
    }
    return false;
}

bool EPOS::GetHomingParameter(uint32_t & HomingAcceleration, uint32_t & SpeedSwitch, uint32_t & SpeedIndex, int32_t & HomeOffset, uint32_t & CurrentThreshold, int32_t & HomePosition)
{
    HomingAcceleration = 0;
    SpeedSwitch = 0;
    SpeedIndex = 0;
    HomeOffset = 0;
    CurrentThreshold = 0;
    HomePosition = 0;
    auto fn = CANopenEPOS::SDOMessage::FunctionCode::SDOTransmit;
    if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x40, 0x609A, 0x00, 0))) {
        HomingAcceleration = _last_message.valueAsUnsignedInt32();
        if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x40, 0x6099, 0x01, 0))) {
            SpeedSwitch = _last_message.valueAsUnsignedInt32();
            if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x40, 0x6099, 0x02, 0))) {
                SpeedIndex = _last_message.valueAsUnsignedInt32();
                if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x40, 0x30B1, 0x00, 0))) {
                    HomeOffset = _last_message.valueAsInt32();
                    if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x40, 0x30B2, 0x00, 0))) {
                        CurrentThreshold = _last_message.valueAsUnsignedInt32();
                        if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x40, 0x30B0, 0x00, 0))) {
                            HomePosition = _last_message.valueAsInt32();
                            return true;
                        }
                    }
                }
            }
        }
    }
    return false;
}

bool EPOS::FindHome(int8_t HomingMethod)
{
    auto fn = CANopenEPOS::SDOMessage::FunctionCode::SDOTransmit;
    if (sendMessage(CANopenEPOS::SDOMessage(fn, _node_id, 0x22, 0x6098, 0x00, HomingMethod))) {
        if (writeControlWord(0x0006)) {
            if (writeControlWord(0x000F)) {
                return writeControlWord(0x001F);
            }
        }
    }
    return false;
}

bool EPOS::StopHoming()
{
    return writeControlWord(0x011F);
}

bool EPOS::DefinePosition(int32_t HomePosition)
{
    return FindHome(35);
}

bool EPOS::GetHomingState(bool & HomingAttained, bool & HomingError)
{
    if (readStatusWord()) {
        std::array<uint8_t,4> value = _last_message.valueAsArray();
        HomingAttained = static_cast<bool>(value[2] & 0b00010000);
        HomingError = static_cast<bool>(value[2] & 0b00100000);
        return true;
    }
    return false;
}

bool EPOS::WaitForHomingAttained(uint32_t Timeout)
{
    auto t1 = std::chrono::steady_clock::now();
    bool HomingAttained = false;
    auto t2 = std::chrono::steady_clock::now();
    auto dt = std::chrono::duration_cast<std::chrono::milliseconds>(t2-t1).count();

    while (dt<Timeout && HomingAttained==false) {
        if (readStatusWord()) {
            std::array<uint8_t,4> value = _last_message.valueAsArray();
            HomingAttained = static_cast<bool>(value[2] & 0b00010000);
        }
        t2 = std::chrono::steady_clock::now();
        dt = std::chrono::duration_cast<std::chrono::milliseconds>(t2-t1).count();
    }
    return true;
}