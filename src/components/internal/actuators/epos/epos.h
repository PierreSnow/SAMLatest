#ifndef EPOS_H
#define EPOS_H

#include "utils/interfaces/menu_user.h"
#include "utils/canopen/socket.h"
#include "utils/canopen/sdo.h"
#include "utils/canopen/nmt.h"
#include <string.h>

#ifndef MMC_SUCCESS
    #define MMC_SUCCESS 0
#endif

#ifndef MMC_FAILED
    #define MMC_FAILED 1
#endif

class EPOS : public MenuUser {
public:
    EPOS(std::string name, std::string portName, unsigned short nodeId);
    virtual ~EPOS();
    void LogError(std::string functionName, int p_lResult, unsigned int p_ulErrorCode);
    int OpenDevice();
    int CloseDevice();
    int move_to(long targetPosition, bool absolute=false, bool immediately=true);
    int set_velocity(long targetVelocity);
    int PrintAvailableInterfaces();
    int PrintAvailablePorts(char* p_pInterfaceNameSel);
    int stop();
    int PrepareDemo(unsigned int* eErrorCode);
    void GetBaudRate();
    void sendmessage();

    //Functions return nonzero if successful, otherwise "0"

    //Operation Mode
    bool SetOperationMode(int8_t Mode);
    bool GetOperationMode(int8_t & Mode);

    //State Machine
    bool ResetDevice();
    bool SetState(uint16_t State);
    bool SetEnableState();
    bool SetDisableState();
    bool SetQuickStopState();
    bool ClearFault();
    bool GetState(uint16_t & State);
    bool GetEnableState(bool & IsEnabled);
    bool GetDisableState(bool & IsDisabled);
    bool GetQuickStopState(bool & IsDisabled);
    bool GetFaultState(bool & IsDisabled);

   //Error Handling
    bool GetNbOfDeviceError(uint8_t & NbDeviceError);
    bool GetDeviceErrorCode(uint8_t ErrorNumber, uint32_t & ErrorCode);

    //Motion Info
    bool GetMovementState(int32_t & TargetReached);
    bool GetPositionIs(int32_t & PositionIs);
    bool GetVelocityIs(int32_t & VelocityIs);
    bool GetVelocityIsAveraged(int32_t & VelocityIsAveraged);
    bool GetCurrentIs(int32_t & CurrentIs);
    bool GetCurrentIsAveraged(int32_t & CurrentIsAveraged);
    bool WaitForTargetReached(uint32_t Timeout);

    //Profile Position Mode
    bool ActivateProfilePositionMode();
    bool SetPositionProfile(uint32_t ProfileVelocity, uint32_t ProfileAcceleration, uint32_t ProfileDEceleration);
    bool GetPositionProfile(uint32_t & ProfileVelocity, uint32_t & ProfileAcceleration, uint32_t & ProfileDEceleration);
    bool MoveToPosition(int32_t TargetPosition, bool Absolute, bool Immediately=true);
    bool GetTargetPosition(int32_t & TargetPosition);
    bool HaltPositionMovement();

    //Profile Velocity Mode
    bool ActivateProfileVelocityMode();
    bool SetVelocityProfile(uint32_t ProfileAcceleration, uint32_t ProfileDEceleration);
    bool GetVelocityProfile(uint32_t & ProfileAcceleration, uint32_t & ProfileDEceleration);
    bool MoveWithVelocity(int32_t TargetVelocity);
    bool GetTargetVelocity(int32_t & TargetVelocity);
    bool HaltVelocityMovement();

    //Homing Mode
    bool ActivateHomingMode();
    bool SetHomingParameter(uint32_t HomingAcceleration, uint32_t SpeedSwitch, uint32_t SpeedIndex, int32_t HomeOffset, uint32_t CurrentThreshold, int32_t HomePosition);
    bool GetHomingParameter(uint32_t & HomingAcceleration, uint32_t & SpeedSwitch, uint32_t & SpeedIndex, int32_t & HomeOffset, uint32_t & CurrentThreshold, int32_t & HomePosition);
    bool FindHome(int8_t HomingMethod);
    bool StopHoming();
    bool DefinePosition(int32_t HomePosition);
    bool GetHomingState(bool & HomingAttained, bool & HomingError);
    bool WaitForHomingAttained(uint32_t Timeout);

protected:
    virtual void on_exit(){};

private:
// A enlever ensuite
    std::string _name;
    void* _keyHandle = 0;
    unsigned short _usNodeId;
    std::string _deviceName;
    std::string _protocolStackName;
    std::string _interfaceName;
    std::string _portName;
    unsigned int _baudrate = 0;

    CANopen::Socket _can;

    std::shared_ptr<CANopen::Socket> _can_socket;
    uint8_t _node_id;
    CANopen::SDOMessage _last_message;

    bool sendMessage(const CANopen::SDOMessage msg);
    bool sendNMT(const CANopen::NMTMessage msg);
    bool readStatusWord();
    bool writeControlWord(uint32_t value);
};

#endif // EPOS_H