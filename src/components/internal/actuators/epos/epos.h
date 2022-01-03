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

class EPOS {
public:

  enum class State: uint32_t {
    EnableState = 0x0F,
    DisableState = 0x00,
    QuickStopState = 0x02,
  };

    EPOS();
    virtual ~EPOS();
    void init(std::string can_name, uint8_t node_id);
    inline uint8_t node_id(){return _node_id;};

    //Functions return nonzero if successful, otherwise "0"

    //Operation Mode
    bool SetOperationMode(int8_t Mode);
    bool GetOperationMode(int8_t & Mode);

    //State Machine
    bool ResetDevice();
    bool SetState(State State);
    bool SetEnableState();
    bool SetDisableState();
    bool SetQuickStopState();
    bool ClearFault();
    bool GetEnableState(bool & IsEnabled);
    bool GetDisableState(bool & IsDisabled);
    bool GetQuickStopState(bool & IsQuickStopped);
    bool GetFaultState(bool & IsInFault);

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
    static std::shared_ptr<CANopen::Socket> _can_socket;
    uint8_t _node_id;
    CANopen::SDOMessage _last_message;

    bool sendMessage(const CANopen::SDOMessage msg);
    bool sendNMT(const CANopen::NMTMessage msg);
    bool readStatusWord();
    bool writeControlWord(uint32_t value);
};

#endif // EPOS_H