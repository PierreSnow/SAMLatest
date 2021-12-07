#include "epos.h"
#include <iostream>
#include <libeposcmd/Definition.h>
#include "utils/log/log.h"

EPOS::EPOS(std::string name, std::string portName, unsigned short nodeId)
    : MenuUser("", "", [this]() { on_exit(); })
    , _name(name)
    , _usNodeId(2)
    , _deviceName("EPOS4")
    , _protocolStackName("CANopen") //MAXON_RS232, CANopen ou MAXON SERIAL V2
    , _interfaceName("CAN_mcp251x 0") //RS232, USB, CAN_ixx_usb, CAN_kvaser_usb 0, etc.
    , _portName("CAN0") //COM1, USB0, CAN0, etc.
    , _baudrate(500000)
{
    _last_message = CANopen::Message();
    _menu->set_description("EPOS4 "+ name);
    _menu->set_code(name);

    /*if(OpenDevice() == MMC_SUCCESS) {
        _menu->add_item("s", "Stop", [this](std::string) { stop(); });
        _menu->add_item("g", "Go to", [this](std::string args) {if (args.length() > 0) move_to(std::stol(args)); });
        _menu->add_item("v", "Set velocity (deg/s)", [this](std::string args) {if (args.length() > 0) set_velocity(std::stol(args)); });
    } else {
        std::cout<<"Unable to open EPOS device"<< std::endl;
    }*/
    _can.bind();

    _menu->add_item("l", "List available interfaces", [this](std::string) { PrintAvailableInterfaces(); });
    _menu->add_item("b", "Get available baudrates", [this](std::string) {GetBaudRate();});
    _menu->add_item("s", "send", [this](std::string) {sendmessage();});
}

EPOS::~EPOS(){}

void EPOS::LogError(std::string functionName, int p_lResult, unsigned int p_ulErrorCode)
{
    std::cerr << _name << ": " << functionName << " failed (result=" << p_lResult << ", errorCode=0x" << std::hex << p_ulErrorCode << ")"<< std::endl;
}

void EPOS::sendmessage(){
    std::cout << "test début" << std::endl;
    _can.send();
    std::cout << "test fin" << std::endl;
    //_can.read();
    //std::cout << "fin" << std::endl;
}

int EPOS::OpenDevice()
{
    int lResult = MMC_FAILED;
    unsigned int errorCode;

    char* pDeviceName = new char[255];
    char* pProtocolStackName = new char[255];
    char* pInterfaceName = new char[255];
    char* pPortName = new char[255];

    strcpy(pDeviceName, _deviceName.c_str());
    strcpy(pProtocolStackName, _protocolStackName.c_str());
    strcpy(pInterfaceName, _interfaceName.c_str());
    strcpy(pPortName, _portName.c_str());

    _keyHandle = VCS_OpenDevice(pDeviceName, pProtocolStackName, pInterfaceName, pPortName, &errorCode);

    if(_keyHandle!=nullptr && errorCode == 0)
    {
        unsigned int lBaudrate = 0;
        unsigned int lTimeout = 0;

        if(VCS_GetProtocolStackSettings(_keyHandle, &lBaudrate, &lTimeout, &errorCode)!=0)
        {
            if(VCS_SetProtocolStackSettings(_keyHandle, _baudrate, lTimeout, &errorCode)!=0)
            {
                if(VCS_GetProtocolStackSettings(_keyHandle, &lBaudrate, &lTimeout, &errorCode)!=0)
                {
                    if(_baudrate==lBaudrate)
                    {
                        lResult = MMC_SUCCESS;
                    }
                }
            }
        }
    }
    else
    {
        _keyHandle = nullptr;
    }

    delete []pDeviceName;
    delete []pProtocolStackName;
    delete []pInterfaceName;
    delete []pPortName;

    return lResult;
}

int EPOS::CloseDevice()
{
    int lResult = MMC_SUCCESS;

    unsigned int errorCode = 0;

    if(VCS_SetDisableState(_keyHandle, _usNodeId, &errorCode) == 0)
    {
        LogError("VCS_SetDisableState", lResult, errorCode);
        lResult = MMC_FAILED;
    } else {
        if(VCS_CloseDevice(_keyHandle, &errorCode)==0 || errorCode != 0)
        {
            lResult = MMC_FAILED;
        }
    }

    return lResult;
    //return _can.close();
    return 1;
}

int EPOS::move_to(long targetPosition, bool absolute, bool immediately)
{
    int lResult = MMC_SUCCESS;
    unsigned int p_rlErrorCode=0;

    if((lResult = PrepareDemo(&p_rlErrorCode))!=MMC_SUCCESS)
	{
		LogError("PrepareDemo", lResult, p_rlErrorCode);
		return lResult;
	}

    std::cout << "set profile position mode, node = " << _usNodeId << std::endl;

    if(VCS_ActivateProfilePositionMode(_keyHandle, _usNodeId, &p_rlErrorCode) == 0)
    {
        LogError("VCS_ActivateProfilePositionMode", lResult, p_rlErrorCode);
        lResult = MMC_FAILED;
    }
    else
    {
        if (targetPosition != -1) {
            std::cout << "Moving to position = " << targetPosition << std::endl;

            if(VCS_MoveToPosition(_keyHandle, _usNodeId, targetPosition, absolute, immediately, &p_rlErrorCode) == 0)
            {
                LogError("VCS_MoveToPosition", lResult, p_rlErrorCode);
                lResult = MMC_FAILED;
            }

        }
    }

    return lResult;
}

int EPOS::set_velocity(long targetVelocity)
{
    int lResult = MMC_SUCCESS;
    unsigned int p_rlErrorCode = 0;

    if((lResult = PrepareDemo(&p_rlErrorCode))!=MMC_SUCCESS)
	{
		LogError("PrepareDemo", lResult, p_rlErrorCode);
		return lResult;
	}

    std::cout << "set profile velocity mode, node = " << _usNodeId << std::endl;

    if(VCS_ActivateProfileVelocityMode(_keyHandle, _usNodeId, &p_rlErrorCode) == 0)
    {
        LogError("VCS_ActivateProfileVelocityMode", lResult, p_rlErrorCode);
        lResult = MMC_FAILED;
    }
    else
    {
        std::cout << "Moving with target velocity = " << targetVelocity << std::endl;

        if(VCS_MoveWithVelocity(_keyHandle, _usNodeId, targetVelocity, &p_rlErrorCode) == 0)
        {
            lResult = MMC_FAILED;
            LogError("VCS_MoveWithVelocity", lResult, p_rlErrorCode);
        }
    }

    return lResult;
}

int EPOS::PrintAvailableInterfaces()
{
	int lResult = MMC_FAILED;
	int lStartOfSelection = 1;
	int lMaxStrSize = 255;
	char* pInterfaceNameSel = new char[lMaxStrSize];
	int lEndOfSelection = 0;
	unsigned int ulErrorCode = 0;

	do
	{
		if(!VCS_GetInterfaceNameSelection((char*)_deviceName.c_str(), (char*)_protocolStackName.c_str(), lStartOfSelection, pInterfaceNameSel, lMaxStrSize, &lEndOfSelection, &ulErrorCode))
		{
			lResult = MMC_FAILED;
			LogError("GetInterfaceNameSelection", lResult, ulErrorCode);
			break;
		}
		else
		{
			lResult = MMC_SUCCESS;

			printf("interface = %s\n", pInterfaceNameSel);

			PrintAvailablePorts(pInterfaceNameSel);
		}

		lStartOfSelection = 0;
	}
	while(lEndOfSelection == 0);

	for(int i=0; i<65; i++)
	{
		std::cout << "-";
	}
	std::cout << std::endl;

	delete[] pInterfaceNameSel;

	return lResult;
}

int EPOS::PrintAvailablePorts(char* p_pInterfaceNameSel)
{
	int lResult = MMC_FAILED;
	int lStartOfSelection = 1;
	int lMaxStrSize = 255;
	char* pPortNameSel = new char[lMaxStrSize];
	int lEndOfSelection = 0;
	unsigned int ulErrorCode = 0;

	do
	{
		if(!VCS_GetPortNameSelection((char*)_deviceName.c_str(), (char*)_protocolStackName.c_str(), p_pInterfaceNameSel, lStartOfSelection, pPortNameSel, lMaxStrSize, &lEndOfSelection, &ulErrorCode))
		{
			lResult = MMC_FAILED;
			LogError("GetPortNameSelection", lResult, ulErrorCode);
			break;
		}
		else
		{
			lResult = MMC_SUCCESS;
			printf("            port = %s\n", pPortNameSel);
		}

		lStartOfSelection = 0;
	}
	while(lEndOfSelection == 0);

	return lResult;
}

int EPOS::stop()
{
    int lResult = MMC_SUCCESS;
    unsigned int p_rlErrorCode;
    std::cout << "Halt velocity movement" << std::endl;

    if(VCS_HaltVelocityMovement(_keyHandle, _usNodeId, &p_rlErrorCode) == 0)
    {
        lResult = MMC_FAILED;
        LogError("VCS_HaltVelocityMovement", lResult, p_rlErrorCode);
    }
    return lResult;
}

int EPOS::PrepareDemo(unsigned int* errorCode)
{
	int lResult = MMC_SUCCESS;
	int oIsFault = 0;

	if(VCS_GetFaultState(_keyHandle, _usNodeId, &oIsFault, errorCode) == 0)
	{
		LogError("VCS_GetFaultState", lResult, *errorCode);
		lResult = MMC_FAILED;
	}

	if(lResult==0)
	{
		if(oIsFault)
		{
			std::cout << "clear fault, node = '" << _usNodeId << std::endl;;

			if(VCS_ClearFault(_keyHandle, _usNodeId, errorCode) == 0)
			{
				LogError("VCS_ClearFault", lResult, *errorCode);
				lResult = MMC_FAILED;
			}
		}

		if(lResult==0)
		{
			int oIsEnabled = 0;

			if(VCS_GetEnableState(_keyHandle, _usNodeId, &oIsEnabled, errorCode) == 0)
			{
				LogError("VCS_GetEnableState", lResult, *errorCode);
				lResult = MMC_FAILED;
			}

			if(lResult==0)
			{
				if(!oIsEnabled)
				{
					if(VCS_SetEnableState(_keyHandle, _usNodeId, errorCode) == 0)
					{
						LogError("VCS_SetEnableState", lResult, *errorCode);
						lResult = MMC_FAILED;
					}
				}
			}
		}
	}
	return lResult;
}

void EPOS::GetBaudRate()
{
    char* pDeviceName = new char[255];
    char* pProtocolStackName = new char[255];
    char* pInterfaceName = new char[255];
    char* pPortName = new char[255];

    strcpy(pDeviceName, _deviceName.c_str());
    strcpy(pProtocolStackName, _protocolStackName.c_str());
    strcpy(pInterfaceName, _interfaceName.c_str());
    strcpy(pPortName, _portName.c_str());

    unsigned int baudrateSel;
    int endOfSelection = false;
    unsigned int errorCode = 0;

    if(VCS_GetBaudrateSelection(pDeviceName, pProtocolStackName, pInterfaceName, pPortName, true, &baudrateSel, &endOfSelection, &errorCode))
    {
        while(!endOfSelection)
        {
            VCS_GetBaudrateSelection(pDeviceName, pProtocolStackName, pInterfaceName, pPortName, false, &baudrateSel, &endOfSelection, &errorCode);
            std::cout << baudrateSel << std::endl;
        } 
    }
}

bool EPOS::sendMessage(const CANopen::SDOMessage msg)
{
    bool success = false;
    _can_socket->send(msg);

    CANopen::SDOMessage ans{};
    int n = _can_socket->read(ans);

    if (n == static_cast<int>(sizeof(struct can_frame))) {
        if (ans.function_code() == CANopen::Message::FunctionCode::SDOReceive) {
            if (ans.is_abort()) {
                critical(ans.get_abort_message());
            } else {
                switch (msg.ccs()) {
                    case CANopen::SDOMessage::CCS::ReadObject : //If a read command was sent
                        if (ans.ccs() == CANopen::SDOMessage::CCS::ReadObject
                            && ans.node_id() == msg.node_id()
                            && ans.index() == msg.index()
                            && ans.subindex() == msg.subindex())
                        {
                            success = true;
                            _last_message = ans;
                        }
                        break;
                    case CANopen::SDOMessage::CCS::WriteObject : //If a write command was sent
                        if (ans.ccs() == CANopen::SDOMessage::CCS::WriteAnswer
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
            debug("Didn't receive a SDO answer");
        }
    } else {
        debug("Received incomplete CAN frame");
    }
    return success;
}

bool EPOS::ActivateProfilePositionMode()
{
    auto fn = CANopen::SDOMessage::FunctionCode::SDOTransmit;
    return sendMessage(CANopen::SDOMessage(fn, _node_id, 0x22, 0x6060, 0, 0x01));
}

bool EPOS::SetPositionProfile(uint32_t ProfileVelocity, uint32_t ProfileAcceleration, uint32_t ProfileDeceleration)
{
    auto fn = CANopen::SDOMessage::FunctionCode::SDOTransmit;
    if (sendMessage(CANopen::SDOMessage(fn, _node_id, 0x22, 0x6081, 0, ProfileVelocity))) {
        if (sendMessage(CANopen::SDOMessage(fn, _node_id, 0x22, 0x6083, 0, ProfileAcceleration))) {
            return sendMessage(CANopen::SDOMessage(fn, _node_id, 0x22, 0x6084, 0, ProfileDeceleration));
        }
    }
    return false;
}

bool EPOS::GetPositionProfile(uint32_t & ProfileVelocity, uint32_t & ProfileAcceleration, uint32_t & ProfileDeceleration)
{
    ProfileVelocity = 0;
    ProfileAcceleration = 0;
    ProfileDeceleration = 0;
    auto fn = CANopen::SDOMessage::FunctionCode::SDOTransmit;
    if (sendMessage(CANopen::SDOMessage(fn, _node_id, 0x40, 0x6081, 0, 0))) {
        ProfileVelocity = _last_message.value();
        if (sendMessage(CANopen::SDOMessage(fn, _node_id, 0x40, 0x6083, 0, 0))) {
            ProfileAcceleration = _last_message.value();
            if (sendMessage(CANopen::SDOMessage(fn, _node_id, 0x40, 0x6084, 0, 0))) {
                ProfileDeceleration = _last_message.value();
                return true;
            }
        }
    }
    return false;
}

bool EPOS::MoveToPosition(int32_t TargetPosition, bool Absolute, bool Immediately)
{
    auto fn = CANopen::SDOMessage::FunctionCode::SDOTransmit;
    if (sendMessage(CANopen::SDOMessage(fn, _node_id, 0x22, 0x607A, 0, TargetPosition))) {
        bool success;
        if (Absolute) //absolute position
        {
            if (Immediately) //start immediately
            {
                success = sendMessage(CANopen::SDOMessage(fn, _node_id, 22, 0x6040, 0, 0x003F));
            } else { //waits to end of last positioning
                success = sendMessage(CANopen::SDOMessage(fn, _node_id, 0x22, 0x6040, 0, 0x001F));
            }
        } else { //relative position
            if (Immediately) //start immediately
            {
                success = sendMessage(CANopen::SDOMessage(fn, _node_id, 0x22, 0x6040, 0, 0x007F));
            } else { //waits to end of last positioning
                success = sendMessage(CANopen::SDOMessage(fn, _node_id, 0x22, 0x6040, 0, 0x005F));
            }
        }
        //Wait for 1ms ?
        //Toggle "New Setpoint" to start positioning
        if (success) {
            return sendMessage(CANopen::SDOMessage(fn, _node_id, 0x22, 0x6040, 0, 0x000F));
        }
    }
    return false;
}

bool EPOS::GetTargetPosition(int32_t & TargetPosition)
{
    TargetPosition = 0;
    auto fn = CANopen::SDOMessage::FunctionCode::SDOTransmit;
    if (sendMessage(CANopen::SDOMessage(fn, _node_id, 0x40, 0x607A, 0, 0))) {
        TargetPosition= _last_message.value();
        return true;
    }
    return false;
}

bool EPOS::HaltPositionMovement()
{
    auto fn = CANopen::SDOMessage::FunctionCode::SDOTransmit;
    return sendMessage(CANopen::SDOMessage(fn, _node_id, 0x22, 0x6040, 0, 0x010F));
}

bool EPOS::ActivateProfileVelocityMode()
{
    auto fn = CANopen::SDOMessage::FunctionCode::SDOTransmit;
    return sendMessage(CANopen::SDOMessage(fn, _node_id, 0x22, 0x6060, 0, 0x03));
}

bool EPOS::SetVelocityProfile(uint32_t ProfileAcceleration, uint32_t ProfileDeceleration)
{
    auto fn = CANopen::SDOMessage::FunctionCode::SDOTransmit;
    if (!sendMessage(CANopen::SDOMessage(fn, _node_id, 0x22, 0x6083, 0, ProfileAcceleration))) {
        return sendMessage(CANopen::SDOMessage(fn, _node_id, 0x22, 0x6084, 0, ProfileDeceleration));
    }
    return false;
}

bool EPOS::GetVelocityProfile(uint32_t & ProfileAcceleration, uint32_t & ProfileDeceleration)
{
    ProfileAcceleration = 0;
    ProfileDeceleration = 0;
    auto fn = CANopen::SDOMessage::FunctionCode::SDOTransmit;
    if (sendMessage(CANopen::SDOMessage(fn, _node_id, 0x40, 0x6083, 0, 0))) {
        ProfileAcceleration = _last_message.value();
        if (sendMessage(CANopen::SDOMessage(fn, _node_id, 0x40, 0x6084, 0, 0))) {
            ProfileDeceleration = _last_message.value();
            return true;
        }
    }
    return false;
}

bool EPOS::MoveWithVelocity(int32_t TargetVelocity)
{
    auto fn = CANopen::SDOMessage::FunctionCode::SDOTransmit;
    //Set target velocity
    if (sendMessage(CANopen::SDOMessage(fn, _node_id, 0x22, 0x60FF, 0, TargetVelocity))) {
        //Start move
        return sendMessage(CANopen::SDOMessage(fn, _node_id, 0x22, 0x6040, 0, 0x000F));
    }
    return false;
}

bool EPOS::GetTargetVelocity(int32_t & TargetVelocity)
{
    TargetVelocity = 0;
    auto fn = CANopen::SDOMessage::FunctionCode::SDOTransmit;
    if (sendMessage(CANopen::SDOMessage(fn, _node_id, 0x40, 0x60FF, 0, 0))) {
        TargetVelocity = _last_message.value();
        return true;
    }
    return false;
}

bool EPOS::HaltVelocityMovement()
{
    auto fn = CANopen::SDOMessage::FunctionCode::SDOTransmit;
    return sendMessage(CANopen::SDOMessage(fn, _node_id, 0x22, 0x6040, 0, 0x010F));
}