#include "hololens.h"
#include "utils/check_ptr.h"
#include <string>
#include <sys/socket.h>
#include <arpa/inet.h>

Hololens::Hololens(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("hololens",0.01)
    , _robot(robot)
    , _handEnabled(true)
    , _wristEnabled(true)
    , _elbowEnabled(true)
{
    if (!check_ptr(_robot->joints.elbow_flexion, _robot->joints.wrist_pronation, _robot->joints.hand_quantum)) {
        throw std::runtime_error("Demo is missing components");
    }

    _menu->set_description("Hololens receiver");
    _menu->set_code("hololens");
    _menu->add_item(_robot->joints.elbow_flexion->menu());
    _menu->add_item(_robot->joints.wrist_pronation->menu());
    _menu->add_item(_robot->joints.hand_quantum->menu());

    // Parameters for receiving data
    int port = 7000;
    if (!_socket.bind("0.0.0.0", port)) {
        critical() << "Failed to bind on port" << port;
    }

    // Parameters for ending data to Hololens
    _addrTo.sin_family = AF_INET;
    inet_pton(AF_INET, "10.10.0.10", &_addrTo.sin_addr);
    _addrTo.sin_port = htons(7000);
}

Hololens::~Hololens()
{
    stop_and_join();
}

bool Hololens::setup()
{
    if (_robot->joints.elbow_flexion->is_calibrated() == false)
        _robot->joints.elbow_flexion->calibrate();
    if (_robot->joints.wrist_pronation->is_calibrated() == false)
        _robot->joints.wrist_pronation->calibrate();
    std::cout << "setup ok" << std::endl;
    return true;
}

void Hololens::loop(double, clock::time_point)
{
    char addressPattern[MAX_OSC_ADDRESS_PATTERN_LENGTH + 1];
    std::vector<std::byte> buf;

    // Receiving data
    while (_socket.available()) {
        buf = _socket.receive();
        /* for(unsigned int i=0; i< buf.size(); i++)
            std::cout << static_cast<char>(buf[i]);
        std::cout << std::endl;
        std::cout << buf.size() << std::endl; */
    }
    if (!buf.empty())
        buf.push_back(static_cast<std::byte>(0xC0)); //Add a termination character as the Hololens does not use SLIP encoding as in the Osc99 library

    OscError oscError = OscErrorNone;
    for (unsigned int i = 0; i < buf.size(); i++) {
        oscError = _oscSlipDecoder.OscSlipProcessByte(static_cast<char>(buf[i]), &_oscMessage, &_oscTimeTag);
        if (oscError != OscErrorNone) {
            debug() << OscErrorGetMessage(oscError);
            return;
        } else if (static_cast<char>(buf[i]) == static_cast<char>(0xC0)) {
            _oscMessage.OscMessageGetAddressPattern(addressPattern);
            if (OscAddressMatchPartial(addressPattern, "/Hololens")) {
                oscError = processHololensData(addressPattern);
            } else {
                debug() << "OSC address pattern not recognised : " << addressPattern;
            }
        }
    }

    oscError = sendIntMessage("/Wrist",static_cast<int>(_robot->joints.wrist_pronation->pos()));
    if (oscError != OscErrorNone)
        debug() << OscErrorGetMessage(oscError);
    oscError = sendIntMessage("/Elbow",static_cast<int>(_robot->joints.elbow_flexion->pos()));
    if (oscError != OscErrorNone)
        debug() << OscErrorGetMessage(oscError);
}

OscError Hololens::processHololensData(char* addressPattern)
{
    OscError oscError = OscErrorNone;
    if (OscAddressMatchPartial(addressPattern, "/Hololens/Hand")) {
        oscError = processHandMessage(addressPattern);
    } else if (OscAddressMatchPartial(addressPattern, "/Hololens/Wrist")) {
        oscError = processWristMessage(addressPattern);
    } else if (OscAddressMatchPartial(addressPattern, "/Hololens/Elbow")) {
        oscError = processElbowMessage(addressPattern);
    } else {
        debug() << "OSC address pattern not recognised : " << addressPattern;
        oscError = OscErrorUndefinedAddressPattern;
    }
    return OscErrorNone;
}

OscError Hololens::processHandMessage(char* addressPattern)
{
    OscError oscError = OscErrorNone;
    if (OscAddressMatch(addressPattern, "/Hololens/Hand/Posture")) {
        int data;
        oscError = _oscMessage.OscMessageGetArgumentAsInt32(&data);
        if (_handEnabled && oscError==OscErrorNone) {
            switch (data) {
            case 1:
                _robot->joints.hand_quantum->makeContraction(QuantumHand::CO_CONTRACTION);
                std::cout << "co contraction" << std::endl;
                sendIntMessage("/Hand",1);
                break;
            case 2:
                _robot->joints.hand_quantum->makeContraction(QuantumHand::DOUBLE_CONTRACTION);
                std::cout << "double contraction" << std::endl;
                sendIntMessage("/Hand",2);
                break;
            case 3:
                _robot->joints.hand_quantum->makeContraction(QuantumHand::TRIPLE_CONTRACTION);
                std::cout << "triple contraction" << std::endl;
                sendIntMessage("/Hand",3);
                break;
            default:
                break;
            }
        }
    } else if (OscAddressMatch(addressPattern, "/Hololens/Hand/Enable")) {
        bool data;
        _oscMessage.OscMessageGetArgumentAsBool(&data);
        if (oscError==OscErrorNone) {
            _handEnabled = data;
            if (_handEnabled) {
                std::cout << "Hand is now activated." << std::endl;
            } else {
                std::cout << "Hand is now de-activated." << std::endl;
            }
        }
    } else {
        debug() << "OSC address pattern not recognised : " << addressPattern;
        oscError = OscErrorUndefinedAddressPattern;
    }
    return oscError;
}

OscError Hololens::processWristMessage(char* addressPattern)
{
    OscError oscError = OscErrorNone;
    if (OscAddressMatch(addressPattern, "/Hololens/Wrist/Speed")) {
        int data;
        oscError = _oscMessage.OscMessageGetArgumentAsInt32(&data);
        if (_wristEnabled && oscError==OscErrorNone) {
            _robot->joints.wrist_pronation->set_velocity_safe(data);
            std::cout << "Setting wrist velocity to " << data << std::endl;
        }
    } else if (OscAddressMatch(addressPattern, "/Hololens/Wrist/Angle")) {
        double data;
        oscError = _oscMessage.OscMessageGetArgumentAsDouble(&data);
        if (_wristEnabled && oscError==OscErrorNone) {
            _robot->joints.wrist_pronation->move_to(data,100);
            std::cout << "Moving wrist to angle " << data << std::endl;
        }
    } else if (OscAddressMatch(addressPattern, "/Hololens/Wrist/Enable")) {
        bool data;
        _oscMessage.OscMessageGetArgumentAsBool(&data);
        if (oscError==OscErrorNone) {
            _wristEnabled = data;
            if (_wristEnabled) {
                std::cout << "Wrist is now activated." << std::endl;
            } else {
                std::cout << "Wrist is now de-activated." << std::endl;
            }
        }
    } else {
        debug() << "OSC address pattern not recognised : " << addressPattern;
        oscError = OscErrorUndefinedAddressPattern;
    }
    return oscError;
}

OscError Hololens::processElbowMessage(char* addressPattern)
{
    OscError oscError = OscErrorNone;
    if (OscAddressMatch(addressPattern, "/Hololens/Elbow/Speed")) {
        int data;
        oscError = _oscMessage.OscMessageGetArgumentAsInt32(&data);
        if (_elbowEnabled && oscError==OscErrorNone) {
            _robot->joints.elbow_flexion->set_velocity_safe(data);
            std::cout << "Setting elbow velocity to " << data << std::endl;
        }
    } else if (OscAddressMatch(addressPattern, "/Hololens/Elbow/Angle")) {
        double data;
        oscError = _oscMessage.OscMessageGetArgumentAsDouble(&data);
        if (_elbowEnabled && oscError==OscErrorNone) {
            _robot->joints.elbow_flexion->move_to(-data,50);
            std::cout << "Moving elbow to angle " << data << std::endl;
        }
    } else if (OscAddressMatch(addressPattern, "/Hololens/Elbow/Enable")) {
        bool data;
        _oscMessage.OscMessageGetArgumentAsBool(&data);
        if (oscError==OscErrorNone) {
            _elbowEnabled = data;
            if (_elbowEnabled) {
                std::cout << "Elbow is now activated." << std::endl;
            } else {
                std::cout << "Elbow is now de-activated." << std::endl;
            }
        }
    } else {
        debug() << "OSC address pattern not recognised : " << addressPattern;
        oscError = OscErrorUndefinedAddressPattern;
    }
    return oscError;
}

OscError Hololens::sendIntMessage(const char * addressPattern, int number) {
    OscError oscError = OscErrorNone;
    OscMessage oscMessage;
    oscMessage.OscMessageInitialise(addressPattern);
    oscError = oscMessage.OscMessageAddInt32(number);
    if (oscError == OscErrorNone)
        oscError = sendOscContents(oscMessage);
    return oscError;
}

OscError Hololens::sendOscContents(OscMessage oscMessage) {
    size_t message_size=0;
    char message[MAX_OSC_PACKET_SIZE];
    OscError oscError = OscErrorNone;
    oscError = oscMessage.OscMessageToCharArray(&message_size, message, MAX_OSC_PACKET_SIZE);
    if (oscError != OscErrorNone) {
        debug() << "Failed to send OSC message : " << OscErrorGetMessage(oscError);
    } else {
        bool err = _socket.send(message, message_size, _addrTo);
        if (!err)
            std::cout << "erreur n°" << errno << " : " << strerror(errno) << std::endl;
    }
    return oscError;
}

void Hololens::cleanup()
{

}
