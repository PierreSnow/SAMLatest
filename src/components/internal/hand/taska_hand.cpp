#include "taska_hand.h"
#include "utils/log/log.h"
#include <iostream>

// const char TaskaHand::c_TaskaRight[] = "88:6B:0F:FE:3C:84";  // Replacement hand. Firmware v11.50
const char TaskaHand::c_TaskaRight[] = "88:6B:0F:A6:67:E3";  // Usual hand. Firmware v11.41
const char TaskaHand::c_TaskaLeft[] = "88:6B:0F:A6:68:1D";

TaskaHand::TaskaHand()
    : ThreadedLoop("taska_hand", 0.0025)
    , _connected(false)
{
    _sp.open("/dev/taska", B4800);
    _dac = std::make_unique<MCP4728>("/dev/i2c-1", 0x61);

    _menu->set_description("Taska Hand");
    _menu->set_code("taska");

    _menu->add_item("connect", "Connect", [this](std::string arg) { if (arg.length() != 1) arg = "0"; connect(std::stoi(arg) == 0 ? c_TaskaRight : c_TaskaLeft); });
    _menu->add_item("cc", "Check if connected", [this](std::string) { std::cout << isconnected() << std::endl;});
    _menu->add_item("gg", "Get grip pattern",  [this](std::string) { std::cout << static_cast<int>(getGripPattern()) << std::endl; });
    _menu->add_item("sg", "Set grip pattern", [this](std::string arg) { if (arg.length() > 2) arg = "1";  // GRIP_RELAXED
                                                                        setGripPattern(static_cast<GRIP>(std::stoi(arg))); });
    _menu->add_item("og", "Open grip", [this](std::string arg) { if (arg.length() != 1) arg = "4";  // Moderate speed
                                                                 makeContraction(CONTRACTION, 1, std::stoi(arg));});
    _menu->add_item("cg", "Close grip", [this](std::string arg) { if (arg.length() != 1) arg = "4";
                                                                  makeContraction(CONTRACTION, 2, std::stoi(arg));});
    _menu->add_item("of", "Open finger", [this](std::string arg) { if (arg.length() != 1) arg = "3";  // Little finger
                                                                   moveOneFinger(static_cast<FINGER>(std::stoi(arg)), 0); });
    _menu->add_item("cf", "Close finger", [this](std::string arg) { if (arg.length() != 1) arg = "3";
                                                                    moveOneFinger(static_cast<FINGER>(std::stoi(arg)), 255); });
    _menu->add_item("s", "Stop grip", [this](std::string) { makeContraction(STOP); });
    _menu->add_item("sff", "Stop four fingers", [this](std::string) { moveOneFinger(FINGER::INDEX_FINGER, 0, 0);
                                                                      moveOneFinger(FINGER::MIDDLE_FINGER, 0, 0);
                                                                      moveOneFinger(FINGER::RING_FINGER, 0, 0);
                                                                      moveOneFinger(FINGER::LITTLE_FINGER, 0, 0); });
    _menu->add_item("cff", "Close four fingers", [this](std::string) { moveOneFinger(FINGER::INDEX_FINGER, 255, 50);
                                                                       moveOneFinger(FINGER::MIDDLE_FINGER, 255, 50);
                                                                       moveOneFinger(FINGER::RING_FINGER, 255, 50);
                                                                       moveOneFinger(FINGER::LITTLE_FINGER, 255, 50); });

    _menu->add_item("eer", "Enable encoder read", [this](std::string) { enableEncoderRead();});
    _menu->add_item("fp", "Get encoder position", [this](std::string arg) { if (arg.length() != 1) arg = "0";  // Index finger
                                                                            std::cout << getFingerPosition(static_cast<FINGER>(std::stoi(arg))) << std::endl; });
    _menu->add_item("fps", "Get finger positions", [this](std::string) { std::array<uint8_t, 6> pos = getFingersPositions();
                                                                         for (auto i : pos) {std::cout << i + 1 - 1 << " ";} std::cout << std::endl;});
    _menu->add_item("fa", "Get finger amperage", [this](std::string) { std::cout << getFingerAmperage(FINGER::INDEX_FINGER) << std::endl; });

    /*_menu->add_item("m","Move grip",[this](std::string args) { if(args.length() == 0) args = "0"; moveGripPattern(std::stoi(args));});
    _menu->add_item("c", "Contraction (1-2)", [this](std::string args) { if(args.length() == 0) args = "1"; makeContraction(CONTRACTION, std::stoi(args)); });
    _menu->add_item("dc", "Double Contraction", [this](std::string) { makeContraction(DOUBLE_CONTRACTION); });
    _menu->add_item("h", "Hold", [this](std::string) { makeContraction(HOLD); });
    _menu->add_item("lh", "Long Hold", [this](std::string) { makeContraction(LONG_HOLD); });
    _menu->add_item("cc", "Co Contraction", [this](std::string) { makeContraction(CO_CONTRACTION); });
    _menu->add_item("lcc", "Long Co Contraction", [this](std::string) { makeContraction(LONG_CO_CONTRACTION); });*/
}

TaskaHand::~TaskaHand()
{
    stop_and_join();
}

bool TaskaHand::setup()
{
    return true;
}

void TaskaHand::cleanup()
{
}

void TaskaHand::loop(double, clock::time_point)
{
    // Convert intensity level [1-9] into analog output [750-1230] with linear function
    uint16_t contractIntensity = _cfg.intensity * c_analogSlope + c_analogIntercept;
    for (; _cfg.n_contractions > 0; --_cfg.n_contractions) {
        if (_cfg.emg1_activated && !_cfg.emg2_activated) {
            _dac->analogWrite(2, contractIntensity);
            _dac->analogWrite(3, 0);
        } else if (!_cfg.emg1_activated && _cfg.emg2_activated){
            _dac->analogWrite(2, 0);
            _dac->analogWrite(3, contractIntensity);
        } else if (_cfg.emg1_activated && _cfg.emg2_activated) {
            _dac->analogWrite(0, 0, contractIntensity,
                                    contractIntensity);
        } else {
            _dac->analogWrite(2, 0);
            _dac->analogWrite(3, 0);
        }

        if (_cfg.time_limited) {
            std::this_thread::sleep_for(std::chrono::microseconds(_cfg.time_contraction_us));
            _dac->analogWrite(2, 0);
            _dac->analogWrite(3, 0);
            if (_cfg.n_contractions > 1)
                std::this_thread::sleep_for(std::chrono::microseconds(_cfg.time_between_contractions_us));
        }
    }

    stop();
}

void TaskaHand::makeContraction(CONTRACTION_TYPE contraction_type, int emg, uint16_t intensity)
{
    if (_thread.joinable()) {
        _thread.join();
    }

    _cfg.time_contraction_us = 300000;
    _cfg.time_between_contractions_us = 200000;

    _cfg.intensity = intensity;
    if (intensity > 9) {
        _cfg.intensity = 9;
    } else if (intensity < 1) {
        _cfg.intensity = 1;
    }

    if (emg == 1) {
        _cfg.emg1_activated = true;
        _cfg.emg2_activated = false;
    } else {
        _cfg.emg2_activated = true;
        _cfg.emg1_activated = false;
    }

    _cfg.n_contractions = 1;
    _cfg.time_limited = true;

    switch (contraction_type) {
    case CONTRACTION:
        _cfg.time_contraction_us = 100000;
        _cfg.time_limited = false;
        break;
    case HOLD:
        _cfg.time_contraction_us = 2000000;
        _cfg.emg1_activated = true;
        _cfg.emg2_activated = false;
        _cfg.intensity = 6;
        break;
    case LONG_HOLD:
        _cfg.time_contraction_us = 3000000;
        _cfg.emg1_activated = true;
        _cfg.emg2_activated = false;
        _cfg.intensity = 6;
        break;
    case DOUBLE_CONTRACTION:
        _cfg.n_contractions = 2;
        _cfg.emg1_activated = true;
        _cfg.emg2_activated = false;
        _cfg.intensity = 6;
        break;
    case CO_CONTRACTION:
        _cfg.time_contraction_us = 250000;
        _cfg.emg1_activated = true;
        _cfg.emg2_activated = true;
        _cfg.intensity = 6;
        break;
    case LONG_CO_CONTRACTION:
        _cfg.time_contraction_us = 1500000;
        _cfg.emg1_activated = true;
        _cfg.emg2_activated = true;
        _cfg.intensity = 6;
        break;
    case STOP:
        _cfg.emg1_activated = false;
        _cfg.emg2_activated = false;
        _cfg.time_limited = false;
    }

    start();
}

void TaskaHand::connect(std::string address)
{
    // Reset bluetooth connection
    _sp.write("at\r");
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    // Connect to the specified hand
    _sp.write("atd " + address + "\r");
    std::this_thread::sleep_for(std::chrono::milliseconds(500)); 

    // Ping
    _sp.read_all();
    std::vector<std::byte> cmd;
    cmd.push_back(static_cast<std::byte>('#'));
    cmd.push_back(static_cast<std::byte>('l'));
    cmd.push_back(static_cast<std::byte>(1));
    cmd.push_back(static_cast<std::byte>(5));
    cmd.push_back(static_cast<std::byte>(149));
    _sp.write(cmd);
    std::vector<std::byte> ans;
    std::vector<uint8_t> ans2;
    int to = 200;
    auto t = std::chrono::steady_clock::now();
    while (std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t).count() < to) {
        std::vector<std::byte>  tmp = _sp.read_all();
        /*for (std::byte i : tmp) {
            std::cout << static_cast<uint8_t>(i)+48-48 << " ";
        }*/
        ans.insert(ans.end(), tmp.begin(), tmp.end());
    }
    // std::cout << std::endl;
    for (std::byte i : ans)
        ans2.push_back(static_cast<uint8_t>(i));
    std::vector<uint8_t> vect{64, 108, 1, 5, 178};
    if (ans2.size() > 0) {
        if (ans2 == vect) {
            _connected = true;
            std::string side = (address[16] == c_TaskaRight[16] ? "Right" : "Left");
            std::cout << "Taska connected: " << side << std::endl;
        }
    }
}

bool TaskaHand::isconnected() 
{
    return _connected;
}

void TaskaHand::enableEncoderRead() 
{
    std::vector<std::byte> cmd;
    cmd.push_back(static_cast<std::byte>('#'));
    cmd.push_back(static_cast<std::byte>('M'));
    cmd.push_back(static_cast<std::byte>(11));
    cmd.push_back(static_cast<std::byte>(11));
    cmd.push_back(static_cast<std::byte>(1));
    cmd.push_back(static_cast<std::byte>(64));
    cmd.push_back(static_cast<std::byte>(0));
    cmd.push_back(static_cast<std::byte>(0));
    cmd.push_back(static_cast<std::byte>(10));
    cmd.push_back(static_cast<std::byte>(127));
    cmd.push_back(static_cast<std::byte>(80));
    std::vector<std::byte> ans = send(cmd);
    if (checkAnswer(cmd,ans)) {
        cmd.at(4) = static_cast<std::byte>(2);
        cmd.at(10) = static_cast<std::byte>(81);
        ans = send(cmd);
        if (checkAnswer(cmd,ans)) {
            cmd.at(2) = static_cast<std::byte>(12);
            cmd.at(4) = static_cast<std::byte>(1);
            ans = send(cmd);
            if (checkAnswer(cmd,ans)) {
                cmd.at(4) = static_cast<std::byte>(2);
                cmd.at(10) = static_cast<std::byte>(82);
                ans = send(cmd);
                if (checkAnswer(cmd,ans)) {
                    cmd.at(2) = static_cast<std::byte>(13);
                    cmd.at(4) = static_cast<std::byte>(1);
                    ans = send(cmd);
                    if (checkAnswer(cmd,ans)) {
                        cmd.at(4) = static_cast<std::byte>(2);
                        cmd.at(10) = static_cast<std::byte>(83);
                        ans = send(cmd);
                        if (checkAnswer(cmd,ans)) {
                            std::cout << "Encoder read is enabled" << std::endl;
                        }
                    }
                }
            }
        }
    }
}

std::vector<std::byte> TaskaHand::send(std::vector<std::byte> msg)
{
    int to = 500;  // Duration after which timeout happens
    std::vector<std::byte> ans;

    _sp.take_ownership();
    _sp.read_all();

    _sp.write(msg);

    auto start = std::chrono::steady_clock::now();
    auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count();
    while (elapsed_ms < to) {
        std::vector<std::byte> tmp = _sp.read_all();
        for (std::byte i : tmp) {
            std::cout << static_cast<uint8_t>(i) + 1 - 1 << " ";  // Arithmetic operation to force an implicit cast?
        }
        ans.insert(ans.end(), tmp.begin(), tmp.end());

        if (ans.size()>4) {
            if (static_cast<uint8_t>(ans.at(3))==ans.size() || ans.size()>=47) { //si on a tout le message
                break;
            }
        }
        elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count();
    }
    std::cout << std::endl<< elapsed_ms << "ms" << std::endl;

    _sp.release_ownership();
    return ans;
}

bool TaskaHand::checkAnswer(const std::vector<std::byte>& msg, const std::vector<std::byte>& ans) 
{
    if (static_cast<char>(ans.at(0))=='@') { //s'il s'agit bien d'une réponse
        if (static_cast<char>(ans.at(1))==static_cast<char>(msg.at(1))) { //si c'est une réponse au bon message
            if (static_cast<uint8_t>(ans.at(3))==ans.size()) { //si le nombre d'éléments est bon
                int sum = 0;
                for (auto i : ans)
                    sum += static_cast<uint8_t>(i);
                sum -= static_cast<uint8_t>(ans.back());
                sum = sum % 256;
                if (static_cast<uint8_t>(ans.back())==sum) { //si la checksum est bonne
                    return true;
                }
            }
        }
    }
    return false;
}

std::vector<std::byte> TaskaHand::getStatus()
{
    std::vector<std::byte> cmd;
    cmd.push_back(static_cast<std::byte>('#'));
    cmd.push_back(static_cast<std::byte>('s'));
    cmd.push_back(static_cast<std::byte>(0));
    cmd.push_back(static_cast<std::byte>(5));
    cmd.push_back(static_cast<std::byte>(155));
    std::vector<std::byte> ans = send(cmd);
    if (checkAnswer(cmd,ans)) {
        return ans;
    } else {
        return {};
    }
}

void TaskaHand::setGripPattern(GRIP posture)
{
    std::vector<std::byte> cmd;
    cmd.push_back(static_cast<std::byte>('#'));
    cmd.push_back(static_cast<std::byte>('G'));
    cmd.push_back(static_cast<std::byte>(2));
    cmd.push_back(static_cast<std::byte>(6));
    cmd.push_back(static_cast<std::byte>(posture));
    int checksum = (35+71+2+6+static_cast<std::uint8_t>(posture)) % 256;
    cmd.push_back(static_cast<std::byte>(checksum));
    send(cmd);
}

TaskaHand::GRIP TaskaHand::getGripPattern()
{
    std::vector<std::byte> ans = getStatus();
    if (ans.size()>0) {
        return static_cast<TaskaHand::GRIP>(ans.at(4));
    } else {
        return TaskaHand::GRIP::ERROR;
    }
}

std::array<uint8_t,6> TaskaHand::getFingersVirtualPositions()
{
    std::vector<std::byte> ans = getStatus();
    std::array<uint8_t,6> pos;
    if (ans.size()>0) {
        for (int i = 0; i < 6; i++) {
            pos[i]=static_cast<uint8_t>(ans.at(i + 5));
        }
    } 
    return pos;
}

uint8_t TaskaHand::getHandPosition()
{
    std::vector<std::byte> ans = getStatus();
    if (ans.size()>0) {
        return static_cast<uint8_t>(ans.at(11));
    } 
    return 0;
}

void TaskaHand::moveGripPattern(uint8_t position)
{
    std::vector<std::byte> cmd;
    cmd.push_back(static_cast<std::byte>('#'));
    cmd.push_back(static_cast<std::byte>('G'));
    cmd.push_back(static_cast<std::byte>(3));
    cmd.push_back(static_cast<std::byte>(6));
    cmd.push_back(static_cast<std::byte>(position));
    int checksum = (35 + 71 + 3 + 6 + static_cast<std::uint8_t>(position)) % 256;
    cmd.push_back(static_cast<std::byte>(checksum));
    send(cmd);
}

void TaskaHand::moveOneFinger(FINGER finger, uint8_t position, uint8_t speed, uint8_t amperage, uint8_t stall_time)
{
    std::vector<std::byte> cmd;
    cmd.push_back(static_cast<std::byte>('#'));
    cmd.push_back(static_cast<std::byte>('F'));
    cmd.push_back(static_cast<std::byte>(finger));
    cmd.push_back(static_cast<std::byte>(10));
    cmd.push_back(static_cast<std::byte>(speed));
    cmd.push_back(static_cast<std::byte>(position));
    cmd.push_back(static_cast<std::byte>(amperage));
    cmd.push_back(static_cast<std::byte>(0));
    cmd.push_back(static_cast<std::byte>(stall_time));
    int checksum = (35 + 70+static_cast<std::uint8_t>(finger)+10+speed+position+amperage+stall_time) % 256;
    cmd.push_back(static_cast<std::byte>(checksum));
    send(cmd);
}

void TaskaHand::moveAllFingers(std::array<uint8_t,6> positions, std::array<uint8_t,6> speeds, uint8_t amperage, uint8_t stall_time)
{
    std::vector<std::byte> cmd;
    int checksum = 0;
    cmd.push_back(static_cast<std::byte>('#'));
    cmd.push_back(static_cast<std::byte>('F'));
    cmd.push_back(static_cast<std::byte>(255));
    cmd.push_back(static_cast<std::byte>(20));
    for (int i=0; i<6; i++) {
        cmd.push_back(static_cast<std::byte>(positions[i]));
        checksum += positions[i];
    }
    for (int i=0; i<6; i++) {
        cmd.push_back(static_cast<std::byte>(speeds[i]));
        checksum += speeds[i];
    }
    cmd.push_back(static_cast<std::byte>(amperage));
    cmd.push_back(static_cast<std::byte>(0));
    cmd.push_back(static_cast<std::byte>(stall_time));
    checksum += 35 + 70 + 255 + 20 + amperage + stall_time;
    checksum = checksum % 256;
    cmd.push_back(static_cast<std::byte>(checksum));
    send(cmd);
}

std::vector<std::byte> TaskaHand::getMotorCPU(uint8_t I2C_INDEX)
{
    std::vector<std::byte> cmd;
    cmd.push_back(static_cast<std::byte>('#'));
    cmd.push_back(static_cast<std::byte>('m'));
    cmd.push_back(static_cast<std::byte>(I2C_INDEX));
    cmd.push_back(static_cast<std::byte>(5));
    int checksum = (35+109+I2C_INDEX+5) % 256;
    cmd.push_back(static_cast<std::byte>(checksum));
    std::vector<std::byte> ans;
    ans = send(cmd);
    return ans;
}

std::vector<std::byte> TaskaHand::getMotorCPU(FINGER finger)
{
    uint8_t I2C_INDEX = 0;
    if (finger==FINGER::THUMB_ROTATOR || finger==FINGER::LITTLE_FINGER) {
        I2C_INDEX = 11;
    } else {
        if (finger==FINGER::RING_FINGER || finger==FINGER::MIDDLE_FINGER) {
            I2C_INDEX = 12;
        } else {
            if (finger==FINGER::INDEX_FINGER || finger==FINGER::THUMB) {
                I2C_INDEX = 13;
            }
        }  
    }
    std::vector<std::byte> ans;
    ans = getMotorCPU(I2C_INDEX);
    std::vector<std::byte> subans;
    if (finger==FINGER::THUMB_ROTATOR || finger==FINGER::RING_FINGER || finger==FINGER::INDEX_FINGER) {
        std::copy(ans.begin(), ans.begin() + 21, back_inserter(subans));
    } else {
        std::copy(ans.begin()+22, ans.end(), back_inserter(subans));
    }
    return subans;
}

uint16_t TaskaHand::getFingerPosition(FINGER finger)
{
    /*std::vector<std::byte> cmd;
    uint8_t I2C_INDEX = 0;
    if (finger==FINGER::THUMB_ROTATOR || finger==FINGER::LITTLE_FINGER) {
        I2C_INDEX = 11;
    } else {
        if (finger==FINGER::RING_FINGER || finger==FINGER::MIDDLE_FINGER) {
            I2C_INDEX = 12;
        } else {
            if (finger==FINGER::INDEX_FINGER || finger==FINGER::THUMB) {
                I2C_INDEX = 13;
            }
        }  
    }
    cmd.push_back(static_cast<std::byte>('#'));
    cmd.push_back(static_cast<std::byte>('m'));
    cmd.push_back(static_cast<std::byte>(I2C_INDEX));
    cmd.push_back(static_cast<std::byte>(5));
    int checksum = (35+109+I2C_INDEX+5) % 256;
    cmd.push_back(static_cast<std::byte>(checksum));
    std::vector<std::byte> ans;
    ans = send(cmd);
    uint16_t pos = 0;
    if (finger==FINGER::THUMB_ROTATOR || finger==FINGER::RING_FINGER || finger==FINGER::INDEX_FINGER) {
        pos = static_cast<std::uint8_t>(ans.at(7))+256*static_cast<std::uint8_t>(ans.at(8));
    } else {
        pos = static_cast<std::uint8_t>(ans.at(28))+256*static_cast<std::uint8_t>(ans.at(29));
    }
    return pos;*/
    std::vector<std::byte> subans;
    subans = getMotorCPU(finger);
    uint16_t pos = static_cast<std::uint8_t>(subans.at(7)) + 256 * static_cast<std::uint8_t>(subans.at(8));
    return pos;
}

uint16_t TaskaHand::getFingerAmperage(FINGER finger)
{
    std::vector<std::byte> cmd;
    uint8_t I2C_INDEX = 0;
    if (finger==FINGER::THUMB_ROTATOR || finger==FINGER::LITTLE_FINGER) {
        I2C_INDEX = 11;
    } else {
        if (finger==FINGER::RING_FINGER || finger==FINGER::MIDDLE_FINGER) {
            I2C_INDEX = 12;
        } else {
            if (finger==FINGER::INDEX_FINGER || finger==FINGER::THUMB) {
                I2C_INDEX = 13;
            }
        }
    }
    cmd.push_back(static_cast<std::byte>('#'));
    cmd.push_back(static_cast<std::byte>('m'));
    cmd.push_back(static_cast<std::byte>(I2C_INDEX));
    cmd.push_back(static_cast<std::byte>(5));
    int checksum = (35+109+I2C_INDEX+5) % 256;
    cmd.push_back(static_cast<std::byte>(checksum));
    std::vector<std::byte> ans;
    ans = send(cmd);
    uint16_t amp = 0;
    if (finger==FINGER::THUMB_ROTATOR || finger==FINGER::RING_FINGER || finger==FINGER::INDEX_FINGER) {
        amp = static_cast<std::uint8_t>(ans.at(11)) + 256 * static_cast<std::uint8_t>(ans.at(12));
    } else {
        amp = static_cast<std::uint8_t>(ans.at(32)) + 256 * static_cast<std::uint8_t>(ans.at(33));
    }
    return amp;
}

std::array<uint8_t,6> TaskaHand::getFingersPositions()
{
    std::vector<std::byte> cmd;
    std::array<uint8_t,6> pos;

    cmd.push_back(static_cast<std::byte>('#'));
    cmd.push_back(static_cast<std::byte>('m'));
    cmd.push_back(static_cast<std::byte>(11));
    cmd.push_back(static_cast<std::byte>(5));
    int checksum = (35 + 109 + 11 + 5) % 256;
    cmd.push_back(static_cast<std::byte>(checksum));
    std::vector<std::byte> ans;
    ans = send(cmd);
    
    if (ans.size()==47) {
        pos[5] = static_cast<std::uint8_t>(ans.at(7)) + 256 * static_cast<std::uint8_t>(ans.at(8));
        pos[3] = static_cast<std::uint8_t>(ans.at(29)) + 256 * static_cast<std::uint8_t>(ans.at(30));

        cmd.at(2) = static_cast<std::byte>(12);
        checksum++;
        cmd.at(4) = static_cast<std::byte>(checksum);
        ans = send(cmd);

        if (ans.size()==47) {
            pos[2] = static_cast<std::uint8_t>(ans.at(7)) + 256 * static_cast<std::uint8_t>(ans.at(8));
            pos[1] = static_cast<std::uint8_t>(ans.at(29)) + 256 * static_cast<std::uint8_t>(ans.at(30));

            cmd.at(2) = static_cast<std::byte>(13);
            checksum++;
            cmd.at(4) = static_cast<std::byte>(checksum);
            ans = send(cmd);

            if (ans.size()==47) {
                pos[0] = static_cast<std::uint8_t>(ans.at(7)) + 256 * static_cast<std::uint8_t>(ans.at(8));
                pos[4] = static_cast<std::uint8_t>(ans.at(29)) + 256 * static_cast<std::uint8_t>(ans.at(30));
            }
        }
    }

    return pos;
}
