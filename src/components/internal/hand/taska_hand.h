#ifndef TASKAHAND_H
#define TASKAHAND_H

#include "utils/serial_port.h"
#include "utils/threaded_loop.h"
#include "components/internal/dac/mcp4728.h"

class TaskaHand : public ThreadedLoop {
public:

    enum CONTRACTION_TYPE {
        CONTRACTION,
        HOLD,
        LONG_HOLD,
        DOUBLE_CONTRACTION,
        CO_CONTRACTION,
        LONG_CO_CONTRACTION,
        STOP
    };

    struct ContractionConfig {
        bool time_limited;
        int n_contractions;
        int time_contraction_us;
        int time_between_contractions_us;
        bool emg1_activated;
        bool emg2_activated;
        uint16_t intensity;
    };

    enum class GRIP : uint8_t {
        ERROR = 0,
        RELAXED = 1,
        OPENPALM = 2,
        KEYBOARD = 3,
        DONDOFF = 4,
        POINTER = 5,
        KEY = 6,
        OPPOSITION = 7,
        SPHERICAL = 8,
        TRIPOD = 9,
        MUG_CLOSE_ONLY = 10,
        CLOSEPINCER = 11,
        HOOK = 12,
        FLEXITOOL = 13,
        PRECISION = 14,
        GRAB_N_GO = 15,
        MOUSE = 16,
        ACTIVEINDEX = 17,
        ACTIVEINDEX2 = 18,
        CUSTOM1 = 19,  // Gobelet
        CUSTOM2 = 20,  // Sweep
        CUSTOM3 = 21,  // Wire
        CUSTOM4 = 22,  // Bottles
        CUSTOM5 = 23,  // Clothes
    };

    enum class FINGER : uint8_t {
        INDEX_FINGER = 0,
        MIDDLE_FINGER = 1,
        RING_FINGER = 2,
        LITTLE_FINGER = 3,
        THUMB = 4,
        THUMB_ROTATOR = 5,
    };

    // MAC addresses for Bluetooth pairing
    static const std::string c_TaskaRight, c_TaskaLeft;
    // Parameters of linear function converting contraction intensity
    static const int c_analogSlope = 60, c_analogIntercept = 640;

    TaskaHand(std::shared_ptr<MCP4728> dac);
    ~TaskaHand() override;

    // Bluetooth management
    void connect(std::string address);
    bool isConnected() { return _connected; }
    void enableEncoderRead();

    // Bluetooth commands
    void setGripPattern(GRIP grip);
    GRIP getGripPattern();
    std::array<uint8_t,6> getFingersVirtualPositions();
    uint8_t getHandPosition();
    void moveGripPattern(uint8_t position);
    void moveOneFinger(FINGER finger, uint8_t position, uint8_t speed=100, uint8_t amperage=50, uint8_t stall_time=50);
    void moveAllFingers(std::array<uint8_t, 6> positions, std::array<uint8_t, 6> speeds, uint8_t amperage=50, uint8_t stall_time=50);
    uint16_t getFingerPosition(FINGER finger);
    std::array<uint8_t,6> getFingersPositions();
    uint16_t getFingerAmperage(FINGER finger);
    std::vector<std::byte> getMotorCPU(uint8_t I2C_INDEX);
    std::vector<std::byte> getMotorCPU(FINGER finger);

    // DAC commands
    void makeContraction(CONTRACTION_TYPE contraction_type=CONTRACTION, int emg=2, int intensity=6);

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    std::vector<std::byte> send(std::vector<std::byte> msg);
    bool checkAnswer(const std::vector<std::byte> & msg, const std::vector<std::byte> & ans);
    std::vector<std::byte> getStatus();

    // Two modes of interaction with Taska hand
    SerialPort _sp;                 // Digital commands and feedback over Bluetooth
    std::shared_ptr<MCP4728> _dac;  // Analog signals (feed-forward only) through coaxial plug
    
    bool _connected = false;

    ContractionConfig _cfg;
};

#endif // TASKAHAND_H
