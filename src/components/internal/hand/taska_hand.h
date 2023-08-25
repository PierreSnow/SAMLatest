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
        GRIP_RELAXED = 1,
        GRIP_OPENPALM = 2,
        GRIP_KEYBOARD = 3,
        GRIP_DONDOFF = 4,
        GRIP_POINTER = 5,
        GRIP_KEY = 6,
        GRIP_OPPOSITION = 7,
        GRIP_SPHERICAL = 8,
        GRIP_TRIPOD = 9,
        GRIP_MUG_CLOSE_ONLY = 10,
        GRIP_CLOSEPINCER = 11,
        GRIP_HOOK = 12,
        GRIP_FLEXITOOL = 13,
        GRIP_PRECISION = 14,
        GRIP_GRAB_N_GO = 15,
        GRIP_MOUSE = 16,
        GRIP_ACTIVEINDEX = 17,
        GRIP_ACTIVEINDEX2 = 18,
        GRIP_CUSTOM1 = 19,  // Gobelet
        GRIP_CUSTOM2 = 20,  // PincAlt: clean sweep
        GRIP_CUSTOM3 = 21,  // Wire
        GRIP_CUSTOM4 = 22,  // TriAlt: bottles
        GRIP_CUSTOM5 = 23,  // Rock on!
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
    static const char c_TaskaRight[18], c_TaskaLeft[18];

    // Parameters of linear function converting contraction intensity
    static const int c_analogSlope = 60, c_analogIntercept = 690;

    TaskaHand();
    ~TaskaHand() override;

    // Bluetooth management
    void connect(std::string address);
    bool isconnected();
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
    void makeContraction(CONTRACTION_TYPE contraction_type=CONTRACTION, int emg=2, uint16_t intensity=6);

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    std::vector<std::byte> send(std::vector<std::byte> msg);
    bool checkAnswer(const std::vector<std::byte> & msg, const std::vector<std::byte> & ans);
    std::vector<std::byte> getStatus();

    SerialPort _sp;
    std::unique_ptr<MCP4728> _dac;
    
    bool _connected;

    ContractionConfig _cfg;
};

#endif // TASKAHAND_H
