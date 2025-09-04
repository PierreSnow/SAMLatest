#ifndef RSLHAND_H
#define RSLHAND_H

#include "utils/threaded_loop.h"
#include "components/internal/dac/mcp4728.h"
#include "utils/interfaces/mqtt_user.h"

class RSLHand : public ThreadedLoop
{
public:
    enum CONTRACTION_TYPE {
        CONTRACTION,
        STOP
    };

    struct ContractionConfig {
        bool emg1_activated;
        bool emg2_activated;
        uint16_t intensity;
    };

    RSLHand();
    ~RSLHand() override;

    void makeContraction(CONTRACTION_TYPE contraction_type=CONTRACTION, int emg=2, uint16_t intensity=4);
    void useDac0() { dac_ = std::make_unique<MCP4728>("/dev/i2c-1", 0x60); }

private:
    // Parameters of linear function converting contraction intensity
    static const int c_analogSlope = 100, c_analogIntercept = 450;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    ContractionConfig cfg_;
    std::unique_ptr<MCP4728> dac_;
};

#endif // RSLHAND_H
