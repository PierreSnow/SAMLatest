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

    void makeContraction(CONTRACTION_TYPE contraction_type=CONTRACTION, int emg=2, uint16_t intensity=2);

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    std::unique_ptr<MCP4728> _dac;
    ContractionConfig _cfg;
};

#endif // RSLHAND_H
