#ifndef TASKAHAND_H
#define TASKAHAND_H

#include "utils/threaded_loop.h"
#include "components/internal/dac/mcp4728.h"
#include "utils/interfaces/mqtt_user.h"

class TaskaHand : public ThreadedLoop
{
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

    TaskaHand();
    ~TaskaHand() override;

    void makeContraction(CONTRACTION_TYPE contraction_type=CONTRACTION, int emg=2, uint16_t intensity=6);

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    std::unique_ptr<MCP4728> _dac;
    ContractionConfig _cfg;
};

#endif // TASKAHAND_H
