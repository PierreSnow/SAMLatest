#ifndef SYSTEMMONITOR_H
#define SYSTEMMONITOR_H

#include "sam/sam.h"
#include "utils/interfaces/mqtt_user.h"
#include "utils/monitoring/cpu_freq_monitor.h"
#include "utils/monitoring/cpu_load_monitor.h"
#include "utils/monitoring/cpu_temp_monitor.h"
#include "utils/threaded_loop.h"
#include <fstream>
#include <memory>
#include <algorithm>

class SystemMonitor : public ThreadedLoop, public MqttUser {
public:
    explicit SystemMonitor(std::shared_ptr<SAM::Components> robot);
    ~SystemMonitor() override;

    void setThreshold(double th);

private:
    // Alternating pattern of colors to warn user
    static inline const std::vector<LedStrip::color>
        c_lowBatteryColors = {LedStrip::red, LedStrip::yellow,
                              LedStrip::red, LedStrip::yellow,
                              LedStrip::red, LedStrip::yellow,
                              LedStrip::red, LedStrip::yellow,
                              LedStrip::red, LedStrip::yellow,
                              LedStrip::none};

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    std::shared_ptr<SAM::Components> robot_;

    RC::RoboClaw availableRC_;
    bool b_isRCAvailable = false;
    double lowBatteryThreshold_ = 7.4;  // [V]

    Monitoring::CPUFreqMonitor _freq_mon;
    Monitoring::CPULoadMonitor _load_mon;
    Monitoring::CPUTempMonitor _temp_mon;
};

#endif // SYSTEMMONITOR_H
