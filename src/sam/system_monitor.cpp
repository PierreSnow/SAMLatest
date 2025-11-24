#include "system_monitor.h"
#include "utils/check_ptr.h"
#include <iterator>
#include <array>
#include <sstream>

SystemMonitor::SystemMonitor(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("system_monitor", 1.)
    , robot_(robot)
{
    // Check for RoboClaw at specific address among generic joints, so that the
    // battery level monitor is only enabled for « Fête de la Science » prototypes
}

SystemMonitor::~SystemMonitor()
{
    stop_and_join();
}

bool SystemMonitor::setup()
{
    return true;
}

void SystemMonitor::loop(double, clock::time_point)
{
    static bool b_isBatteryLow = false;
    static double voltage = 8.;

    // VideoCore-based monitors publish CPU data through MQTT
    _load_mon.update();
    _mqtt.publish("system/cpu_load", _load_mon.formatted_output());

    _temp_mon.update();
    _mqtt.publish("system/cpu_temp", _temp_mon.formatted_output());

    _freq_mon.update();
    _mqtt.publish("system/cpu_freq", _freq_mon.formatted_output());


    // Audio cue repeats until SAM exits: five-beep burst every second
    if (b_isBatteryLow) {
        robot_->user_feedback.buzzer->makeNoise(Buzzer::ERROR_BUZZ);
        printf("LOW BATTERY! %.1f V\n", voltage);
    }
}

void SystemMonitor::cleanup()
{
}
