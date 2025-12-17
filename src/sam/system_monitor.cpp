#include "system_monitor.h"
#include "utils/check_ptr.h"
#include <iterator>
#include <array>
#include <sstream>

SystemMonitor::SystemMonitor(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("system_monitor", 1)
    , robot_(robot)
{
    // Check for RoboClaw at specific address among generic joints, so that the
    // battery level monitor is only enabled for « Fête de la Science » demonstrators
    //if (check_ptr(robot_->joints.wrist_pronation) && robot_->joints.wrist_pronation->address() == 0x80) {
    //    availableRC_ = *robot_->joints.wrist_pronation;
    //    b_isRCAvailable = true;
    //}
    b_isRCAvailable = true;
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

    // VideoCore-based monitors publish CPU data through MQTT
    _load_mon.update();
    _mqtt.publish("system/cpu_load", _load_mon.formatted_output());

    _temp_mon.update();
    _mqtt.publish("system/cpu_temp", _temp_mon.formatted_output());

    _freq_mon.update();
    _mqtt.publish("system/cpu_freq", _freq_mon.formatted_output());

    // Battery level monitor checks voltage if a Roboclaw is available
    // if (b_isRCAvailable && !b_isBatteryLow) {
    //     double voltage = availableRC_.read_main_battery_voltage();
    //     if (voltage < c_lowBatteryThreshold) {
    //         b_isBatteryLow = true;
    //         // LED strip is changed to alternating red-yellow
    //         //robot_->user_feedback.leds->setBracelet(c_lowBatteryColors);
    //     }
    // }
    // Audio cue repeats until SAM exits: five-beep burst every second
    if (b_isBatteryLow) {
        robot_->user_feedback.buzzer->makeNoise(Buzzer::ERROR_BUZZ);
        std::cout << "LOW BATTERY!" << std::endl;
    }
}

void SystemMonitor::cleanup()
{
}
