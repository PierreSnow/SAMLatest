#include "system_monitor.h"
#include "utils/check_ptr.h"
#include <iterator>
#include <array>
#include <sstream>

SystemMonitor::SystemMonitor(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("system_monitor", 1)
    , robot_(robot)
{
    // Check for any available RoboClaw among generic joints
    if (check_ptr(robot_->joints.elbow_flexion)) {
        availableRC_ = static_cast<RC::RoboClaw>(*robot_->joints.elbow_flexion);
        b_isRCAvailable = true;
    } else if (check_ptr(robot_->joints.wrist_pronation)) {
        availableRC_ = static_cast<RC::RoboClaw>(*robot_->joints.wrist_pronation);
        b_isRCAvailable = true;
    }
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

    // Check battery voltage if a Roboclaw is available
    if (b_isRCAvailable and !b_isBatteryLow) {
        double voltage = availableRC_.read_main_battery_voltage();
        if (voltage < c_lowBatteryThreshold) {
            b_isBatteryLow = true;
            // LED strip is changed to alternating red-yellow
            robot_->user_feedback.leds->set(c_lowBatteryColors);
        }
    }

    // Buzzing repeats until SAM exits: a five-beep burst every second
    if (b_isBatteryLow) {
        robot_->user_feedback.buzzer->makeNoise(Buzzer::ERROR_BUZZ);
        std::cout << "LOW BATTERY!" << std::endl;
    }
}

void SystemMonitor::cleanup()
{
}
