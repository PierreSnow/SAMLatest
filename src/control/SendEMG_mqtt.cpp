#include "SendEMG_mqtt.h"
#include "utils/check_ptr.h"
#include <iostream>

SendEMG_mqtt::SendEMG_mqtt(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("SendEMG_mqtt", c_period / 1000.)
    , robot_(robot)
{
    // if (!check_ptr(robot_)) {
    //     throw std::runtime_error("SendEMG_mqtt is missing components");
    // }

    _menu->set_description("SendEMG_mqtt");
    _menu->set_code("emgmqtt");
    
    // Initialize EMG values
    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        emgValues_[i] = 0;
    }
}

SendEMG_mqtt::~SendEMG_mqtt()
{
    stop_and_join();
}

bool SendEMG_mqtt::setup()
{
    std::cout << "Starting EMG MQTT sender..." << std::endl;
    startTime_ = clock::now();
    return true;
}

void SendEMG_mqtt::loop(double dt, clock::time_point time)
{
    // Read EMG data from sensors
    robot_->sensors.readEmgChannels(emgValues_);
    
    // Calculate timestamp in milliseconds since start
    double timestamp = std::chrono::duration_cast<std::chrono::milliseconds>(time - startTime_).count();
    
    // Print EMG values to terminal
    std::cout << "EMG: ";
    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        std::cout << emgValues_[i] << "\t";
    }
    std::cout << std::endl;
    
    // Send EMG data via MQTT with timestamp and period
    std::string payload = std::to_string(timestamp) + "," + std::to_string(c_period) + ",";
    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        payload += std::to_string(emgValues_[i]);
        if (i < SAM::Sensors::c_nElectrodes - 1) {
            payload += ",";
        }
    }
    // payload: timestamp,period,emg1,emg2,emg3,emg4,emg5,emg6,emg7,emg8
    _mqtt.publish("sam/emg/values", payload);
}

void SendEMG_mqtt::cleanup()
{
    std::cout << "Stopping EMG MQTT sender..." << std::endl;
}
