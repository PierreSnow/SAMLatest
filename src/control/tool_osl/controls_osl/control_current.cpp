//
// Created by apolline on 04/03/2026.
//

#include "control/OSL_control.h"

void OSLControl::control_current() {
    // Goal
    clock::duration duration = clock::now() - startTime_;
    float t = static_cast<float>(std::chrono::duration_cast<std::chrono::milliseconds>(duration).count()) * 0.001; // time in s
    OSL::MODEL::set_current_consigne(t, this);

    // Observations and error -> Closed loop in motor
    angle_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
    error_current_ = current_consigne_ - current_;
    current_cmd_motor_ = current_consigne_;
    current_ = robot_->joints.elbow_flexion_KtechMF9010->set_current_safe(current_cmd_motor_); // send current command with current and angle check

    if (send_mode_) {
        nlohmann::json_abi_v3_11_3::json data;
        data["obj_current"] = current_consigne_;
        data["error_current"] = error_current_;
        data["motor_current"] = current_;
        data["curr_angle"] = angle_;
        data["time"] = t;

        // Convert JSON to string
        json_data_ = data.dump();

        // Send JSON data
        sendto(sockfd_data_, json_data_.c_str(), json_data_.size(), 0, (const struct sockaddr *)&serverAddr_, sizeof(serverAddr_));
    }
}