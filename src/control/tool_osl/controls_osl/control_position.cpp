//
// Created by apolline on 04/03/2026.
//

#include "control/OSL_control.h"

void OSLControl::control_position() {
    // Goal
    clock::duration duration = clock::now() - startTime_;
    float t = static_cast<float>(std::chrono::duration_cast<std::chrono::milliseconds>(duration).count()) * 0.001; // time in s
    OSL::MODEL::set_position_consigne(t, this);
    // Observations and error
    angle_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
    error_angle_ = angle_consigne_ + angle_ref_ - angle_;

    if (!OSL::MODEL::check_limits(this)) {
        std::cout << "Angle limit exceeded! Current stop." << std::endl;
        velocity_consigne_motor_ = 0.0;
    }
    else {
        // Compute velocity command
        if (abs(error_angle_) <= epsilon_position_) {
            velocity_consigne_motor_ = 0.0;
        }
        else {
            velocity_consigne_motor_ = kp_position_ * error_angle_;
        }
        // Saturation
        if (velocity_consigne_motor_ > velocity_max_motor_) {
            velocity_consigne_motor_ = velocity_max_motor_;
        }
        else if (velocity_consigne_motor_ < -velocity_max_motor_) {
            velocity_consigne_motor_ = -velocity_max_motor_;
        }
    }
    // Send command
    motor_velocity_ = robot_->joints.elbow_flexion_KtechMF9010->set_velocity(velocity_consigne_motor_); // send velocity command
    if (send_mode_) {
        nlohmann::json_abi_v3_11_3::json data;
        data["obj_angle_ankle"] = angle_consigne_;
        data["angle_ankle"] = angle_;
        data["error_angle_ankle"] = error_angle_;
        data["obj_velocity_motor"] = velocity_consigne_motor_;
        data["time"] = t;
        data["motor_velocity"] = motor_velocity_;

        // Convert JSON to string
        json_data_ = data.dump();

        // Send JSON data
        try {
            sendto(sockfd_data_, json_data_.c_str(), json_data_.size(), 0, (const struct sockaddr *)&serverAddr_, sizeof(serverAddr_));
        }
        catch (...) {
            std::cerr << "Error sending UDP data" << std::endl;
        }
    }
}