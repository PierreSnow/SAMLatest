//
// Created by apolline on 04/03/2026.
//

#include "control/OSL_control.h"

void OSLControl::control_impedance_init() {
  if (first_) {
    angle_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
    angle_old_ = angle_;
    mode_insole_ = robot_->sensors.insole_right->is_connected();
    if (!mode_insole_){std::cout << "Warning : insole right not connected, FSM simple will not work properly." << std::endl;}
    first_ = false;
  }
}

void OSLControl::control_impedance() {
  // Goal
  clock::duration duration = clock::now() - startTime_;
  float t = static_cast<float>(std::chrono::duration_cast<std::chrono::milliseconds>(duration).count()) * 0.001; // time in s
  angle_consigne_ = cmd_angle_ + angle_ref_; // remap consigne

  // Observations and error
  angle_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
  error_angle_ = angle_consigne_ - angle_;

  // Compute speed angle
  speed_angle_ = (angle_ - angle_old_) / dt_; // degree/s
  speed_angle_ = speed_angle_filter_.process(speed_angle_); // filter speed
  angle_old_ = angle_;

  // Compute current command
  impedance_torque_ = (k_ * error_angle_ - d_ * speed_angle_) * mass_; // N.m
  integral_torque_ += error_angle_ * dt_; // Nm.s
  total_torque_ = impedance_torque_ + i_ * integral_torque_; // N.m
  current_cmd_motor_ = OSL::MODEL::compute_cmd_current(total_torque_, angle_); // cmd lktech
  robot_->user_feedback.leds->colormapGreenRed(total_torque_, 0.0, 100.0, 2);

  // Check temperature
  temp_ = robot_->joints.elbow_flexion_KtechMF9010->set_current_safe(current_cmd_motor_);
  if (temp_ >= temp_max_) {
    robot_->user_feedback.leds->setLedColor(3, Led::red);
    std::cout << "Warning : temperature close to max temperature : "<< temp_ << "°C" << std::endl;
  } else {
    robot_->user_feedback.leds->setLedColor(3, Led::green);
  }
  robot_->user_feedback.leds->sendAllBytes();

  // Update external sensor
  OSL::MODEL::update_external_sensor(this);

  // Log data
  if (send_mode_) {
    nlohmann::json_abi_v3_11_3::json data;
    data["obj_angle_ankle"] = angle_consigne_;
    data["angle_ankle"] = angle_;
    data["angle_ref_ankle"] = angle_ref_;
    data["error_angle_ankle"] = error_angle_;
    data["speed_angle_ankle"] = speed_angle_;
    data["impedance_torque"] = impedance_torque_;
    data["integral_torque"] = integral_torque_;
    data["total_torque"] = total_torque_;
    data["Cmd_motor"] = current_cmd_motor_;
    data["time"] = t;
    data["temperature"] = temp_;
    data["k"] = k_;
    data["d"] = d_;
    data["i"] = i_;
    data["State"] = currentState.actual;
    data["State_from"] = currentState.from;
    data["imu_tibia"] = imu_tibia_acc_;
    data["imu_treadmill"] = imu_treadmill_acc_;
    data["treadmill"] = treadmill_data_;
    data["optitrack"] = optitrack_;


    // Convert JSON to string
    json_data_ = data.dump();

    // Send JSON data
    try {
      sendto(sockfd_data_, json_data_.c_str(), json_data_.size(), 0, (const struct sockaddr *)&serverAddr_, sizeof(serverAddr_));
    }
    catch (...) {
      std::cout << "Error sending UDP data" << std::endl;
    }
  }
}