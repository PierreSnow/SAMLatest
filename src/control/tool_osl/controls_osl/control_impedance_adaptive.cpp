//
// Created by apolline on 04/03/2026.
//

#include "control/OSL_control.h"

void OSLControl::control_impedance_adaptive_init() {
  if (first_) {
    angle_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
    angle_old_ = angle_;
    k_ = k_min_;
    d_ = d_min_;
    angle_consigne_ = cmd_angle_ + angle_ref_; // remap consigne
    angle_imp_ref_ = angle_consigne_;
    objectif_angle_ = angle_consigne_;
    angle_old_ = angle_;
    robot_->sensors.insole_right->get_cop_x(cop_x_);
    cop_x_f_old_ = cop_x_;
    cop_x_f_ = cop_x_;
    first_ = false;
  }
}

void OSLControl::control_impedance_adaptive() {
  // Goal
  clock::duration duration = clock::now() - startTime_;
  float t = static_cast<float>(std::chrono::duration_cast<std::chrono::milliseconds>(duration).count()) * 0.001; // time in s

  // Observations and error angle
  angle_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
  error_angle_ = objectif_angle_ - angle_;

  // Update angle reference
  angle_imp_ref_ += - delta_ * error_angle_ + delta2_ * (angle_consigne_ - angle_imp_ref_);
  if (mode_ref_ == true) {
    objectif_angle_ = angle_imp_ref_;
  }
  else {objectif_angle_ = angle_consigne_;}

  // Compute speed angle
  speed_angle_ = (angle_ - angle_old_) / dt_; // degree/s
  speed_angle_ = speed_angle_filter_.process(speed_angle_); // filter speed

  // Compute CoP jerk
  // Get CoP
  robot_->sensors.insole_right->get_cop_x(cop_x_);
  cop_x_f_ = cop_filter_.process(cop_x_); // filter CoP
  // Compute velocity CoP
  cop_x_v_ = (cop_x_f_ - cop_x_f_old_) / dt_;
  cop_x_v_f_ = vcop_filter_.process(cop_x_v_); // filter velocity CoP
  // Compute acceleration CoP
  cop_x_a_ = (cop_x_v_f_ - cop_x_v_f_old_) / dt_;
  cop_x_a_f_ = acop_filter_.process(cop_x_a_); // filter acceleration CoP
  // Compute jerk CoP
  cop_x_j_ = abs(cop_x_a_f_ - cop_x_a_f_old_) / dt_;
  cop_x_j_f_ = alpha_jcop_ * cop_x_j_ + (1 - alpha_jcop_) * cop_x_j_f_; // filter jerk CoP

  // Compute k and b depending on the cop position
  k_ = beta_ * cop_x_j_f_ - gamma_ + k_old_;

  // Saturation
  if (k_ > k_max_){
    k_ = k_max_;
  }
  if (k_ < k_min_){
    k_ = k_min_;
  }

  // Remap k between b_min and b_max
  d_ = d_min_ + (k_ - k_min_) * (d_max_ - d_min_) / (k_max_ - k_min_);
  if (mode_d_ == 1) {d_ = 0.0;}

  // Compute current command
  // Impedance
  impedance_torque_ = (k_ * error_angle_ - d_ * speed_angle_) * mass_; // N.m
  // Feedforward
  if (mode_ff_==true){
  feedforward_torque_ += a_ * error_angle_ - (1 - mu_) * feedforward_torque_old_; // N.m
  } else {feedforward_torque_ = 0.0;}
  torque_consigne_ = impedance_torque_ + feedforward_torque_;
  current_cmd_motor_ = OSL::MODEL::compute_cmd_current(torque_consigne_, angle_); // cmd lktech

   // Set leds color
  robot_->user_feedback.leds->colormapGreenRed(abs(torque_consigne_), 0.0, 6.0, 2);
  robot_->user_feedback.leds->colormapGreenRed(k_, k_min_, k_max_, 1);
  robot_->user_feedback.leds->colormapGreenRed(d_, d_min_, d_max_, 0);

  // Save old values
  cop_x_f_old_ = cop_x_f_;
  cop_x_v_f_old_ = cop_x_v_f_;
  cop_x_a_f_old_ = cop_x_a_f_;
  k_old_ = k_;
  angle_old_ = angle_;
  feedforward_torque_old_ = feedforward_torque_;

  // Send command
  temp_ = robot_->joints.elbow_flexion_KtechMF9010->set_current_safe(current_cmd_motor_);
  if (temp_ >= temp_max_) {
    robot_->user_feedback.leds->setLedColor(3, Led::red);
    std::cout << "Warning : temperature close to max temperature : "<< temp_ << "°C" << std::endl;
  } else {
    robot_->user_feedback.leds->setLedColor(3, Led::green);
  }
  robot_->user_feedback.leds->sendAllBytes();
  // Log data
  if (send_mode_) {
    nlohmann::json_abi_v3_11_3::json data;
    data["angle_consigne"] = angle_consigne_;
    data["angle_ankle"] = angle_;
    data["angle_ref_ankle"] = angle_ref_;
    data["angle_ref_impedance"] = angle_imp_ref_;
    data["error_angle_ankle"] = error_angle_;
    data["speed_angle_ankle"] = speed_angle_;
    data["cop_x"] = cop_x_;
	data["cop_x_f"] = cop_x_f_;
    data["vcop_x"] = cop_x_v_;
    data["vcop_x_f"] = cop_x_v_f_;
    data["acop_x"] = cop_x_a_;
    data["acop_x_f"] = cop_x_a_f_;
    data["jcop_x"] = cop_x_j_;
    data["jcop_x_f"] = cop_x_j_f_;
    data["impedance_torque"] = impedance_torque_;
	data["feedforward_torque"] = feedforward_torque_;
    data["torque_consigne"] = torque_consigne_;
    data["Cmd_motor"] = current_cmd_motor_;
    data["time"] = t;
    data["temperature"] = temp_;
    data["k"] = k_;
    data["d"] = d_;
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
      std::cerr << "Error sending UDP data" << std::endl;
    }
  }
}