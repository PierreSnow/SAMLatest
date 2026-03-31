//
// Created by apolline on 2/4/25.
//

#include "OSL_control.h"
#include "utils/check_ptr.h"

OSLControl::OSLControl(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("OSL control", 0.0125)  // Loop period of 0.0125s = 80Hz
    , robot_(robot) {

  // Create the UDP socket server
  OSL::MODEL::setupUDPServer(this);

  // Menu
  OSL::MODEL::setupMenu(this);

  //LEDS
  robot_->user_feedback.leds->setLedColor(0, Led::blue);
  robot_->user_feedback.leds->setLedColor(1, Led::yellow);
  robot_->user_feedback.leds->setLedColor(2, Led::orange);
  robot_->user_feedback.leds->setLedColor(3, Led::cyan);
  robot_->user_feedback.leds->sendAllBytes();

}

OSLControl::~OSLControl()
{
  robot_->joints.elbow_flexion_KtechMF9010->stop_motor();
	shutdown(sockfd_data_, 0);
  stop_and_join();
	close(sockfd_data_);
}

void OSLControl::calibration(){
  mode_insole_ = robot_->sensors.insole_right->is_connected();
  robot_->joints.elbow_flexion_KtechMF9010->stop_motor();
std::cout << "Calibration angle foot: press s or button to set encoder to zero." << std::endl;
while (true){
    if (btn_mode_==true) {
      btn_osl_.state = static_cast<int>(robot_->btn1);
      if (btn_osl_.state==0 && btn_osl_.old_state == 1) {
        angle_init_ = robot_->sensors.encoder_atm->get_angle();
        angle_min_ = 0.0; // OSL between 0 and 15 degree
        btn_osl_.old_state =0;
        break;
      }
      btn_osl_.old_state = btn_osl_.state;
    } else {
      char ch = OSL::MODEL::getKeyPress();
      if (ch == 's'){
        angle_init_ = robot_->sensors.encoder_atm->get_angle();
        angle_min_ = 0.0; // OSL between 0 and 15 degree
        break;
      }
    }
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
std::cout << "Calibration angle foot: press s or button to set max angle." << std::endl;
while (true) {
  if (btn_mode_==true) {
    btn_osl_.state = static_cast<int>(robot_->btn1);
    if (btn_osl_.state == 0 && btn_osl_.old_state == 1){
      angle_max_ = robot_->sensors.encoder_atm->get_angle() - angle_init_; // degree
      std::cout << "Max angle set to : " << angle_max_ << std::endl;
      btn_osl_.old_state = 0;
      break;
    }
    btn_osl_.old_state = btn_osl_.state;
  } else {
    char ch = OSL::MODEL::getKeyPress();
    if (ch == 's') {
      angle_max_ = robot_->sensors.encoder_atm->get_angle() - angle_init_; // degree
      std::cout << "Max angle set to : " << angle_max_ << std::endl;
      break;
    }
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
}
  std::cout << "Calibration angle ref zero: press s or button to set ref angle to zero." << std::endl;
while (true) {
  if (btn_mode_==true) {
    btn_osl_.state = static_cast<int>(robot_->btn1);
    if (btn_osl_.state == 0 && btn_osl_.old_state == 1) {
      angle_ref_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
      std::cout << "Ref angle set to : " << angle_ref_ << std::endl;
      btn_osl_.old_state = 0;
      break;
      }
      btn_osl_.old_state = btn_osl_.state;
  }
  else {
      char ch = OSL::MODEL::getKeyPress();
      if (ch == 's') {
        angle_ref_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
        std::cout << "Ref angle set to : " << angle_ref_ << std::endl;
        break;
      }
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
}
  if ((angle_max_ - angle_min_ < 10.0) or (angle_max_ - angle_min_ > 15.0)) {
    std::cout << "Calibration error: angle max and min not good." << std::endl;
    is_calib_ = false;
  }
  else {

    std::cout << "Calibration good : press s or button when you are ready to go to ref angle." << std::endl;

    while (true) {
      if (btn_mode_==true) {
        btn_osl_.state = static_cast<int>(robot_->btn1);
        if (btn_osl_.state == 0 && btn_osl_.old_state == 1) {
          btn_osl_.old_state = 0;
          break;
        }
        btn_osl_.old_state = btn_osl_.state;
      } else {
        char ch = OSL::MODEL::getKeyPress();
        if (ch == 's') {
          break;
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    angle_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
    error_angle_ = angle_ref_ - angle_;
    while (abs(error_angle_)>epsilon_position_) {
      velocity_consigne_motor_ = kp_position_ * error_angle_;
      motor_velocity_ = robot_->joints.elbow_flexion_KtechMF9010->set_velocity(velocity_consigne_motor_); // send velocity command
      angle_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
      error_angle_ = angle_ref_ - angle_;
    }
    robot_->joints.elbow_flexion_KtechMF9010->set_velocity(0.0);
    //robot_->joints.elbow_flexion_KtechMF6010->set_current_safe(0.0);
    angle_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
    robot_->user_feedback.leds->setLedColor(0, Led::purple);
    robot_->user_feedback.leds->setLedColor(1, Led::purple);
    robot_->user_feedback.leds->setLedColor(2, Led::purple);
    robot_->user_feedback.leds->sendAllBytes();
    std::cout << "Calibration angle foot done : Ref -> " << angle_ref_ << "° | Angle -> " << angle_ << "°" << std::endl;
    if (mode_insole_) {
      std::cout << "Calibration insole foot: press s or button and wait until insole calibration done." << std::endl;

      while (true){
        if (btn_mode_==true) {
          btn_osl_.state = static_cast<int>(robot_->btn1);
          if (btn_osl_.state == 0 && btn_osl_.old_state == 1) {
            std::cout << "Calibrating insole right..." << std::endl;
            robot_->sensors.insole_right->set_calib_status(true);
            btn_osl_.old_state = 0;}
          btn_osl_.old_state = btn_osl_.state;
        }
        else {
          char ch = OSL::MODEL::getKeyPress();
          if (ch == 's'){
            std::cout << "Calibrating insole right..." << std::endl;
            robot_->sensors.insole_right->set_calib_status(true);
          }
        }
        if (robot_->sensors.insole_right->is_calib()==true) {
          std::cout << " End calibration insole" << std::endl;
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
    }
    is_calib_ = true;
    std::cout << "Calibration done : you can start the control loop." << std::endl;
  }
}


bool OSLControl::setup()
{
  startTime_ = clock::now();
	angle_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
  speed_angle_filter_.init(5, 1/dt_); // cutoff frequency of 15Hz
  cop_filter_.init(5, 1/dt_); // cutoff frequency of 5Hz
  vcop_filter_.init(5, 1/dt_); // cutoff frequency of 10Hz
  acop_filter_.init(5, 1/dt_); // cutoff frequency of 15Hz
  jcop_filter_.init(5, 1/dt_); // cutoff frequency of 15Hz
return true;
}

void OSLControl::cleanup()
{
  current_ = 0.0;
  current_cmd_motor_ = 0.0;
  speed_angle_filter_.reset();
  cop_filter_.reset();
  vcop_filter_.reset();
  acop_filter_.reset();
  jcop_filter_.reset();
  robot_->joints.elbow_flexion_KtechMF9010->set_velocity(0.0);
  //temp_ = robot_->joints.elbow_flexion_KtechMF6010->set_current_safe(0.0);
  if (temp_ >= temp_max_) {
    robot_->user_feedback.leds->setLedColor(3, Led::red);
    std::cout << "Warning : temperature close to max temperature : "<< temp_ << "°C" << std::endl;
  } else {
    robot_->user_feedback.leds->setLedColor(3, Led::green);
  }
  //robot_->joints.elbow_flexion_KtechMF6010->stop_motor();
  cop_x_v_ = 0.0;
  cop_x_v_f_ = 0.0;
  cop_x_v_f_old_ = 0.0;
  cop_x_a_ = 0.0;
  cop_x_a_f_ = 0.0;
  cop_x_a_f_old_ = 0.0;
  cop_x_j_ = 0.0;
  cop_x_j_f_ = 0.0;
  k_old_ = k_min_;
  //k_ = k_min_;
  //d_ = d_min_;
  speed_angle_ = 0.0;
  feedforward_torque_ = 0.0;
  impedance_torque_ = 0.0;
  integral_torque_ = 0.0;
  first_ = true; // reset the first loop flag
  robot_->user_feedback.leds->setLedColor(1, Led::purple);
  robot_->user_feedback.leds->setLedColor(2, Led::purple);
  robot_->user_feedback.leds->setLedColor(0, Led::purple);
  robot_->user_feedback.leds->sendAllBytes();
  start_ = false;
  first_btn_warn_ = false;
  btn_osl_.old_state = 1;
  btn_osl_.state = 1;
  std::cout << "Clean" << std::endl;
}

void OSLControl::loop(double dt, clock::time_point time) {
  robot_->sensors.optitrack->update();
  if (is_calib_ == false) {
    std::cout << "Do calibration before starting the control loop." << std::endl;
    stop();
  }
  if (btn_mode_==true) {
    btn_osl_.old_state = btn_osl_.state;
    btn_osl_.state = static_cast<int>(robot_->btn1);
  }

  if (btn_osl_.state==0 && btn_osl_.old_state==1 && start_ == true && btn_mode_ == true) {
    std::cout << "Stop control loop" << std::endl;
    start_ = false;
    btn_osl_.old_state = 0;
    stop();
  }
  else if (btn_osl_.state==0 && btn_osl_.old_state==1 && start_ == false && btn_mode_ == true) {
    std::cout << "Start control loop" << std::endl;
    btn_osl_.old_state = 0;
    start_ = true;
  }
  else if (btn_mode_ == false) {
    start_ = true;
  }
  else if (btn_osl_.state == 1 && start_ == false && btn_mode_ == true && first_btn_warn_ == false) {
    std::cout << "Press button to start the control loop." << std::endl;
    first_btn_warn_ = true;
  }

  if (start_==true) {
    switch (Mode_) {
      case 1:
        // control current for bandwith
        control_current();
        break;
      case 2:
        // control velocity for bandwith
        control_position();
        break;
      case 3:
        // control impedance
        control_impedance_init();
        control_impedance();
        break;
      case 4:
        // control impedance adaptive
        control_impedance_adaptive_init();
        control_impedance_adaptive();
        break;

      case 5:
        // FSM simple
        OSL::FSM::fsm_simple_init(this);
        OSL::FSM::fsm_simple(this);
        break;

      default:
        control_current();
        break;
    }
  }
}