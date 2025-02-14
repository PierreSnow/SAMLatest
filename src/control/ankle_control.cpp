//
// Created by apolline on 2/4/25.
//

#include "ankle_control.h"
#include "utils/check_ptr.h"

AnkleControl::AnkleControl(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Ankle control", 0.05)  // Loop period of 0.05s = 20Hz
    , robot_(robot)
{
    if (!check_ptr(robot_->sensors.adc3) ){
        throw std::runtime_error("FSR are missing components");
    }

    _menu->set_code("AnkleControl");
    _menu->set_description("Angle control with FSR");

}

AnkleControl::~AnkleControl()
{
    robot_->joints.elbow_flexion_KtechMG4010i36->stop_motor();
    stop_and_join();
}

char AnkleControl::getKeyPress() {
  struct termios oldt, newt;
  char ch;
  tcgetattr(STDIN_FILENO, &oldt); // Get current terminal attributes
  newt = oldt;
  newt.c_lflag &= ~(ICANON | ECHO); // Disable line buffering and echo
  tcsetattr(STDIN_FILENO, TCSANOW, &newt);
  ch = getchar(); // Get key press
  tcsetattr(STDIN_FILENO, TCSANOW, &oldt); // Restore terminal settings
  return ch;
}

bool AnkleControl::setup()
{
    startTime_ = clock::now();
    initFSR_back_ = robot_->sensors.adc3->readADC_SingleEnded(0);
    initFSR_front_ = robot_->sensors.adc3->readADC_SingleEnded(2);

    std::cout << "Calibration part: FSR back init = " << initFSR_back_ << " FSR front init = " << initFSR_front_ << std::endl;

    std::cout << "Calibration part: put ankle in the init pos and press s" << std::endl;
    while (true){
      char ch = getKeyPress();
      if (ch == 's'){
        robot_->joints.elbow_flexion_KtechMG4010i36->init_encoder();
        break;
      }
    }

    std::cout << "Calibration part: put max angle positive and press s" << std::endl;
    while (true){
      char ch = getKeyPress();
      if (ch == 's'){
        angle_max_ = robot_->joints.elbow_flexion_KtechMG4010i36->pos();
        std::cout << "max angle = " << angle_max_ << std::endl;
        break;
      }
    }
    std::cout << "Calibration part: put min angle negative and press s" << std::endl;
    while (true){
      char ch = getKeyPress();
      if (ch == 's'){
        angle_min_ = robot_->joints.elbow_flexion_KtechMG4010i36->pos();
        std::cout << "min angle = " << angle_min_ << std::endl;
        break;
      }
    }
    std::cout << "Calibration part: replacement à 0°" << std::endl;
    current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->pos();
    while(current_angle_ < 0){
      current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(20.0);
      //std::cout << "Current Angle : " << current_angle_ << std::endl;
    }
    current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(0.0);
    std::cout << "Ready to go" << std::endl;
    return true;
}

void AnkleControl::cleanup()
{
}

void AnkleControl::loop(double dt, clock::time_point time)
{
    // Read FSR values
    force_back_ = robot_->sensors.adc3->readADC_SingleEnded(0) - initFSR_back_;
    force_front_ = robot_->sensors.adc3->readADC_SingleEnded(2) - initFSR_front_;
    if (force_back_<0){force_back_=0;}
    if (force_front_<0){force_front_=0;}
    //current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->pos();
    // std::cout << "Force back: " << force_back_ << " Force front: " << force_front_ << std::endl;
    // std::cout << "Current angle: " << current_angle_ << std::endl;

    // Compute the angle objectif
    // If we are on the heel
    if (abs(force_back_) > abs(force_front_) + epsilon){
      objectif_angle_ = objectif_angle_ + 1.0;
      if(objectif_angle_ > angle_max_){
        objectif_angle_ = angle_max_;}
      }
    else if (abs(force_front_) > abs(force_back_) + epsilon){
      objectif_angle_ = objectif_angle_ - 1.0;
      if(objectif_angle_ < angle_min_){
        objectif_angle_ = angle_min_;}
      }
    else{
      objectif_angle_ = 0.0;
      }
    // std::cout << "Objectif angle = " << objectif_angle_ << std::endl;

      // Set the velocity to reach the objectif angle
      error_angle_ = objectif_angle_ - current_angle_;
      // std::cout << "Error angle: " << error_angle_ << std::endl;
      if (error_angle_ > 1){
        current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(10.0);
      }
      else if (error_angle_ < -1){
        current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(-10.0);
      }
      else{
        current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(0.0);
      }

    // Stop the motor
    char ch = getKeyPress();
    if (ch == 's'){
      std::cout << "Stop motor" << std::endl;
      robot_->joints.elbow_flexion_KtechMG4010i36->stop_motor();
      stop_and_join();
    }

    // Read NGIMU
    // Tibias
    std::cout << "read NGIMU : " << std::endl;
    float acc_tibias[3];
    float qTibias[4];
    if (robot_->sensors.tibias_ngimu) {
        robot_->sensors.tibias_ngimu->get_acc(acc_tibias);
        acc_tibias_[0] = acc_tibias[0];
        acc_tibias_[1] = acc_tibias[1];
        acc_tibias_[2] = acc_tibias[2];
        robot_->sensors.tibias_ngimu->get_quat(qTibias);
        qTibias_.w() = qTibias[0];
        qTibias_.x() = qTibias[1];
        qTibias_.y() = qTibias[2];
        qTibias_.z() = qTibias[3];
        std::cout << "Tibias acceleration :  x :" << acc_tibias[0] << " y :" << acc_tibias[1] << " z :" << acc_tibias[2] << std::endl;
        std::cout << "Tibias quaternion : w :" << qTibias[0] << " x :" << qTibias[1] << " y :" << qTibias[2] << " z :" << qTibias[3] << std::endl;
    }
    // Foot
    float acc_foot[3];
    float qFoot[4];
    if (robot_->sensors.foot_ngimu) {
        robot_->sensors.foot_ngimu->get_acc(acc_foot);
        acc_foot_[0] = acc_foot[0];
        acc_foot_[1] = acc_foot[1];
        acc_foot_[2] = acc_foot[2];
        robot_->sensors.tibias_ngimu->get_quat(qFoot);
        qFoot_.w() = qFoot[0];
        qFoot_.x() = qFoot[1];
        qFoot_.y() = qFoot[2];
        qFoot_.z() = qFoot[3];
        std::cout << "Foot acceleration :  x :" << acc_foot[0] << " y :" << acc_foot[1] << " z :" << acc_foot[2] << std::endl;
        std::cout << "Foot quaternion : w :" << qFoot[0] << " x :" << qFoot[1] << " y :" << qFoot[2] << " z :" << qFoot[3] << std::endl;
    }


}