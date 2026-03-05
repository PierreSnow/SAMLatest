//
// Created by apolline on 2/4/25.
//

#include "../moteur_tests.h"
#include "utils/check_ptr.h"

MoteurTests::MoteurTests(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Moteur Tests", 0.0125)  // Loop period of 0.0125s = 80Hz
    , robot_(robot)
{

    // Menu
    _menu->set_code("MoteurTests");
    _menu->set_description("Tests motor ankle and platform");
    _menu->add_item("s", "Stop motor", [this](std::string) {
		//if(Mode_==1){robot_->joints.elbow_flexion_KtechMG8016Ei6->stop_motor();}
		//else if(Mode_==2){robot_->joints.elbow_flexion_KtechMG4010i36->stop_motor();}
		//else if(Mode_==3){robot_->joints.platform_acc->motor_platform.forward(0);}
		});
    _menu->add_item("motor", "Select the motor to test : 1 = big Ktech, 2 = little ktech, 3 = maxon", [this](std::string arg) {
      Mode_ = std::stoi(arg);
      std::cout << "Motor selected : " << Mode_ << std::endl;
    });
    _menu->add_item("bode", "Compute Bode", [this](std::string) {
        this->compute_bode();
      });
    _menu->add_item("amp", "Set the amplitude of the sine wave (deg/s or inc/s)", [this](std::string arg) {
        amp_ = std::stod(arg);
        std::cout << "Amplitude set to : " << amp_ << std::endl;
      });
}

MoteurTests::~MoteurTests()
{
    stop_and_join();
}

bool MoteurTests::setup()
{
    startTime_ = clock::now();
    i_ = 0,
    loop_count_ = 0;
return true;
}

void MoteurTests::cleanup()
{
  std::cout << "Clean" << std::endl;
  loop_count_ = 0;
  if(Mode_==1){
  //robot_->joints.elbow_flexion_KtechMG8016Ei6->stop_motor();
  }
  else if(Mode_==2){
    //robot_->joints.elbow_flexion_KtechMG4010i36->stop_motor();
    }
  else if(Mode_==3){
    //robot_->joints.platform_acc->motor_platform.forward(0);
    }
}

void MoteurTests::loop(double dt, clock::time_point time) {
    std::cout << "Loop count: " << loop_count_ << std::endl;
    if (loop_count_>=loop_max_){loop_count_=0; go_=false;}
    if (go_==true){
    if(Mode_==1){
        red_ = 6;  }
    else if(Mode_==2){
        red_ = 36;  }
	else if(Mode_==3){
		amp_ = 2048./11.;
		red_ = 1;}
    t_[loop_count_] = std::chrono::duration<double>(time - initTime_).count();
    std::cout << "t: " << t_[loop_count_] << std::endl;
    u_[loop_count_] =  amp_ *  cos(2 * M_PI * f_ * t_[loop_count_]);
    v_[loop_count_] = red_ * amp_ * 2 * M_PI * f_ * sin(2 * M_PI * f_ * t_[loop_count_]);
    if(Mode_==1){
    //y_[loop_count_] = robot_->joints.elbow_flexion_KtechMG8016Ei6->set_velocity(v_[loop_count_]);
    //a_[loop_count_] = robot_->joints.elbow_flexion_KtechMG8016Ei6->pos();
    }
    else if(Mode_==2){
     // y_[loop_count_] = robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(v_[loop_count_]);
     // a_[loop_count_] = robot_->joints.elbow_flexion_KtechMG4010i36->pos();
      }
	else if(Mode_==3){
	//  robot_->joints.platform_acc->motor_platform.set_velocity(v_[loop_count_]);
	//  y_[loop_count_] = robot_->joints.platform_acc->motor_platform.get_speed_value() / 11.;
    //  a_[loop_count_] = robot_->joints.platform_acc->motor_platform.get_enc_value() / 11.;
	}
    loop_count_++;}
}

void MoteurTests::compute_bode() {
    std::string m = std::to_string(Mode_);
  start();
  std::cout << "Compute Bode" << std::endl;
    u_.resize(loop_max_);
    y_.resize(loop_max_);
    a_.resize(loop_max_);
    t_.resize(loop_max_);
    v_.resize(loop_max_);
  for (auto freq : freqs_){
      std::ofstream file("bode_m_" + m + "_f_" + std::to_string(int(freq))+ ".csv");
      file << "t,u,a,v,y\n";

      f_ = freq;
      std::cout << "Frequency: " << f_ << " Hz" << std::endl;
      bode_point_.frequency = f_;
      std::cout << "Starting " << std::endl;
      loop_count_ = 0;
      initTime_ = clock::now();
      go_=true;
      usleep(2100000);
      std::cout << go_ << std::endl;
      for (int i = 0; i < loop_max_; i++) {
        file << t_[i] << "," << u_[i] << "," << a_[i] << "," << v_[i] << "," << y_[i] << "\n";
      }
      file.close();}
      std::cout << "End " << std::endl;
      stop_and_join();
}


