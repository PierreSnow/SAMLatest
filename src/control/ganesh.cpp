//
// Created by apolline on 2/4/25.
//

#include "ganesh.h"
#include "utils/check_ptr.h"
#include "ui/visual/led.h"

Ganesh::Ganesh(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Ankle control", 0.0125)  // Loop period of 0.0125s = 80Hz
    , robot_(robot)
{
    // Create the UDP socket server
    if((sockfd_data_ = socket(AF_INET, SOCK_DGRAM,0))<0){
      throw std::runtime_error("UDP server creation failed");
    }
    // Configure server address
    memset(&serverAddr_, 0, sizeof(serverAddr_));
    serverAddr_.sin_family = AF_INET;
    serverAddr_.sin_port = htons(8080);
    inet_pton(AF_INET, "10.0.0.21", &serverAddr_.sin_addr);

    // Menu
    _menu->set_code("ankle");
    _menu->set_description("Control for the baby ankle");
    _menu->add_item("s", "Stop motor", [this](std::string) {
      robot_->joints.elbow_flexion_KtechMG4010i36->stop_motor();
    });
    _menu->add_item("i", "Init encoder kteck", [this](std::string) {
            robot_->joints.elbow_flexion_KtechMG4010i36->init_encoder();
            std::cout << "Encoder initialized" << std::endl;
      });
    _menu->add_item("a", "Read ankle angle", [this](std::string) {
            robot_->joints.elbow_flexion_KtechMG4010i36->set_current2(0.0);
            double p = robot_->joints.elbow_flexion_KtechMG4010i36->state_.angle;
            std::cout << "Angle ankle : " << p << " °" << std::endl;
      });

    _menu->add_item("k", "Set the proportional gain", [this](std::string arg) {
        k_ = std::stod(arg);
        std::cout << "Proportional gain k_ set to : " << k_ << std::endl;
      });
    _menu->add_item("b", "Set the derivative gain", [this](std::string arg) {
        d_ = std::stod(arg);
        std::cout << "Derivative gain b_ set to : " << d_ << std::endl;
      });
    _menu->add_item("consigne", "Set the consigne angle", [this](std::string arg) {
      consigne_angle_ = std::stod(arg);
      std::cout << "Consigne angle set to : " << consigne_angle_ << std::endl;
    });
  _menu->add_item("l", "Set leds ", [this](std::string) {
    robot_->user_feedback.leds->setLedColor(0, Led::purple);
    robot_->user_feedback.leds->setLedColor(1, Led::cyan);
    robot_->user_feedback.leds->sendAllBytes();
   });
  _menu->add_item("home", "Go to init postion", [this](std::string) {
    robot_->joints.elbow_flexion_KtechMG4010i36->set_current2(0.0);
    current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->state_.angle;
    error_angle_ = 0.0 - current_angle_;
    std::cout << "Current angle : " << current_angle_ << " °, error : " << error_angle_ << " °" << std::endl;
    while (abs(error_angle_)>0.01) {
      std::cout << "Current angle : " << current_angle_ << " °, error : " << error_angle_ << " °" << std::endl;
      robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(error_angle_ * 12.0); // send velocity command
      current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->state_.angle;
      error_angle_ = 0.0 - current_angle_;
    }
    robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(0.0);
    current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->state_.angle;
    std::cout << "Go to init position done : "<< current_angle_ << " °" << std::endl;
    });
  _menu->add_item("mb", "Set mode b to 1 for b=0, 2 for b mapping and 0 to b cst ", [this](std::string arg) {
    mode_d_ = std::stoi(arg);
   });
  _menu->add_item("beta", "Set beta ", [this](std::string arg) {
  beta_ = std::stod(arg);
 });
  _menu->add_item("gamma", "Set gamma ", [this](std::string arg) {
gamma_ = std::stod(arg);
});
  _menu->add_item("kf", "Set feedforward mode ", [this](std::string arg) {
kf_ = std::stod(arg);
});
  _menu->add_item("alpha", "Set alpha ", [this](std::string arg) {
a_ = std::stod(arg);
    std::cout << "Alpha set to : " << a_ << std::endl;
});
  _menu->add_item("mu", "Set mu ", [this](std::string arg) {
mu_ = std::stod(arg);
    std::cout << "Mu set to : " << mu_ << std::endl;
});
  _menu->add_item("ref", "Set mode ref ", [this](std::string arg) {
mode_ref_ = std::stoi(arg);
  std::cout << "Mode ref set to : " << mode_ref_ << std::endl;
});
  _menu->add_item("var", "Show variable value", [this](std::string arg) {
  std::cout << "Kp : " << k_ << " | Kd : " << " | Beta : " << beta_ << " | Gamma : " << gamma_ << " | Alpha : " << a_ << " | Mu : " << mu_ << " | Delta : " << delta_ << " | Delta2 : " << delta2_ << std::endl;
  });
}

Ganesh::~Ganesh()
{
  robot_->joints.elbow_flexion_KtechMG4010i36->stop_motor();
	shutdown(sockfd_data_, 0);
  stop_and_join();
	close(sockfd_data_);
}

char Ganesh::getKeyPress() {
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

void Ganesh::set_consigne_angle(double consigne_angle){
  consigne_angle_ = consigne_angle;
  std::cout << "Consigne angle set to : " << consigne_angle_ << std::endl;
}

bool Ganesh::setup()
{
    startTime_ = clock::now();
    robot_->joints.elbow_flexion_KtechMG4010i36->set_current2(0.0);
	  current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->state_.angle;
    ref_angle_ = consigne_angle_;
    speed_angle_ = 0.0;
    vangle_filter_.init(5, 1/dt_); // cutoff frequency of 15Hz

return true;
}

void Ganesh::cleanup()
{
  loop_count_ = 0;
  robot_->joints.elbow_flexion_KtechMG4010i36->set_current2(0.0);
  first_ = true; // reset the first loop flag
  old_angle_ = current_angle_;
  robot_->user_feedback.leds->setLedColor(0, Led::purple);
  robot_->user_feedback.leds->setLedColor(1, Led::cyan);
  robot_->user_feedback.leds->sendAllBytes();
  consigne_angle_ = 0.0;
  ref_angle_ = consigne_angle_;
  speed_angle_ = 0.0;
  feedforward_torque_ = 0.0;
  std::cout << "Clean" << std::endl;
}

void Ganesh::loop(double dt, clock::time_point time) {
        if (first_) {
          if (mode_var_) {k_ = k_min_; d_ = d_min_;} // init only if variable mode
          robot_->joints.elbow_flexion_KtechMG4010i36->set_current2(0.0);
          std::cout << "Angle : " << robot_->joints.elbow_flexion_KtechMG4010i36->state_.angle << " Speed : " << robot_->joints.elbow_flexion_KtechMG4010i36->state_.velocity<< std::endl;
          first_= false;
        }
        control();
}

void Ganesh::control() {
  // Observations
  clock::duration duration = clock::now() - startTime_;
  float t = static_cast<float>(std::chrono::duration_cast<std::chrono::milliseconds>(duration).count()) * 0.001; // time in s
  current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->state_.angle; // read the current angle
  if (abs(current_angle_) > 100.0) {
    std::cout << " Control failed  : " << current_angle_ << std::endl;
    stop();
  }

  speed_real_ = robot_->joints.elbow_flexion_KtechMG4010i36->state_.velocity;
  speed_angle_ = vangle_filter_.process(robot_->joints.elbow_flexion_KtechMG4010i36->state_.velocity);

  // Compute error
  objectif_angle_ = consigne_angle_;
  error_angle_ = objectif_angle_ - current_angle_;

  // Update angle ref
  ref_angle_ += -delta_ * error_angle_ + delta2_ * (consigne_angle_ - ref_angle_);
  if (mode_ref_ == true) {objectif_angle_ = ref_angle_;}

  // Compute k and b
  if (mode_var_==true) {
    k_ = beta_ * error_angle_ - gamma_ + k_old_;

    // Saturation
    if (k_ > k_max_){k_ = k_max_;}
    if (k_ < k_min_){k_ = k_min_;}

    // Remap k between b_min and b_max
    if (mode_d_ == 1) {d_ = 0.0;}
    else if (mode_d_ == 2){d_ = d_min_ + (k_ - k_min_) * (d_max_ - d_min_) / (k_max_ - k_min_);}

    // Set leds color
    robot_->user_feedback.leds->colormapGreenRed(k_, k_min_, k_max_, 0);
    robot_->user_feedback.leds->colormapGreenRed(d_, d_min_, d_max_, 1);
    robot_->user_feedback.leds->sendAllBytes();
  }
  else {
    // Set leds color
    robot_->user_feedback.leds->setLedColor(0, Led::purple);
    robot_->user_feedback.leds->setLedColor(1, Led::cyan);
    robot_->user_feedback.leds->sendAllBytes();
  }

  // Compute torque
  impedance_torque_ = k_ * error_angle_ - d_ * speed_angle_; // impedance control
  feedforward_torque_ += a_ * error_angle_ - (1 - mu_) * oldfeedforward_torque_; // feedforward control
  objectif_torque_ = impedance_torque_ + kf_ * feedforward_torque_; // torque in Nm

  // Compute current
  objectif_current_ =  1000 * objectif_torque_ / kc_; // curnt in mA, cst from datasheet of Ktech MG4010i36
  // Max torque is 18N.m so max current is 18N.m * 1000 / 9 = 2000mA
  if (objectif_current_ > 2000){objectif_current_ = 2000;}
  if (objectif_current_ < -2000){objectif_current_ = -2000;}

  robot_->joints.elbow_flexion_KtechMG4010i36->set_current2(static_cast<int>(objectif_current_)); // set current in mA

  // Save value
  k_old_ = k_;
  oldfeedforward_torque_ = feedforward_torque_;
  old_angle_ = current_angle_;

  if (send_mode_) {
     // std::cout << "Send data to " << (struct sockaddr*)&serverAddr_ << std::endl;
     nlohmann::json_abi_v3_11_3::json data;
     data["impedance_torque"] = impedance_torque_;
     data["feedforward_torque"] = feedforward_torque_;
     data["obj_torque"] = objectif_torque_;
     data["obj_current"] = objectif_current_;
     data["obj_angle"] = objectif_angle_;
     data["ref_angle"] = ref_angle_;
     data["curr_angle"] = current_angle_;
     data["err_angle"] = error_angle_;
     data["speed_angle"] = speed_angle_;
     data["k_"] = k_;
     data["d_"] = d_;
     data["v_consigne"] = robot_->joints.platform_acc->v_c_;
	   data["v_platform"] = robot_->joints.platform_acc->v_platform_;
     data["trigger"] = robot_->joints.platform_acc->start_;
     data["time"] = t;

     // Convert JSON to string
     json_data_ = data.dump();

     // Send JSON data
     sendto(sockfd_data_, json_data_.c_str(), json_data_.size(), 0, (const struct sockaddr *)&serverAddr_, sizeof(serverAddr_));
  }
}

