//
// Created by apolline on 2/4/25.
//

#include "OSL_control.h"
#include "utils/check_ptr.h"

OSLControl::OSLControl(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("OSL control", 0.0125)  // Loop period of 0.0125s = 80Hz
    , robot_(robot) {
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
  _menu->set_code("osl");
  _menu->set_description("Control for the ankle OSL");
  _menu->add_item("s", "Stop motor", [this](std::string) {
    robot_->joints.elbow_flexion_KtechMG8016Ei6->stop_motor();
  });
  _menu->add_item("calib", "Calibrate OSL", [this](std::string) {
          this->calibration();
    });
  _menu->add_item("c", "Set the objectif current", [this](std::string arg) {
      objectif_current_ = std::stod(arg);
      std::cout << "Objectif current set to : " << objectif_current_ << std::endl;
    });
  _menu->add_item("a", "Read angle", [this](std::string) {
    angle_ = static_cast<float>(robot_->sensors.encoder_atm->get_enc()) * (360.0 / robot_->sensors.encoder_atm->ppr_) - angle_init_;
    std::cout << "Angle: " << angle_ << "°" << std::endl;
  });
  _menu->add_item("debug", "Debug OSL", [this](std::string) {
    while (1) {angle_ = static_cast<float>(robot_->sensors.encoder_atm->get_enc()) * (360.0 / robot_->sensors.encoder_atm->ppr_) - angle_init_;
std::cout << "Angle: " << angle_ << "°" << std::endl;}
    });

}

OSLControl::~OSLControl()
{
  robot_->joints.elbow_flexion_KtechMG8016Ei6->stop_motor();
	shutdown(sockfd_data_, 0);
  stop_and_join();
	close(sockfd_data_);
}

char OSLControl::getKeyPress() {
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

void OSLControl::calibration(){
std::cout << "Calibration angle foot: press s to set initial angle." << std::endl;
while (true){
    char ch = getKeyPress();
    if (ch == 's'){
      angle_init_ = static_cast<float>(robot_->sensors.encoder_atm->get_enc()) * (360.0 / robot_->sensors.encoder_atm->ppr_);
      break;
    }
  }
std::cout << "Calibration angle foot: press s to set max angle." << std::endl;
while (true) {
  char ch = getKeyPress();
  if (ch == 's') {
    angle_max_ = static_cast<float>(robot_->sensors.encoder_atm->get_enc()) * (360.0 / robot_->sensors.encoder_atm->ppr_) - angle_init_; // degree
    std::cout << "Max angle set to : " << angle_max_ << std::endl;
    break;
  }
}
  std::cout << "Calibration angle min: press s to set min angle." << std::endl;
while (true) {
  char ch = getKeyPress();
  if (ch == 's') {
    angle_min_ = static_cast<float>(robot_->sensors.encoder_atm->get_enc()) * (360.0 / robot_->sensors.encoder_atm->ppr_) - angle_init_;
    std::cout << "Min angle set to : " << angle_min_ << std::endl;
    break;
  }
}
  std::cout << "Calibration angle foot done." << std::endl;
  is_calib_ = true;
}

bool OSLControl::check_limits() {
  if (angle_ > angle_max_ - 2 || angle_ < angle_min_ + 2)
  {
    return false;
  }
  else
  {
    return true;
  }
}


bool OSLControl::setup()
{
    startTime_ = clock::now();
	  angle_ = static_cast<float>(robot_->sensors.encoder_atm->get_enc()) * (360.0 / robot_->sensors.encoder_atm->ppr_) - angle_init_;
return true;
}

void OSLControl::cleanup()
{
  std::cout << "Clean" << std::endl;
  robot_->joints.elbow_flexion_KtechMG8016Ei6->stop_motor();
  angle_ = static_cast<float>(robot_->sensors.encoder_atm->get_enc()) * (360.0 / robot_->sensors.encoder_atm->ppr_) - angle_init_;
}

void OSLControl::loop(double dt, clock::time_point time) {
  if (is_calib_ == false) {
    std::cout << "Do calibration before starting the control loop." << std::endl;
    stop();
  }
    switch (Mode_) {
      case 1:
        // control basic impedance
        control_current();
        break;
      default:
        control_current();
        break;
    }
}

void OSLControl::control_current() {
  // Observations and error
  angle_ = static_cast<float>(robot_->sensors.encoder_atm->get_enc()) * (360.0 / robot_->sensors.encoder_atm->ppr_) - angle_init_;

  if (!check_limits()) {
    std::cout << "Angle limit exceeded! Current stop." << std::endl;
    objectif_current_ = 0.0;
  }
  robot_->joints.elbow_flexion_KtechMG8016Ei6->set_current_safe(objectif_current_); // send current command with current and angle check
  if (send_mode_) {
     nlohmann::json_abi_v3_11_3::json data;
     data["obj_current"] = objectif_current_;
     data["curr_angle"] = angle_;
     data["curr_current"] = robot_->joints.elbow_flexion_KtechMG8016Ei6->get_current();

     // Convert JSON to string
     json_data_ = data.dump();

     // Send JSON data
     sendto(sockfd_data_, json_data_.c_str(), json_data_.size(), 0, (const struct sockaddr *)&serverAddr_, sizeof(serverAddr_));
  }
}

