//
// Created by apolline on 04/03/2026.
//

#include "OSL.h"
#include "control/OSL_control.h"

namespace OSL {
  float MODEL::compute_cmd_current(float torque, double angle) {
    float angle_rad = (13.0 - angle) * (M_PI / 180.0); // Convert angle to radians + remap
    // Find theta 2 : cf .py of the model
    float theta2 = a_th2 * angle_rad + b_th2;
    // Find theta 3 : cf .py of the model
    float theta3 = a_th3 * angle_rad * angle_rad + b_th3 * angle_rad + c_th3;
    // find theta4 : cf .py of the model (rempap)
    float theta4 = -1.10343966375003 * angle_rad + 2.00408565866921;
    // Find torque motor : cf .py of the model
    float torque_motor = (torque/reduc) * (r2*sin(theta3 - theta2))/(r4*sin(theta3 - theta4)); // N.m
    // Compute final cmd : cf .csv of experimental data
    return torque_motor * a_cmd;
  }

  void MODEL::setupMenu(OSLControl* ctrl) {
    ctrl->_menu->set_code("osl");
    ctrl->_menu->set_description("Control for the ankle OSL");
    ctrl->_menu->add_item("s", "Stop motor", [ctrl](std::string) {
ctrl->robot_->joints.elbow_flexion_KtechMF9010->stop_motor();
});
    ctrl->_menu->add_item("calib", "Calibrate OSL", [ctrl](std::string) {
            ctrl->calibration();
      });
    ctrl->_menu->add_item("c", "Set the objectif current", [ctrl](std::string arg) {
        ctrl->cmd_current_ = std::stof(arg);
        std::cout << "Objectif current set to : " << ctrl->cmd_current_ << std::endl;
      });
    ctrl->_menu->add_item("e", "Set init angle", [ctrl](std::string) {
        ctrl->angle_init_ = ctrl->robot_->sensors.encoder_atm->get_angle();
        std::cout << "Init angle set " << std::endl;
      });
    ctrl->_menu->add_item("r", "Set ref angle (Set init need to be set before)", [ctrl](std::string) {
      ctrl->angle_ref_ = ctrl->robot_->sensors.encoder_atm->get_angle() - ctrl->angle_init_;
      std::cout << "Ref angle set to : " << ctrl->angle_ref_ << std::endl;
    });
    ctrl->_menu->add_item("a", "Read angle", [ctrl](std::string) {
      ctrl->angle_ = ctrl->robot_->sensors.encoder_atm->get_angle() - ctrl->angle_init_;
      std::cout << "Angle: " << ctrl->angle_ << "°" << std::endl;
    });
    ctrl->_menu->add_item("mass", "Set mass subject", [ctrl](std::string arg) {
    ctrl->mass_ = std::stof(arg);
    std::cout << "Mass set to : " << ctrl->mass_ << " kg" << std::endl;
  });
    ctrl->_menu->add_item("ct", "Set calib True", [ctrl](std::string) {
    ctrl->is_calib_ = true;
    std::cout << "Warning : is_calib = true without real calibration" << std::endl;
  });

    ctrl->_menu->add_item("f", "Set frequence for angle consigne", [ctrl](std::string arg) {
      ctrl->freq_ = std::stof(arg);
      std::cout << "Frequency set to : " << ctrl->freq_ << " Hz" << std::endl;
    });
    ctrl->_menu->add_item("t", "Set torque", [ctrl](std::string arg) {
      float t = std::stof(arg);
    ctrl->angle_ = ctrl->robot_->sensors.encoder_atm->get_angle() - ctrl->angle_init_;
    float c = compute_cmd_current(t, ctrl->angle_);
    ctrl->robot_->joints.elbow_flexion_KtechMF9010->set_current_safe(c);
      std::cout << "Cmd for torque set to : " << c << " for angle : " << ctrl->angle_ << " °" << std::endl;
    });
    ctrl->_menu->add_item("k_p", "Set gain for control position", [ctrl](std::string arg) {
      ctrl->kp_position_ = std::stof(arg);
      std::cout << "kp_position_ set to : " << ctrl->kp_position_ << std::endl;
    });
    ctrl->_menu->add_item("k", "Set gain k for control impedance", [ctrl](std::string arg) {
    ctrl->k_ = std::stof(arg);
    std::cout << "k_ set to : " << ctrl->k_ << std::endl;
    });
    ctrl->_menu->add_item("d", "Set gain d for control impedance", [ctrl](std::string arg) {
    ctrl->d_ = std::stof(arg);
    std::cout << "d_ set to : " << ctrl->d_ << std::endl;
    });
    ctrl->_menu->add_item("i", "Set gain i for control impedance + integral", [ctrl](std::string arg) {
    ctrl->i_ = std::stof(arg);
    std::cout << "i_ set to : " << ctrl->i_ << std::endl;
    });
    ctrl->_menu->add_item("ff", "Set feedforward mode -> 1: active 0: remove", [ctrl](std::string arg) {
    ctrl->mode_ff_ = std::stoi(arg);
    });
    ctrl->_menu->add_item("alpha", "Set alpha for ff mode", [ctrl](std::string arg) {
  ctrl->a_ = std::stod(arg);
      std::cout << "Alpha set to : " << ctrl->a_ << std::endl;
  });
    ctrl->_menu->add_item("mu", "Set mu for ff mode", [ctrl](std::string arg) {
  ctrl->mu_ = std::stod(arg);
      std::cout << "Mu set to : " << ctrl->mu_ << std::endl;
  });
    ctrl->_menu->add_item("ref", "Set mode ref angle change -> 1: active 0: remove: ", [ctrl](std::string arg) {
    ctrl->mode_ref_ = std::stoi(arg);
    std::cout << "Mode ref set to : " << ctrl->mode_ref_ << std::endl;
  });
    ctrl->_menu->add_item("beta", "Set beta for k law", [ctrl](std::string arg) {
     ctrl->beta_ = std::stod(arg);
     std::cout << "Beta set to : " << ctrl->beta_ << std::endl;
    });
    ctrl->_menu->add_item("gamma", "Set gamma for k law", [ctrl](std::string arg) {
  ctrl->gamma_ = std::stod(arg);
  std::cout << "Gamma set to : " << ctrl->gamma_ << std::endl;
  });
    ctrl->_menu->add_item("delta", "Set delta for angle ref imp change", [ctrl](std::string arg) {
     ctrl->delta_ = std::stod(arg);
   std::cout << "Delta set to : " << ctrl->delta_ << std::endl;
    });
    ctrl->_menu->add_item("delta2", "Set delta2 for angle ref imp change", [ctrl](std::string arg) {
  ctrl->delta2_ = std::stod(arg);
  std::cout << "Delta2 set to : " << ctrl->delta2_ << std::endl;
  });
    ctrl->_menu->add_item("print", "Print all gain", [ctrl](std::string) {
      std::cout << "kp_position_ : " << ctrl->kp_position_ << std::endl;
      std::cout << "k_ : " << ctrl->k_ << std::endl;
      std::cout << "d_ : " << ctrl->d_ << std::endl;
      std::cout << "i_ : " << ctrl->i_ << std::endl;
    std::cout << "mass_ : " << ctrl->mass_ << std::endl;
      std::cout << "mode control : " << ctrl->Mode_ << std::endl;
      std::cout << "mode d : " << ctrl->mode_d_ << std::endl;
      std::cout << "beta : " << ctrl->beta_ << std::endl;
      std::cout << "gamma : " << ctrl->gamma_ << std::endl;
      std::cout << "feedforward mode : " << ctrl->mode_ff_ << std::endl;
      std::cout << "alpha ff : " << ctrl->a_ << std::endl;
      std::cout << "mu ff : " << ctrl->mu_ << std::endl;
      std::cout << "mode ref angle change : " << ctrl->mode_ref_ << std::endl;
      std::cout << "delta : " << ctrl->delta_ << std::endl;
      std::cout << "delta2 : " << ctrl->delta2_ << std::endl;
    });
    ctrl->_menu->add_item("m", "Set mode control : 1:Current 2:Position 3:Impedance", [ctrl](std::string arg) {
      ctrl->Mode_ = std::stoi(arg);
      std::cout << "Mode control set to : " << ctrl->Mode_ << std::endl;
    });
    ctrl->_menu->add_item("current", "Set current", [ctrl](std::string arg) {
      ctrl->robot_->joints.elbow_flexion_KtechMF9010->set_current_safe(std::stof(arg));
      std::cout << "Current cmd set to : " << std::stof(arg) << std::endl;
    });
    ctrl->_menu->add_item("mp", "Set mode position control : 1:Cst 2:Sinus ", [ctrl](std::string arg) {
      ctrl->consigne_position_mode_ = std::stoi(arg);
      std::cout << "Mode control posiion set to : " << ctrl->consigne_position_mode_ << std::endl;
    });
    ctrl->_menu->add_item("mc", "Set mode current control : 1:Cst 2:Sinus ", [ctrl](std::string arg) {
    ctrl->consigne_current_mode_ = std::stoi(arg);
    std::cout << "Mode control current set to : " << ctrl->consigne_current_mode_ << std::endl;
    });
    ctrl->_menu->add_item("btn", "Set button mode -> 1: active 0: remove", [ctrl](std::string arg) {
    ctrl->btn_mode_ = std::stoi(arg);
std::cout << "Mode button set to : " << ctrl->btn_mode_ << std::endl;
});
    ctrl->_menu->add_item("insole_mode", "Set insole mode -> 1: active 0: remove", [ctrl](std::string arg) {
    ctrl->mode_insole_ = std::stoi(arg);
std::cout << "Mode insole set to : " << ctrl->mode_insole_ << std::endl;
});
    ctrl->_menu->add_item("q", "Set the objectif angle", [ctrl](std::string arg) {
      ctrl->cmd_angle_ = std::stof(arg);
      std::cout << "Objectif angle set to : " << ctrl->cmd_angle_ << std::endl;
    });
    ctrl->_menu->add_item("temp", "Read temperature motor", [ctrl](std::string) {
     ctrl->temp_ = ctrl->robot_->joints.elbow_flexion_KtechMF9010->set_current_safe(0.0);
     std::cout << "Temperature motor : " << ctrl->temp_ << " °C" << std::endl;
    });
    ctrl->_menu->add_item("home", "Go to init postion", [ctrl](std::string) {
      ctrl->angle_ = ctrl->robot_->sensors.encoder_atm->get_angle() - ctrl->angle_init_;
      ctrl->error_angle_ = ctrl->angle_ref_ - ctrl->angle_;
      while (abs(ctrl->error_angle_)>ctrl->epsilon_position_) {
        ctrl->velocity_consigne_motor_ = ctrl->kp_position_ * ctrl->error_angle_;
        ctrl->motor_velocity_ = ctrl->robot_->joints.elbow_flexion_KtechMF9010->set_velocity(ctrl->velocity_consigne_motor_); // send velocity command
        ctrl->angle_ = ctrl->robot_->sensors.encoder_atm->get_angle() - ctrl->angle_init_;
        ctrl->error_angle_ = ctrl->angle_ref_ - ctrl->angle_;
      }
      ctrl->robot_->joints.elbow_flexion_KtechMF9010->set_velocity(0.0);
      //ctrl->robot_->joints.elbow_flexion_KtechMF6010->set_current_safe(0.0);
      std::cout << "Go to init position done." << std::endl;
      });
  }

  char MODEL::getKeyPress() {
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

  bool MODEL::check_limits(OSLControl* ctrl) {
    if (ctrl->angle_ > ctrl->angle_max_ - 0.1 || ctrl->angle_ < ctrl->angle_min_ + 0.1)
    {
      return false;
    }
    else
    {
      return true;
    }
  }

  void MODEL::setupUDPServer(OSLControl* ctrl) {
    // Create the UDP socket server
    if((ctrl->sockfd_data_ = socket(AF_INET, SOCK_DGRAM,0))<0){
      throw std::runtime_error("UDP server creation failed");
    }
    // Configure server address
    memset(&(ctrl->serverAddr_), 0, sizeof(ctrl->serverAddr_));
    ctrl->serverAddr_.sin_family = AF_INET;
    ctrl->serverAddr_.sin_port = htons(8080);
    inet_pton(AF_INET, "10.0.0.21", &(ctrl->serverAddr_).sin_addr);
  }

  void MODEL::set_position_consigne(float t, OSLControl* ctrl) {
    switch (ctrl->consigne_position_mode_) {
      case 1:
        // Echelon de 1s
        if (t <= 1.0) {
          ctrl->angle_consigne_ = ctrl->cmd_angle_;
        }
        else {
          std::cout << "Position consigne stop" << std::endl;
          ctrl->stop();
        }
        break;
      case 2:
        // sinus during 4 T
        if (t <= 4 / ctrl->freq_) {
          ctrl->angle_consigne_ = ctrl->cmd_angle_ * sin(2 * M_PI * ctrl->freq_ * t);
        }
        else {
          std::cout << "Position consigne stop" << std::endl;
          ctrl->stop();
        }
        break;
      default:
        // Echelon de 1s
        if (t <= 1.0) {
          ctrl->angle_consigne_ = ctrl->cmd_angle_;
        }
        else {
          std::cout << "Position consigne stop" << std::endl;
          ctrl->stop();
        }
        break;
    }
  }

  void MODEL::set_current_consigne(float t, OSLControl* ctrl) {
    switch (ctrl->consigne_current_mode_) {
      case 1:
        // Echelon de 15s
        if (t <= 1.0) {
          ctrl->current_consigne_ = ctrl->cmd_current_;
        }
        else {
          std::cout << "Current consigne stop" << std::endl;
          ctrl->stop();
        }
        break;
      case 2:
        // sinus during 4 T
        if (t <= 4 / ctrl->freq_) {
          ctrl->current_consigne_ = ctrl->cmd_current_ * sin(2 * M_PI * ctrl->freq_ * t);
        }
        else {
          std::cout << "Current consigne stop" << std::endl;
          ctrl->stop();
        }
        break;
      default:
        // Echelon de 1s
        if (t <= 1.0) {
          ctrl->current_consigne_ = ctrl->cmd_current_;
        }
        else {
          std::cout << "Current consigne stop" << std::endl;
          ctrl->stop();
        }
        break;
    }

  }

  void MODEL::update_external_sensor(OSLControl* ctrl) {
    // IMU data
    ctrl->robot_->sensors.tibias_ngimu->get_acc_l(ctrl->imu_tibia_acc_);
    ctrl->robot_->sensors.foot_ngimu->get_acc_l(ctrl->imu_treadmill_acc_);

    // treadmill
    ctrl->treadmill_data_ = ctrl->robot_->sensors.treadmill->get_data_treadmill();

    // Optitrack
    auto data = ctrl->robot_->sensors.optitrack->get_last_data();
    for (auto& rb : data.rigidBodies) {
      ctrl->optitrack_[rb.ID] = {{"x", rb.x}, {"y", rb.y}, {"z", rb.z}, {"qx", rb.qx}, {"qy", rb.qy}, {"qz", rb.qz}, {"qw", rb.qw}};
    }
  }

}