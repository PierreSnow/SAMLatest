//
// Created by apolline on 04/03/2026.
//

#include "OSL.h"
#include "control/OSL_control.h"

namespace OSL {
    void FSM::fsm_simple_init(OSLControl* ctrl) {
        if (ctrl->first_) {
            ctrl->angle_ = ctrl->robot_->sensors.encoder_atm->get_angle() - ctrl->angle_init_;
            ctrl->angle_old_ = ctrl->angle_;
            ctrl->first_ = false;
            ctrl->currentState.actual = IDLE;
            ctrl->currentState.from = IDLE;
            ctrl->F_threshold_walking_ = ctrl->mass_ * 9.81 * 0.75;
            std::cout << "Initial state: IDLE" << std::endl;
        }
    }

    void FSM::fsm_simple(OSLControl* ctrl) {
        ctrl->robot_->sensors.insole_right->get_tot_f(ctrl->total_force_);
        update_state_simple(ctrl, ctrl->robot_->sensors.insole_right->is_H(), ctrl->robot_->sensors.insole_right->is_T(), ctrl->total_force_, ctrl->F_threshold_);
        switch (ctrl->currentState.actual) {
            case IDLE:
                if (ctrl->currentState.from == STANDING) {
                    ctrl->control_impedance_init();
                }
                ctrl->control_impedance();
                break;
            case STANDING:
                if (ctrl->currentState.from == IDLE) {
                    ctrl->control_impedance_init();
                    //ctrl->control_impedance_adaptive_init();
                }
                ctrl->control_impedance();
                //ctrl->control_impedance_adaptive();
                break;
            default:
                break;
        }
    }

        void FSM::update_state_simple(OSLControl* ctrl, bool H, bool T, float F, float F_threshold) {
            ctrl->currentState.from = ctrl->currentState.actual;
        //std::cout << "H: " << H << " T: " << T << " F: " << F << " F_thres: " << F_threshold << std::endl;
            if ((H or T) && F >= F_threshold) {
                if (ctrl->currentState.from == IDLE) {
                    ctrl->currentState.actual = STANDING;
                    std::cout << "Transition from IDLE to STANDING" << std::endl;
                }
            }
            else {
                if (ctrl->currentState.from == STANDING) {
                    ctrl->currentState.actual = IDLE;
                    std::cout << "Transition from STANDING to IDLE" << std::endl;
                }
            }
        }

    void FSM::fsm(OSLControl* ctrl) {
        update_state_simple(ctrl, ctrl->robot_->sensors.insole_right->is_H(), ctrl->robot_->sensors.insole_right->is_T(), ctrl->robot_->sensors.insole_right->get_tot_f(ctrl->total_force_), ctrl->F_threshold_);
        switch (ctrl->currentState.actual) {
            case IDLE:
                if (ctrl->currentState.from == STANDING) {
                    ctrl->control_impedance_init();
                }
                ctrl->control_impedance();
                break;
            case STANDING:
                if (ctrl->currentState.from == IDLE) {
                    ctrl->control_impedance_adaptive_init();
                }
                ctrl->control_impedance_adaptive();
                break;
            case SWING:
                ctrl->consigne_position_mode_ = 1;
                ctrl->cmd_angle_ = 0.0; // TO CHANGE
                ctrl->control_position();
                break;
            case EARLY_STANCE:
                ctrl->k_ = 0.0; // TO CHANGE
                ctrl->d_ = 0.0; // TO CHANGE
                ctrl->cmd_angle_ = 0.0; // TO CHANGE
                ctrl->control_impedance();
                break;
            case LATE_STANCE:
                ctrl->k_ = 0.0; // TO CHANGE
                ctrl->d_ = 0.0; // TO CHANGE
                ctrl->cmd_angle_ = 0.0; // TO CHANGE
                ctrl->control_impedance();
                break;
            default:
                break;
        }
    }

    void FSM::update_state(OSLControl* ctrl, bool H, bool T, float F, float F_threshold, float F_threshold_walking) {
        ctrl->currentState.from = ctrl->currentState.actual;
        if (H && T && F >= F_threshold) {
            if (ctrl->currentState.from == IDLE or ctrl->currentState.from == EARLY_STANCE) {
                ctrl->currentState.actual = STANDING;
                std::cout << "Transition from " << ctrl->currentState.from << " to " << ctrl->currentState.actual << std::endl;
            }
        }
        else if (!H && T && F >= F_threshold_walking) {
            if (ctrl->currentState.from == STANDING) {
                ctrl->currentState.actual = LATE_STANCE;
                std::cout << "Transition from " << ctrl->currentState.from << " to " << ctrl->currentState.actual << std::endl;
            }
        }
        else if (!H && !T) {
            if (ctrl->currentState.from == LATE_STANCE) {
                ctrl->currentState.actual = SWING;
                std::cout << "Transition from " << ctrl->currentState.from << " to " << ctrl->currentState.actual << std::endl;
            }
        }
        else if (H && !T && F < F_threshold) {
            if (ctrl->currentState.from == SWING) {
                ctrl->currentState.actual = EARLY_STANCE;
                std::cout << "Transition from " << ctrl->currentState.from << " to " << ctrl->currentState.actual << std::endl;
            }
        }
    }
}