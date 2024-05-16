#include "compensation_imu.h"
#include "algo/myocontrol.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <filesystem>

// indicate if optitrack is on
#define OPTITRACK 0

CompensationIMU::CompensationIMU(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("CompensationIMU", 0.0143)
    , _robot(robot)
    , _lambdaW("lambda wrist", BaseParam::ReadWrite, this, 5.)
    , _thresholdW("threshold wrist", BaseParam::ReadWrite, this, 5.)
    , _lambdaE("lambda elbow", BaseParam::ReadWrite, this, 0.)
    , _thresholdE("threshold elbow", BaseParam::ReadWrite, this, 5.)
    , _lt("_lt(cm)", BaseParam::ReadWrite, this, 40)
    , _lua("_lua(cm)", BaseParam::ReadWrite, this, 30)
    , _lfa("_lfa(cm)", BaseParam::ReadWrite, this, 35)
    , _lsh("_lsh(cm)", BaseParam::ReadWrite, this, -20)
{
    if (!(check_ptr(_robot->sensors.yellow_imu, _robot->joints.elbow_flexion, _robot->joints.hand) &&
          check_ptr(_robot->joints.wrist_pronation))) {
        throw std::runtime_error("Compensation IMU Control is missing components");
    }

    if (!_receiver.bind("0.0.0.0", 45453)) {
        critical() << "CompensationOptitrack: Failed to bind receiver";
    }

    _menu->set_description("CompensationIMU");
    _menu->set_code("imu");
    _menu->add_item("tare", "Tare IMUs", [this](std::string) { this->tare_IMU(); });
    _menu->add_item("pin", "Display Pin data", [this](std::string) { this->displayPin(); });
    _menu->add_item("calib", "Calibration", [this](std::string) { this->calibration(); });

    _menu->add_item(_robot->joints.wrist_pronation->menu());
    if (_robot->joints.elbow_flexion)
        _menu->add_item(_robot->joints.elbow_flexion->menu());
    if (_robot->joints.hand)
        _menu->add_item(_robot->joints.hand->menu());

    // threshold EMG
    _th_low[0] = 3000;
    _th_low[1] = 1500;

    _th_high[0] = 3000;
    _th_high[1] = 3000;
}

CompensationIMU::~CompensationIMU()
{
    if (_robot->joints.elbow_flexion)
        _robot->joints.elbow_flexion->forward(0);
    _robot->joints.wrist_pronation->forward(0);
    stop_and_join();
}

void CompensationIMU::tare_IMU()
{
    if (_robot->sensors.white_imu)
        _robot->sensors.white_imu->send_command_algorithm_init_then_tare();
    if (_robot->sensors.red_imu)
        _robot->sensors.red_imu->send_command_algorithm_init_then_tare();
    if (_robot->sensors.yellow_imu)
        _robot->sensors.yellow_imu->send_command_algorithm_init_then_tare();

    debug("Wait ...");

    std::this_thread::sleep_for(std::chrono::seconds(6));
    _robot->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ);
}

void CompensationIMU::displayPin()
{
    int pin_down_value = _robot->btn2;
    int pin_up_value = _robot->btn1;
    debug() << "PinUp: " << pin_up_value;
    debug() << "PinDown: " << pin_down_value;
}

void CompensationIMU::calibration()
{
    // ELBOW
    if (_robot->joints.elbow_flexion->is_calibrated() == false) {
        _robot->joints.elbow_flexion->calibrate();
    }
    if (_robot->joints.elbow_flexion->is_calibrated())
        debug() << "Calibration elbow: ok \n";

    //    if (protoCyb)
    //        _robot->joints.elbow_flexion->move_to(90, 20);
    //    else
    //        _robot->joints.elbow_flexion->move_to(-90, 20);
}

void CompensationIMU::processQuantumHand(int emg2, int emg1, int16_t btn_posture)
{
    static const unsigned int counts_after_mode_change = 15;
    static const unsigned int counts_btn = 1;
    static const unsigned int counts_before_bubble = 2;
    static const unsigned int counts_after_bubble = 10;
    static bool smoothly_changed_mode = false;
    static bool has_to_check_btn = false;
    static unsigned int mode_changed_counter = 0;
    static unsigned int btn_counter = 0;
    static unsigned int before_bubble_counter = 0;
    static unsigned int after_bubble_counter = 0;

    static int16_t posture_th1 = 9000;
    static int16_t posture_th2 = 17000;
    static int16_t posture_th3 = 25000;
    static int _th[2];
    _th[0] = 3500;
    _th[1] = 3500;

    static int posture = 0;

    if (mode_changed_counter > counts_after_mode_change) { //si on a laissé assez de temps après le changement de posture
        if (btn_posture < posture_th1) { //si on a bien relaché le bouton
            smoothly_changed_mode = true;
        }
        if (smoothly_changed_mode) { //si le bouton a bien été relaché depuis le dernier changement de mode
            if (has_to_check_btn) { //s'il s'est écoulé suffisamment de temps depuis la dernière contraction
                if (btn_posture > posture_th1) { //si appui sur le bouton
                    if (btn_counter > counts_btn) { //si le bouton est maintenu assez longtemps
                        btn_counter = 0;
                        mode_changed_counter = 0;
                        smoothly_changed_mode = false;
                        _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
                        if (btn_posture > posture_th3) {
                            _robot->joints.hand_quantum->makeContraction(QuantumHand::TRIPLE_CONTRACTION);
                            posture = 3;
                        } else if (btn_posture > posture_th2) {
                            _robot->joints.hand_quantum->makeContraction(QuantumHand::DOUBLE_CONTRACTION);
                            posture = 2;
                        } else {
                            _robot->joints.hand_quantum->makeContraction(QuantumHand::CO_CONTRACTION);
                            posture = 1;
                        }
                    } else {
                        btn_counter++;
                    }
                } else {
                    btn_counter = 0;
                    if (emg1 > _th[0] && emg2 < emg1) {
                        ++before_bubble_counter;
                        if (posture == 2) {
                            _robot->joints.hand_quantum->makeContraction(QuantumHand::SHORT_CONTRACTION, 1, 2); //fermer main lentement
                        } else if (posture == 1) {
                            _robot->joints.hand_quantum->makeContraction(QuantumHand::SHORT_CONTRACTION, 1, 4); //fermer main rapidement
                        } else {
                            _robot->joints.hand_quantum->makeContraction(QuantumHand::SHORT_CONTRACTION, 1, 3); //fermer main très rapidement
                        }
                    } else if (emg2 > _th[1] && emg1 < emg2) {
                        ++before_bubble_counter;
                        _robot->joints.hand_quantum->makeContraction(QuantumHand::SHORT_CONTRACTION, 2, 4); //ouvrir main rapidement
                    } else if (emg1 < _th[0] && emg2 < _th[1]) {
                        _robot->joints.hand_quantum->makeContraction(QuantumHand::STOP);
                        before_bubble_counter = 0;
                    }

                    if (before_bubble_counter > counts_before_bubble) {
                        has_to_check_btn = false;
                        after_bubble_counter = 0;
                    }
                }
            } else {
                if (emg1 > _th[0] && emg2 < emg1) {
                    after_bubble_counter = 0;
                    if (posture == 2) {
                        _robot->joints.hand_quantum->makeContraction(QuantumHand::SHORT_CONTRACTION, 1, 2); //fermer main lentement
                    } else if (posture == 1) {
                        _robot->joints.hand_quantum->makeContraction(QuantumHand::SHORT_CONTRACTION, 1, 4); //fermer main rapidement
                    } else {
                        _robot->joints.hand_quantum->makeContraction(QuantumHand::SHORT_CONTRACTION, 1, 3); //fermer main très rapidement
                    }
                } else if (emg2 > _th[1] && emg1 < emg2) {
                    after_bubble_counter = 0;
                    _robot->joints.hand_quantum->makeContraction(QuantumHand::SHORT_CONTRACTION, 2, 4); //ouvrir main rapidement
                } else if (emg1 < _th[0] && emg2 < _th[1]) {
                    _robot->joints.hand_quantum->makeContraction(QuantumHand::STOP);
                    ++after_bubble_counter;
                }

                if (after_bubble_counter > counts_after_bubble) {
                    has_to_check_btn = true;
                }
            }
        }
    } else
        mode_changed_counter++;
}

bool CompensationIMU::setup()
{
    // ADC setup
    _param_file = std::ifstream("myo_thresholds");
    if (!_param_file.good()) {
        critical() << "Failed to open myo_thresholds file. Using defau_lt values instead.";
    } else {
        std::string number_string;
        for (uint16_t i = 0; i < _n_electrodes; i++) {
            std::getline(_param_file, number_string);
            _th_low[i] = std::stoi(number_string);
        }
        for (uint16_t i = 0; i < _n_electrodes; i++) {
            std::getline(_param_file, number_string);
            _th_high[i] = std::stoi(number_string);
        }
    }
    _param_file.close();

    // Prosthesis setup
    _robot->joints.wrist_pronation->set_encoder_position(0);

    if (saveData) {
        std::string filename("compensationIMU");
        std::string suffix;

        int cnt = 0;
        std::string extension(".txt");
        do {
            ++cnt;
            suffix = "_" + std::to_string(cnt);
        } while (std::filesystem::exists(filename + suffix + extension));

        _file = std::ofstream(filename + suffix + extension);
        if (!_file.good()) {
            critical() << "Failed to open" << (filename + suffix + extension);
            return false;
        }
        _need_to_write_header = true;
    }
    _cnt = 0.;
    _start_time = clock::now();
    _emg[0] = 0;
    _emg[1] = 0;

    return true;
}

void CompensationIMU::loop(double dt, clock::time_point time)
{
    int init_cnt = 10;
    //    debug() << "cnt : " << _cnt;
    double timeWithDe_lta = (time - _start_time).count();

#if OPTITRACK
    _robot->sensors.optitrack->update();
    optitrack_data_t data = _robot->sensors.optitrack->get_last_data();
    debug() << "Rigid Bodies: " << data.nRigidBodies;
#endif
    double debugData[10];

    if (saveData) {
        if (_need_to_write_header) {
            _file << " time, pinUp, pinDown,";
            _file << " qWhite.w, qWhite.x, qWhite.y, qWhite.z, qRed.w, qRed.x, qRed.y, qRed.z,";
            _file << " qYellow.w, qYellow.x, qYellow.y, qYellow.z,";
            _file << " phi wrist, theta wrist, wrist angle, wristAngVel, lambdaW, thresholdW, wristEncoder,";
            _file << " nbRigidBodies";

#if OPTITRACK
            for (int i = 0; i < data.nRigidBodies; i++) {
                _file << ", ID, bTrackingValid, fError, qw, qx, qy, qz, x, y, z";
            }
#endif
            _file << "\r\n";
            _need_to_write_header = false;
        }
    }

    double qWhite[4], qRed[4], qYellow[4];
    if (_robot->sensors.white_imu)
        _robot->sensors.white_imu->get_quat(qWhite);
    if (_robot->sensors.red_imu)
        _robot->sensors.red_imu->get_quat(qRed);
    if (_robot->sensors.yellow_imu)
        _robot->sensors.yellow_imu->get_quat(qYellow);

    //    printf("qYellow: %lf; %lf; %lf; %lf\n", qYellow[0], qYellow[1], qYellow[2], qYellow[3]);
    //    printf("qWhite: %lf; %lf; %lf; %lf\n", qWhite[0], qWhite[1], qWhite[2], qWhite[3]);

    qWhite_record.w() = qWhite[0];
    qWhite_record.x() = qWhite[1];
    qWhite_record.y() = qWhite[2];
    qWhite_record.z() = qWhite[3];

    qYellow_record.w() = qYellow[0];
    qYellow_record.x() = qYellow[1];
    qYellow_record.y() = qYellow[2];
    qYellow_record.z() = qYellow[3];

    /// WRIST
    double wristAngleEncoder = _robot->joints.wrist_pronation->read_encoder_position();
    double elbowAngleEncoder = 0.;
    int boolBuzz = 0;
    double beta = 0.;
    if (_cnt % 100 == 0) {
        // generate random number for buzzer
        boolBuzz = rand() % 2;
        printf("boolBuzz: %d\n", boolBuzz);
        if (boolBuzz == 1)
            _robot->user_feedback.buzzer->makeNoise(Buzzer::STANDARD_BUZZ);
    }

    if (_robot->joints.elbow_flexion) {
        elbowAngleEncoder = _robot->joints.elbow_flexion->read_encoder_position();
        if (protoCyb) {
            beta = -_robot->joints.elbow_flexion->pos() * M_PI / 180.;
        } else {
            beta = _robot->joints.elbow_flexion->pos() * M_PI / 180.;
        }
        law_elbowAndWrist(init_cnt, debugData, beta);
    } else {
        law_wristOnly(init_cnt, debugData);
    }

    int pin_down_value = _robot->btn2;
    int pin_up_value = _robot->btn1;

    if (saveData) {
        _file << timeWithDe_lta << ' ' << pin_down_value << ' ' << pin_up_value << ' ' << boolBuzz << ' ' << _emg[0] << ' ' << _emg[1];
        _file << ' ' << qWhite[0] << ' ' << qWhite[1] << ' ' << qWhite[2] << ' ' << qWhite[3] << ' ' << qRed[0] << ' ' << qRed[1] << ' ' << qRed[2] << ' ' << qRed[3];
        _file << ' ' << qYellow[0] << ' ' << qYellow[1] << ' ' << qYellow[2] << ' ' << qYellow[3];
        _file << ' ' << debugData[0] << ' ' << debugData[1] << ' ' << debugData[2] << ' ' << debugData[3] << debugData[4] << ' ' << debugData[5] << ' ' << debugData[6] << ' ' << debugData[7] << ' ' << debugData[8];
        _file << ' ' << _lambdaW << ' ' << _thresholdW << ' ' << wristAngleEncoder;
        if (_robot->joints.elbow_flexion) {
            _file << ' ' << _lambdaE << ' ' << _thresholdE << ' ' << elbowAngleEncoder;
        }

#if OPTITRACK
        _file << ' ' << data.nRigidBodies;
        for (int i = 0; i < data.nRigidBodies; i++) {
            _file << ' ' << data.rigidBodies[i].ID << ' ' << data.rigidBodies[i].bTrackingValid << ' ' << data.rigidBodies[i].fError;
            _file << ' ' << data.rigidBodies[i].qw << ' ' << data.rigidBodies[i].qx << ' ' << data.rigidBodies[i].qy << ' ' << data.rigidBodies[i].qz;
            _file << ' ' << data.rigidBodies[i].x << ' ' << data.rigidBodies[i].y << ' ' << data.rigidBodies[i].z;
        }
#endif
        _file << std::endl;
    }

    ++_cnt;
    //    std::cout << std::chrono::duration_cast<std::chrono::milliseconds>(time.time_since_epoch()).count() << "ms" << std::endl;
}

void CompensationIMU::law_elbowAndWrist(int init_cnt, double debugData[], double beta)
{
    /// HAND
    static int16_t hand_btn;
    _emg[0] = _robot->sensors.adc0->readADC_SingleEnded(2);
    _emg[1] = _robot->sensors.adc0->readADC_SingleEnded(3);
    hand_btn = _robot->sensors.adc1->readADC_SingleEnded(0);
    processQuantumHand(_emg[0], _emg[1], hand_btn);

    /// CONTROL
    if (_cnt == 0) {
        _lawimuWE.initialization(_lt, _lua, _lfa, _lsh);
        printf("Elbow and Wrist\n");
    } else if (_cnt <= init_cnt) {
        _lawimuWE.recordInitialPosition(qYellow_record, qWhite_record, _cnt, init_cnt);

        _lawimuWE.moveToIdealFrames(qYellow_record, _cnt, init_cnt);
    } else {

        _lawimuWE.computeAxis(qYellow_record, qWhite_record);
        //// compute Rotation matrices
        _lawimuWE.rotationMatrices(qWhite_record);
        /// Compute end-effector coordinates with compensation  motions
        _lawimuWE.new_coordEE(_lt, _lua, _lfa, _lsh, beta);
        /// Compute elbow velocity
        _lawimuWE.computeBetaDot(_lua, _lfa, _lambdaE, _thresholdE * M_PI / 180, beta);
        _lawimuWE.display(_cnt);
        // Compute wrist ang. velocity
        _lawimuWE.computeWristVel(_lambdaW, _thresholdW * M_PI / 180);

        /// Send elbow velocity
        if (protoCyb) {
            _robot->joints.elbow_flexion->set_velocity_safe(-_lawimuWE.getBetaDot_deg());
        } else {
            _robot->joints.elbow_flexion->set_velocity_safe(_lawimuWE.getBetaDot_deg());
        }

        /// Send wrist velocity
        _robot->joints.wrist_pronation->set_velocity_safe(_lawimuWE.getWristVel());
    }
    // Write debug data file
    _lawimuWE.writeDebugData(debugData, beta);
}

void CompensationIMU::law_wristOnly(int init_cnt, double debugData[])
{
    if (_cnt == 0) {
        _lawimu.initialization();
        printf("Wrist Only \n");
    } else if (_cnt <= init_cnt) {
        _lawimu.initialPositions(qYellow_record, _cnt, init_cnt);
    } else {
        _lawimu.rotationMatrices(qYellow_record);
        _lawimu.controlLawWrist(_lambdaW, _thresholdW * M_PI / 180);

        _robot->joints.wrist_pronation->set_velocity_safe(_lawimu.returnWristVel_deg());
        //        _robot->joints.wrist_pronation->forward(40);

        if (_cnt % 50 == 0) {
            _lawimu.displayData();
        }
    }

    _lawimu.writeDebugData(debugData);
}

void CompensationIMU::cleanup()
{
    _robot->joints.wrist_pronation->forward(0);
    if (_robot->joints.elbow_flexion)
        _robot->joints.elbow_flexion->forward(0);
    if (saveData)
        _file.close();
}
