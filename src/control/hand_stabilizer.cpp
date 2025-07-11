#include "hand_stabilizer.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <cmath>

HandStabilizer::HandStabilizer(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Hand Stabilizer", 0.05)  // 20Hz loop
    , _robot(robot)
    , _p_pronosup(1.0)
    , _p_flex(1.0)
    , _cnt(0)
{
    // Check for required components
    if (!check_ptr(_robot->joints.wrist_pronation, _robot->joints.wrist_flexion, _robot->sensors.bnoImu)) {
        throw std::runtime_error("Hand Stabilizer is missing required components");
    }

    // Setup menu
    _menu->set_code("handstab");
    _menu->set_description("Simple Hand Stabilizer");
    
    // Add our own start/stop commands that will show debug info
    _menu->add_item("mystart", "Debug start control loop", [this](std::string) {
        info() << "=== DEBUG START CALLED ===";
        info() << "About to call ThreadedLoop::start()...";
        try {
            start();
            info() << "ThreadedLoop::start() completed without exception";
        } catch (std::exception& e) {
            critical() << "Exception in start(): " << e.what();
        }
        info() << "=== DEBUG START FINISHED ===";
    });
    
    _menu->add_item("mystop", "Debug stop control loop", [this](std::string) {
        info() << "=== DEBUG STOP CALLED ===";
        stop();
        info() << "=== DEBUG STOP FINISHED ===";
    });
    
    // Add menu items
    _menu->add_item("pprono", "Set P gain for pronosup", [this](std::string arg) {
        if (!arg.empty()) {
            _p_pronosup = std::stod(arg);
            info() << "P pronosup set to: " << _p_pronosup;
        } else {
            info() << "Current P pronosup: " << _p_pronosup;
        }
    });
    
    _menu->add_item("pflex", "Set P gain for flex", [this](std::string arg) {
        if (!arg.empty()) {
            _p_flex = std::stod(arg);
            info() << "P flex set to: " << _p_flex;
        } else {
            info() << "Current P flex: " << _p_flex;
        }
    });
    
    info() << "Hand Stabilizer initialized";
    info() << "Use 'mystart' for debug start, or 'start' for normal start";
}

HandStabilizer::~HandStabilizer()
{
    // Stop joints
    try {
        _robot->joints.wrist_pronation->forward(0);
        _robot->joints.wrist_flexion->forward(0);
    } catch (std::exception& e) {
        warning() << "Error stopping joints: " << e.what();
    }
    
    stop_and_join();
    info() << "Hand Stabilizer destroyed";
}

bool HandStabilizer::setup()
{
    std::cout << "=== SETUP METHOD CALLED ==="<<std::endl;
    _cnt = 0;
    std::cout << "Hand Stabilizer setup() - initializing control loop"<<std::endl;
    std::cout << "P gains - Pronosup: " << _p_pronosup << ", Flex: " << _p_flex<<std::endl;
    
    std::cout << "Hand Stabilizer setup completed successfully" << std::endl;
    std::cout << "=== SETUP METHOD FINISHED ===" << std::endl;
    // Zero IMU angles and encoder values
    zeroIMUangles();
    zeroEncodersValues();
    return true;
}
void HandStabilizer::zeroIMUangles()
{
    double euler[3];  // [roll, pitch, yaw] in degrees
    _robot->sensors.bnoImu->getEuler(euler);
    
    bno_roll_ref = euler[0];   // Roll angle
    bno_pitch_ref = euler[1];  // Pitch angle 
    bno_yaw_ref = euler[2];    // Yaw angle
    printf("BNO Euler angles zeroed");
}
void HandStabilizer::zeroEncodersValues()
{
    encoder_pronosup_ref = _robot->joints.wrist_pronation->pos(); // Encoder position for pronosupination
    encoder_flex_ref = _robot->joints.wrist_flexion->pos();  
    printf("Encoder positions zeroed");
}

void HandStabilizer::loop(double dt, clock::time_point time)
{
    _cnt++;
    
    // Read Euler angles from BNO055
    double euler[3];  // [roll, pitch, yaw] in degrees
    _robot->sensors.bnoImu->getEuler(euler);
    
    double bno_roll = euler[0]-bno_roll_ref;   // Roll angle
    double bno_pitch = euler[1]-bno_pitch_ref;  // Pitch angle 
    double bno_yaw = euler[2]-bno_yaw_ref;    // Yaw angle
    
    // Print Euler angles every 10 iterations (0.5 seconds)
    //printf("BNO Euler - Roll: %.2f°, Pitch: %.2f°, Yaw: %.2f°\n", bno_roll, bno_pitch, bno_yaw);
    
    // Get current joint encoder positions
    double encoder_pronosup = _robot->joints.wrist_pronation->pos()-encoder_pronosup_ref; // Encoder position for pronosupination
    double encoder_flex = _robot->joints.wrist_flexion->pos()-encoder_flex_ref;  // Encoder position for flexion
    
    // Apply P control law as specified:
    // P_pronosup * (encoder_pronosup - bno_roll) -> forward/backward command
    // P_flex * (encoder_flex - bno_yaw) -> forward/backward command
    double pronosup_command = -_p_pronosup * (encoder_pronosup + bno_yaw);
    double flex_command = -_p_flex * (encoder_flex + bno_pitch);
    
    // Send forward/backward commands to joints
    try {

        if(pronosup_command>0)  _robot->joints.wrist_pronation->forward(pronosup_command);
        else _robot->joints.wrist_pronation->backward(-pronosup_command);

        if(flex_command>0) _robot->joints.wrist_flexion->forward(flex_command);
        else _robot->joints.wrist_flexion->backward(-flex_command);

    } catch (std::exception& e) {
        printf("Error sending joint commands: %s\n", e.what());
    }
    
        // printf("Encoders - Prono: %.2f°, Flex: %.2f°\n", encoder_pronosup, encoder_flex);
    printf("Commands - Prono: %.2f, Flex: %.2f\n", pronosup_command, flex_command);
}

void HandStabilizer::cleanup()
{
    // Stop all joints
    try {
        _robot->joints.wrist_pronation->forward(0);
        _robot->joints.wrist_flexion->forward(0);
    } catch (std::exception& e) {
        printf("Error stopping joints in cleanup: %s\n", e.what());
        }
        
        printf("Hand Stabilizer stopped\n");
}
