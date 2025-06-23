#include "ElbowLpCCC.h"
#include "utils/check_ptr.h"
#include <list>
#include <numeric>
#include <ctime>
#include <random>
#define samplingPeriod 0.05

ElbowLpCCC::ElbowLpCCC(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("ElbowLpCCC.cpp", samplingPeriod)
    , robot_(robot)
{
    checkOpti = check_ptr(robot_->sensors.optitrack);
    if(!(check_ptr(robot_->sensors.optitrack))) throw std::runtime_error("OptiTrack not working!");
    if (!(check_ptr(robot_->joints.wrist_pronation, robot_->joints.hand_rsl))|| robot_->joints.elbow_flexion->address() == 0x83) 
    {throw std::runtime_error("ElbowLpCCC is missing components");}

    _menu->set_code("ElCCC");
    _menu->set_description("ElbowLpCCC control mode");
    _menu->add_item(robot_->joints.wrist_pronation->menu());
    _menu->add_item(robot_->joints.hand_rsl->menu());
    _menu->add_item("handvel", "Set hand speed", [this](std::string arg) { if (arg.length() != 1) arg = "1"; handSpeed_ = std::stoi(arg); });
    _menu->add_item("g", "Set gain CCC ELBOW", [this](std::string arg){double temp = std::stod(arg); controlGain_ = temp;});
    _menu->add_item("gw", "Set gain CCC WRIST", [this](std::string arg){double temp = std::stod(arg); controlGainWrist_ = temp;});
    _menu->add_item("d", "Set deadzone CCC ELBOW", [this](std::string arg){double temp = std::stod(arg); deadzoneELbow_ = temp;});
    _menu->add_item("dw", "Set deadzone CCC WRIST", [this](std::string arg){double temp = std::stod(arg); deadzoneWrist_ = temp;});
    _menu->add_item("f", "Set cutofffreq hand", [this](std::string arg) {
    try {
        double temp = std::stod(arg); // Convert string to double
        if (temp >= minCutoffFreq && temp <= maxCutoffFreq) { // Check if within valid range
            cutoffFrequency_ = temp;
            std::cout << "Setting cutoffFrequency_ to " << cutoffFrequency_ << std::endl;
        } else {
            std::cout << "Invalid input. Frequency must be between " << minCutoffFreq << " Hz and " << maxCutoffFreq << " Hz " << std::endl;
        }
    } catch (const std::exception& e) {
        std::cout << "Invalid input. Please enter a valid number." << std::endl;
    }
});

    lawOptiHand_.setParams(2., 3. * M_PI / 180.); //default deadzone is 3°
    lawOptiTool_.setParams(2., 3. * M_PI / 180.); //default deadzone is 3°
    // minimal value for wrist pronation/supination is 5 (found out the 08.02.2024)
    wristActions_ = { [this]() { robot_->joints.wrist_pronation->backward(40); },  // Turn right (supination)
                      [this]() { robot_->joints.wrist_pronation->forward(40); },   // Turn left (pronation)
                      [this]() { robot_->joints.wrist_pronation->forward(0); } };  // Stop
    handActions_ = { [this]() { robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, handSpeed_); },  // Open
                     [this]() { robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, handSpeed_); },  // Close
                     [this]() { robot_->joints.hand_rsl->makeContraction(RSLHand::STOP); } };                      // Stop

    actionsArray_ = { wristActions_, handActions_ };
}

ElbowLpCCC::~ElbowLpCCC()
{
    stop_and_join();
}

bool ElbowLpCCC::setup()
{
    robot_->joints.wrist_pronation->set_encoder_position(0);
    robot_->joints.wrist_pronation->set_calibrated(true);
    if (!robot_->joints.elbow_flexion->is_calibrated())
        robot_->joints.elbow_flexion->calibrate();
    std::cout<< "Setup and calib done" << std::endl;
    InitAngleFromOpti();
    std::cout<< "Init done" << std::endl;
    startTime_ = clock::now();
    exec_time=0.05*0.000001;    
    return true;
}

void ElbowLpCCC::cleanup()
{
    // Stop all actuators
    wristActions_[2]();
    handActions_[2]();
    robot_->joints.elbow_flexion->forward(0);
    robot_->user_feedback.leds->set(LedStrip::white, 11);
    _output_file.close();
}

void ElbowLpCCC::loop(double dt, clock::time_point time)
{
    VelocityController();
    exec_time= std::chrono::duration_cast<std::chrono::microseconds>(time-startTime_).count();
    SendDataMqtt();
    startTime_ = clock::now();
}

void ElbowLpCCC::SetCutOffFreqRef()
{
    std::cout << "Choose cut-off frequency [Hz]:" << std::endl;
    std::cout << "choose value between >0 and 0.1" << std::endl;
    std::cout << "Recommended: 0.03 Hz with CCC gain of 2" << std::endl;
    std::cin >> cutoffFrequency_;
}
void ElbowLpCCC::InitAngleFromOpti()
{
    //my convention: 
    //for positions: frameInWhichTheRBIsExpressed_RigidBody
    //for rotations: frameInWhichTheRBIsExpressed_R_frameInWhichTheRBIsExpressed
    // Get the current orientation of the forearm
    robot_->sensors.optitrack->update();
    optitrack_data_t data = robot_->sensors.optitrack->get_last_data();
    //read in hip
    base_hipPosition_[0]=data.rigidBodies[0].x;
    base_hipPosition_[1]=data.rigidBodies[0].y;
    base_hipPosition_[2]=data.rigidBodies[0].z;
    HipQuat=Eigen::Quaterniond(data.rigidBodies[0].qw,data.rigidBodies[0].qx,data.rigidBodies[0].qy,data.rigidBodies[0].qz);
    //read in sternum
    base_sternumPosition_[0]=data.rigidBodies[1].x;
    base_sternumPosition_[1]=data.rigidBodies[1].y;
    base_sternumPosition_[2]=data.rigidBodies[1].z;

    std::cout<<"Data of Optitrack received : "<<base_sternumPosition_[2]<<std::endl;

    base_R_hip = HipQuat.toRotationMatrix();
    hip_R_base = base_R_hip.transpose();
    //sternum in hip frame (translation +rotation) (without adjustment of y axis)
    hip_sternumPosition_ = hip_R_base * base_sternumPosition_ - hip_R_base*base_hipPosition_;
    ref_R_base=hip_R_base;
    // Method 1: align x axis of hip with vector between hip and sternum
    double angle_y_M1=atan2(hip_sternumPosition_[2],hip_sternumPosition_[0]); //atan2(z,x)
    // Method 2: align x axis of hip with base x axis by a y rotation
    double angle_y_M2=atan2(hip_R_base(2,0),hip_R_base(0,0)); //atan2(z,x)
    std::cout<<"Angle_y hip sternum vector alignment : "<<angle_y_M1* 180. / M_PI<<std::endl;
    std::cout<<"Angle_y hip base x-axis alignment : "<<angle_y_M2* 180. / M_PI<<std::endl;
    // //ref = reference rotation that is saved and used as reference for later calculations
    // //rotate hip frame around its y-axis again so the xz plane projection of the vector between hip and sternum becomes the x-axis
    RotyJul(-angle_y_M2); //returns hip_Ry_ref
    ref_R_base = (base_R_hip*hip_Ry_ref).transpose();
    ref_sternumPosition_ = ref_R_base * base_sternumPosition_ - ref_R_base*base_hipPosition_;
    //distance between hip and sternum
    offset_y=ref_sternumPosition_[1];
    ref_sternumPosition_[1]=ref_sternumPosition_[1]-offset_y; //here always equal to 0
    double d = 0.3;//abs(ref_sternumPosition_[2]);//0.35;//ref_sternumPosition_.norm();
    UpperBodyBend_=asin((ref_sternumPosition_[1])/d);
    UpperBodyBend_=UpperBodyBend_* 180. / M_PI;
    UpperBodyRef_=UpperBodyBend_;
    UpperBodySideBend_=asin((ref_sternumPosition_[2])/d)* 180. / M_PI; //TODO: check this
    UpperBodySideBend_offset=-UpperBodySideBend_;
}
void ElbowLpCCC::GetAngleFromOpti()
{
    // Get the current orientation of the forearm
    robot_->sensors.optitrack->update();
    optitrack_data_t data = robot_->sensors.optitrack->get_last_data();
    //read in hip
    base_hipPosition_[0]=data.rigidBodies[0].x;
    base_hipPosition_[1]=data.rigidBodies[0].y;
    base_hipPosition_[2]=data.rigidBodies[0].z;
    HipQuat=Eigen::Quaterniond(data.rigidBodies[0].qw,data.rigidBodies[0].qx,data.rigidBodies[0].qy,data.rigidBodies[0].qz);
    base_R_hip = HipQuat.toRotationMatrix();
    //ref_R_hip = ref_R_base*base_R_hip;
    //read in sternum
    base_sternumPosition_[0]=data.rigidBodies[1].x;
    base_sternumPosition_[1]=data.rigidBodies[1].y;
    base_sternumPosition_[2]=data.rigidBodies[1].z;
    //sternum in hip frame (current translation + init rotation + current x-rotation)
    // double xRot_temp = atan2(ref_R_hip(2, 1), ref_R_hip(1, 1)); //(y and z from second column of ref_R_hip for calculation of x-rotation)
    // double zRot_temp = atan2(ref_R_hip(0, 1), ref_R_hip(0, 0)); //(y and x from first column of ref_R_hip for calculation of z-rotation)
    // std::cout<<zRot_temp<<std::endl;
    // RotzJul(-zRot_temp);
    // RotxJul(-xRot_temp);
    //ref_R_base = (ref_R_base.transpose()*ref_Rz_hip).transpose();
    ref_sternumPosition_ = ref_R_base * base_sternumPosition_ - ref_R_base*base_hipPosition_;
    //distance between hip and sternum (norm of vector sternumPositionHf_
    ref_sternumPosition_[1]=ref_sternumPosition_[1]-offset_y;
    double d =0.3;// abs(ref_sternumPosition_[2]);//0.35;//ref_sternumPosition_.norm();
    UpperBodyBend_=asin((ref_sternumPosition_[1])/d);
    UpperBodyBend_=UpperBodyBend_* 180. / M_PI;
    UpperBodySideBend_=(asin((ref_sternumPosition_[2])/d)* 180. / M_PI)-UpperBodySideBend_offset; //TODO: check this
    LowPassRef();
}
void ElbowLpCCC::VelocityController()
{
    GetAngleFromOpti();
    ///// ELBOW
    //Calculate Velocity out of relative Angle
    epsilonElbow_=UpperBodyBend_-UpperBodyRef_;
    if(abs(epsilonElbow_)>deadzoneELbow_) 
    {
        elbowVelocity_=controlGain_*(epsilonElbow_-copysign(deadzoneELbow_,epsilonElbow_));
        robot_->user_feedback.leds->set(LedStrip::green, 11);
        }
    else  
    {
        elbowVelocity_=0;
        robot_->user_feedback.leds->set(LedStrip::red, 11);
    }
    //CLOSED LOOP CONTROL (with limits set in osmer_elbow.cpp)
    robot_->joints.elbow_flexion->set_velocity_safe(elbowVelocity_);
    //elbowVelocityRead=robot_->joints.elbow_flexion->vel(); //read out the velocity of the elbow might be interfeeing with the control
    elbowVelocityRead=elbowVelocity_;
    
    //// WRIST
    epsilonWirst_=UpperBodySideBend_;
    if(abs(epsilonWirst_)>deadzoneWrist_) wristVelocity_=controlGainWrist_*(epsilonWirst_-copysign(deadzoneWrist_,epsilonWirst_));
    else wristVelocity_=0;
    uint8_t absVelWrist = static_cast<uint8_t>(std::min(127., abs(wristVelocity_) * 1.27));
    // // OPEN LOOP CONTROL
    // if(wristVelocity_>0) robot_->joints.wrist_pronation->forward(absVelWrist);
    // else robot_->joints.wrist_pronation->backward(absVelWrist);
}
void ElbowLpCCC::LowPassRef()
{
    // Define your cutoff frequency and sampling period
    //const double cutoffFrequency_2 = 0.03; // Example value in Hz
    // Calculate alpha
    const double tau = 1 / (2 * M_PI * cutoffFrequency_);
    const double alpha = exec_time*0.000001 / (tau + exec_time*0.000001);
    UpperBodyRef_ = alpha * UpperBodyBend_ + (1 - alpha) * UpperBodyRef_;
}
//write me two functions so I can make a rotation around the x and y axis
void ElbowLpCCC::RotxJul(double angle)
{
    ref_Rx_hip << 1, 0, 0,
         0, cos(angle), -sin(angle),
         0, sin(angle), cos(angle);
}
void ElbowLpCCC::RotyJul(double angle)
{
    hip_Ry_ref << cos(angle), 0, sin(angle),
         0, 1, 0,
         -sin(angle), 0, cos(angle);

}
void ElbowLpCCC::RotzJul(double angle)
{
    ref_Rz_hip << cos(angle), -sin(angle), 0,
                 sin(angle), cos(angle), 0,
                 0, 0, 1;
}
void ElbowLpCCC::SendDataMqtt()
{
    _mqtt.publish("sam/UpperBodyBend", std::to_string(UpperBodyBend_));
    _mqtt.publish("sam/UpperBodyBendRef", std::to_string(UpperBodyRef_));
    _mqtt.publish("sam/UpperBodySideBend", std::to_string(wristVelocity_));
    _mqtt.publish("sam/ElbowVelocity", std::to_string(elbowVelocityRead));
    _mqtt.publish("sam/sternumX", std::to_string(ref_sternumPosition_[0]));
    _mqtt.publish("sam/sternumY", std::to_string(ref_sternumPosition_[1]));
    _mqtt.publish("sam/sternumZ", std::to_string(ref_sternumPosition_[2]));
    _mqtt.publish("sam/execTime", std::to_string(exec_time));
    _mqtt.publish("sam/deadzone", std::to_string(deadzoneELbow_));
    _mqtt.publish("sam/cutoff", std::to_string(cutoffFrequency_));
    _mqtt.publish("sam/gain", std::to_string(controlGain_));
}