#include "manipCCCvsMYO.h"

ManipCCCvsMYO::ManipCCCvsMYO(std::shared_ptr<SAM::Components> robot) : ThreadedLoop("Manip CCC vs Myo", 0.01),
                                                                        robot_(robot)
{
    //TODO: Ajouter les sécurités vérification

    // Possible movements
    wristPronoSup_ = { [robot]() { robot->joints.wrist_pronation->backward(80); },  // Turn right (supination)
                      [robot]() { robot->joints.wrist_pronation->forward(80); },   // Turn left (pronation)
                      [robot]() { robot->joints.wrist_pronation->forward(0); } };  // Stop

    wristFlexExt_ = { [robot]() { robot->joints.wrist_flexion->backward(80); },  // Turn down (extension)
                      [robot]() { robot->joints.wrist_flexion->forward(80); },   // Turn up (flexion)
                      [robot]() { robot->joints.wrist_flexion->forward(0); } };  // Stop
}

ManipCCCvsMYO::~ManipCCCvsMYO()
{
    //TODO: Ajouter et vérifier les éléments à y mettre
}

bool ManipCCCvsMYO::setup()
{
    robot_->joints.wrist_pronation->set_encoder_position(0);
    robot_->joints.wrist_flexion->set_encoder_position(0);

    //TODO: Ajouter la calibration

    // Set reference frame for IMU
    tareImu();
    startTime_ = clock::now();

    // By default, buttons/myo-like mode is activated
    myoMode_ = true;
    cccMode_ = false;

    return true;
}

void ManipCCCvsMYO ::cleanup()
{
    // Stop all actuators

    robot_->joints.wrist_pronation->forward(0);
    robot_->joints.wrist_flexion->forward(0);
}

void ManipCCCvsMYO::loop(double dt, clock::time_point time)
{
    if(cccMode_)
    {
        actionLoopCCC();
    }

    else if (myoMode_)
    {
        actionLoopMyo();
    }

    else // Not supposed to happen
    {
        std::invalid_argument("No control mode was selected");
    }

}

void ManipCCCvsMYO::actionLoopCCC()
{
    if(cccMode_) // Small verification
    {
        // Read current forearm orientation from IMU
        getQuatFromImu();

        // COompute angular velocities to compensate IMU orientation
        double currPronoSupPos = robot_-> joints.wrist_pronation->read_encoder_position()/c_encoderPronoSupGain;
        lawImu_.computeJointAngles(quatRecord_);
        lawImu_.computeJointVelocities(currPronoSupPos);

        double pronoSupVel = lawImu_.getPronoSupVel();
        double flexVel = lawImu_.getFlexExtVel();

        // operate wrist movements
        robot_->joints.wrist_pronation->set_velocity_safe(pronoSupVel);
        robot_->joints.wrist_flexion->set_velocity_safe(flexVel);
    }
    else // Not supposed to happen
    {
        std::logic_error("You got into CCC action loop without CCC mode activated");
    }

}

void ManipCCCvsMYO::actionLoopMyo()
{
    if(myoMode_)
    {
        //TODO: write the control strategy
    }
    else
    {
        std::logic_error("You got into myo action loop without myo mode activated");
    }
}
void ManipCCCvsMYO::getQuatFromImu()
{
    double quat[4];
    robot_->sensors.bnoImu->getQuat(quat);
    quatRecord_ = Eigen::Quaterniond(quat[0], quat[1], quat[2], quat[3]);
    quatRecord_ = quatRecord_.normalized();
}

void ManipCCCvsMYO::tareImu()
{
    lawImu_.initialization();
    for (int iBuf = 1; iBuf <= LawImu2Dof::c_bufferSize; iBuf++) {
        getQuatFromImu();
        lawImu_.initialPositions(quatRecord_, iBuf == LawImu2Dof::c_bufferSize);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}