#include "manipCCCvsMYO.h"
#include "utils/check_ptr.h"
#include <filesystem>

ManipCCCvsMYO::ManipCCCvsMYO(std::shared_ptr<SAM::Components> robot) : ThreadedLoop("Manip CCC vs Myo", 0.01),
                                                                        robot_(robot)
{
    // Check if all required components are present
    if (!check_ptr(robot_->joints.wrist_pronation, robot_->joints.wrist_flexion))
        {
            throw std::runtime_error("Prothesis is missing components");
        }

    // Check sensors used for CCC
    if(!check_ptr(robot_->sensors.bnoImu,robot_->sensors.yellow_imu ))
        {
            std::cout << "Prothesis is missing sensors. CCC might be unavailable" << std::endl;
        }

    // Check optiTrack if relevant
    if(useOptiTrack_)
    {
        if (!check_ptr(robot_-> sensors.optitrack))
        {
            throw std::runtime_error("Optitrack unavailable");
        }
    }

    // Initialisations
    lawImuArm_.setParams(c_lambdaAngToVel_,c_angThreshold);
    lawImuChest_.setParams(c_lambdaAngToVel_,c_angThreshold);
    _menu->set_code("cccvsmyo");
    _menu->set_description("Experiment to compare 2-dof CCC with 2-dof myo-like control");
    _menu->add_item("reg", "Register new patient", [this](std::string) {this->addNewPatient(); });
    _menu->add_item("disp", "Display upcoming trial infos", [this](std::string) {this->displayTrialInfos(); });
    _menu->add_item("exp", "Increase experiment counter", [this](std::string) {this->increaseExpCounter(); });
    _menu->add_item("i", "Go back to initial pose", [this](std::string) {this->setInitPose(); });
    _menu->add_item("ch", "Start with CCC mode with chest control activated", [this](std::string) {this->useChestControl_ = true; this->startCCC(); });
    _menu->add_item("arm","Start with CCC mode with only arm control", [this](std::string) {this->useChestControl_ = false; this->startCCC(); });
    _menu->add_item("myo", "Start session with MYO mode", [this](std::string) {this->startMYO(); });
    _menu->add_item("no", "Start session with no control mode", [this](std::string) {this->startNONE(); });
    _menu->add_item("opti", " Activate or deactivate Optitrack", [this](std::string) {this->switchOptitrack(); });

    // Button 4
    btn4 = GPIO(12, GPIO::DIR_INPUT, GPIO::PULL_UP);

    // Possible movements
    wristPronoSup_ = { [robot]() { robot->joints.wrist_pronation->backward(30); },  // Turn right (supination)
                      [robot]() { robot->joints.wrist_pronation->forward(30); },   // Turn left (pronation)
                      [robot]() { robot->joints.wrist_pronation->forward(0); } };  // Stop

    wristFlexExt_ = { [robot]() { robot->joints.wrist_flexion->backward(50); },  // Turn down (extension)
                      [robot]() { robot->joints.wrist_flexion->forward(50); },   // Turn up (flexion)
                      [robot]() { robot->joints.wrist_flexion->forward(0); } };  // Stop
}

ManipCCCvsMYO::~ManipCCCvsMYO()
{
    stop_and_join();
}

bool ManipCCCvsMYO::setup()
{
    if(!setupDone_)
    {
        std::cout << "Initializing experiment" << std::endl;

        // Set encoder positions
        std::cout<< "Set current encoder prono-supination position as zero... " << std::endl; ;
        robot_->joints.wrist_pronation->set_encoder_position(0);
        std::cout<< "OK" << std::endl;

        // Calibrate IMU
        std::cout << "Launch Flexor calibration... " << std::endl;
        robot_->joints.wrist_pronation->set_calibrated(true);
        robot_->joints.wrist_flexion->calibrate();
        robot_->joints.wrist_flexion->set_calibrated(true);
        std::cout << "OK" << std::endl;

        // Set reference frame for IMU
        tareImu();

        // Set counters before setting up log
        setExpAndPatientCounters();

        // Launching setup routine
        standardSetup();
        std::cout<< "Setup done" << std::endl;
        setupDone_ = true;

        return true;
    }
    else // setup was already done before
    {
        std::cout << "Setup already done" << std::endl;
        standardSetup();
        return true;
    }
}

void ManipCCCvsMYO::standardSetup()
{
    // Setup data in .txt file
    setupLog();

    // Show the strategy control which is about to be used
    showStrategy();

    // Show informations about the trial to come
    displayTrialInfos();

    // Check if the file has been successfully created
    if (!logsFile_.good())
    {
        throw std::runtime_error("Failed to create log");
    }

    // audio feedback for beginning of control
    robot_->user_feedback.buzzer->makeNoise(Buzzer::STANDARD_BUZZ, 8800);
    startTime_ = clock::now();
}

void ManipCCCvsMYO::cleanup()
{
    // Stop all actuators
    std::cout << "Launch Cleanup function" << std::endl;
    robot_->joints.wrist_pronation->forward(0);
    robot_->joints.wrist_flexion->forward(0);
    logsFile_.close();

    // Add an audio feedback
    robot_->user_feedback.buzzer->makeNoise(Buzzer::STANDARD_BUZZ,440);

    positionInitialized_ = false;
}

void ManipCCCvsMYO::loop(double dt, clock::time_point time)
{
    //======== Filling log file ===========
    writeGenericLogs(time);

    if(controlStrategy_ == 0)
    {
        actionLoopNONE();
    }

    else if (controlStrategy_ == 1)
    {
        actionLoopMYO();
    }

    else if (controlStrategy_ == 2)
    {
        actionLoopCCC();
    }

    else // Not supposed to happen
    {
        std::invalid_argument("No valid control mode was selected");
    }

    // ==== Add data from OptiTrack system ====
    if(useOptiTrack_) {writeOptitrackLogs(); }

    // ==== end of the line ====
    logsFile_ << std::endl;
}

void ManipCCCvsMYO::actionLoopCCC()
{
    if(controlStrategy_ == 2) // Small verification
    {
        // Acquire Top button data
        int topPbValue = robot_->btn3;
        static int prevTopPbValue = 1; // short term memory

        double pronoSupVel = 0;
        double flexVel =  0;

        // Detecting rising and falling edges
        bool topPbFallingEdge = (topPbValue == 0 && prevTopPbValue == 1);
        bool topPbRisingEdge = (topPbValue == 1 && prevTopPbValue == 0);

        // Display message and audiofeedback
        if(topPbFallingEdge) // The button has been pressed
        {
            std::cout << "CCC mode deactivated" << std::endl;
            robot_->user_feedback.buzzer->makeNoise(Buzzer::STANDARD_BUZZ,660);
        }

        if(topPbRisingEdge) // The button has been released
        {
            std::cout << "CCC mode reactivated" << std::endl;
            robot_->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ,880);

            // Set a new initial position
            tareImu();
        }

        if(topPbValue) // If the button is left released
        {
            // Read current forearm orientation from IMU
            getQuatFromImu();

            // Read encoder data
            double currPronoSupPos = robot_-> joints.wrist_pronation->read_encoder_position()/c_encoderPronoSupGain;

            // Compute angular velocities to compensate IMU orientation
            // From the arm
            lawImuArm_.computeJointAngles(quatRecordArm_);
            lawImuArm_.computeJointVelocities(currPronoSupPos);

            // From the chest
            lawImuChest_.computeJointAngles(quatRecordChest_);
            lawImuChest_.computeJointVelocities(currPronoSupPos);

            // Use chest or arm to compute prono-supination velocity
            pronoSupVel = (useChestControl_ ? lawImuChest_.getPronoSupVel() : lawImuArm_.getPronoSupVel());
            flexVel = lawImuArm_.getFlexExtVel();

            // operate wrist movements
            robot_->joints.wrist_pronation->set_velocity_safe(c_pronoSupGainCCC*pronoSupVel);
            robot_->joints.wrist_flexion->set_velocity_safe(c_flexExtGainCCC*flexVel);
        }
        else // The button is pressed
        {
            // We do nothing
            robot_->joints.wrist_pronation->forward(0);
            robot_->joints.wrist_flexion->forward(0);
        }

        prevTopPbValue = topPbValue; // Updating short term memory

        //=============== Filling log file ====================
        logsFile_ << "\t" << topPbValue;

    }
    else // Not supposed to happen
    {
        std::logic_error("You got into CCC action loop without CCC mode activated");
    }

}

void ManipCCCvsMYO::actionLoopMYO()
{
    if(controlStrategy_ == 1)
    {
        int rightPbValue = robot_->btn1;
        int leftPbValue = robot_->btn2;
        int topPbValue = robot_->btn3;
        int bottomPbValue = btn4;

        driveJoint(rightPbValue,leftPbValue,topPbValue,bottomPbValue);

        //=============== Filling log file ====================
        logsFile_ << "\t" << leftPbValue << "\t" << rightPbValue << "\t" << topPbValue << "\t" << bottomPbValue ;
    }
    else
    {
        std::logic_error("You got into myo action loop without myo mode activated");
    }
}

void ManipCCCvsMYO::actionLoopNONE()
{
    if(controlStrategy_ == 0)
    {
        // Do nothing
    }
    else // Not supposed to happen
    {
        std::logic_error("You got into no control action loop without that mode activated");
    }
}

void ManipCCCvsMYO::driveJoint(int rightValue, int leftValue, int topValue, int bottomValue)
{
    // short-term memory

    static int prevRightValue = 1, prevLeftValue = 1;  // HIGH state when button not pressed (default)
    static int prevTopValue = 1, prevBottomValue = 1;

    // Check validity of button state
    bool isButtonCallValid = buttonCallCheck(rightValue, leftValue, topValue, bottomValue);
 
    if(isButtonCallValid)
    {
        // Detecting falling edges
        bool rightPbFallingEdge = (rightValue == 0 && prevRightValue == 1);
        bool leftPbFallingEdge = (leftValue == 0 && prevLeftValue == 1);
        bool topPbFallingEdge = (topValue == 0 && prevTopValue == 1);
        bool bottomPbFallingEdge = (bottomValue == 0 && prevBottomValue == 1);

        // Detecting rising edges
        bool rightPbRisingEdge = (rightValue == 1 && prevRightValue == 0);
        bool leftPbRisingEdge = (leftValue == 1 && prevLeftValue == 0);
        bool topPbRisingEdge = (topValue == 1 && prevTopValue == 0);
        bool bottomPbRisingEdge = (bottomValue == 1 && prevBottomValue == 0);

        checkSafety(rightValue, leftValue, topValue, bottomValue);

        // Apply commands for Flexion Extension
        if (topPbFallingEdge)
        {
            wristFlexExt_[0]();
            std::cout << "Begin extension" << std::endl;
        }
        else if (bottomPbFallingEdge)
        {
            wristFlexExt_[1]();
            std::cout << "Begin flexion" << std::endl;
        }
        else if (topPbRisingEdge || bottomPbRisingEdge)
        {
            wristFlexExt_[2]();
            std::cout << "Stopping flex-ext movement" << std::endl;
        }

        // Apply commands for Prono-Supination
        if (rightPbFallingEdge)
        {
            wristPronoSup_[0]();
            std::cout << "Begin supination" << std::endl;
        }
        else if (leftPbFallingEdge)
        {
            wristPronoSup_[1]();
            std::cout << "Begin pronation" << std::endl;
        }
        else if (rightPbRisingEdge || leftPbRisingEdge)
        {
            wristPronoSup_[2]();
            std::cout << "Stopping prono-supination movement" << std::endl;
        }
    }
    else
    {
        std::cout << "WARNING - Trying to make two opposite movements" << std::endl;
        std::cout << "Stopping actuators" << std::endl;
        wristPronoSup_[2]();
        wristFlexExt_[2]();
    }

    // Update short term memory
    prevLeftValue = leftValue;
    prevRightValue = rightValue;
    prevBottomValue = bottomValue;
    prevTopValue = topValue;
}

bool ManipCCCvsMYO::buttonCallCheck(int rightValue, int leftValue, int topValue, int bottomValue)
{
    // If both buttons aren't off, we don't want to have simultaneous activations of buttons that command opposite movements
    // We use the following XOR syntax : a XOR b <=> (!a != !b)
    // In our case, the "ON" state has the value 0 (<=> false).
    // It means that we want something in the form !rightValue XOR !leftValue
    bool isFlexExtValid = ((rightValue != leftValue) || (rightValue == 1 && leftValue == 1));
    bool isPronoSupValid = ((topValue != bottomValue) || (topValue == 1 && bottomValue == 1));

    return (isFlexExtValid && isPronoSupValid);
}

void ManipCCCvsMYO::checkSafety(int rightValue, int leftValue, int topValue, int bottomValue)
{
    if(robot_->joints.wrist_pronation->read_encoder_position() <= -c_encoderPronoSupinationLimit && rightValue == 0)
    {
        std::cout<< "Limit in pronation reached" << std::endl;
        wristPronoSup_[2]();
    }

    if(robot_->joints.wrist_pronation->read_encoder_position() >= c_encoderPronoSupinationLimit && leftValue == 0)
    {
        std::cout<< "Limit in Supination reached" << std::endl;
        wristPronoSup_[2]();
    }

    if(robot_->joints.wrist_flexion->read_encoder_position() <= c_encoderExtLimit && topValue == 0 )
    {
        std::cout << "Extension limit reached" << std::endl;
        wristFlexExt_[2]();
    }

    if(robot_->joints.wrist_flexion->read_encoder_position() >= c_encoderFlexLimit && bottomValue == 0 )
    {
        std::cout << "Flexion limit reached" << std::endl;
        wristFlexExt_[2]();
    }
}

void ManipCCCvsMYO::getQuatFromImu()
{
    double quatArm[4];
    double quatChest[4];

    // Read data from sensors
    robot_->sensors.bnoImu->getQuat(quatArm);
    robot_->sensors.yellow_imu->get_quat(quatChest);

    // Write them into quaternions
    quatRecordArm_ = Eigen::Quaterniond(quatArm[0], quatArm[1], quatArm[2], quatArm[3]);
    quatRecordChest_ = Eigen::Quaterniond(quatChest[0], quatChest[1], quatChest[2], quatChest[3]);

    // Normalize quaternions
    quatRecordArm_ = quatRecordArm_.normalized();
    quatRecordChest_ = quatRecordChest_.normalized();

    // Convert chest quaternion into the frame of the arm
    quatRecordChest_ = c_quatConverterChestToArm*quatRecordChest_*c_quatConverterChestToArm.conjugate();

    // To fix a setting of the IMU
    quatRecordChest_ = quatRecordChest_.conjugate();
}

void ManipCCCvsMYO::tareImu()
{
    lawImuArm_.initialization();
    lawImuChest_.initialization();
    for (int iBuf = 1; iBuf <= LawImu2Dof::c_bufferSize; iBuf++) {
        getQuatFromImu();
        lawImuArm_.initialPositions(quatRecordArm_, iBuf == LawImu2Dof::c_bufferSize);
        lawImuChest_.initialPositions(quatRecordChest_, iBuf == LawImu2Dof::c_bufferSize);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

void ManipCCCvsMYO::setInitPose()
{
    std::cout << "Set initial position" << std::endl;

    robot_->joints.wrist_flexion->move_to(0, 20, true);
    robot_->joints.wrist_pronation->move_to(0,20,true);

    positionInitialized_ = true;
}

void ManipCCCvsMYO::startNONE()
{
    controlStrategy_ = 0;

    // Set to initial pose if it wasn't done
    if(!positionInitialized_) {setInitPose();}

    start();

}

void ManipCCCvsMYO::startMYO()
{
    controlStrategy_ = 1;

    // Set to initial pose if it wasn't done
    if(!positionInitialized_) {setInitPose();}

    start();
}

void ManipCCCvsMYO::startCCC()
{
    controlStrategy_ = 2;

    // Set to initial pose if it wasn't done
    if(!positionInitialized_) {setInitPose();}

    // Set current position as reference
    tareImu();
    start();
}

void ManipCCCvsMYO::showStrategy()
{
    std::cout << "Current strategy is: " << controlStrategyName_[controlStrategy_] << std::endl;
}

void ManipCCCvsMYO::addNewPatient()
{
    do
    {
        ++patientNumber_;
        logsDirectory_ = "patient_" + std::to_string(patientNumber_);
    }
    while(std::filesystem::exists(logsDirectory_));
    std::filesystem::create_directory(logsDirectory_);
    std::cout << "New patient successfully created" << std::endl;
    std::cout << "New patient number: " << patientNumber_ << std::endl;

    expCounter_ = 0;
    std::cout << "Set exp counter to zero" << std::endl;
}

void ManipCCCvsMYO::showCurrentPatient()
{
    std::cout << "Starting experiment with patient " << std::to_string(patientNumber_) << std::endl;
}

void ManipCCCvsMYO::increaseExpCounter()
{
    expCounter_++ ;
    std::cout << "New experiment started ("<< expCounter_ << ")" << std::endl;
}

void ManipCCCvsMYO::setExpAndPatientCounters()
{
    // Looking for the most recent patient file
    patientNumber_ = 0;
    do
    {
        ++patientNumber_;
        logsDirectory_ = "patient_" + std::to_string(patientNumber_);
    }
    while(std::filesystem::exists(logsDirectory_));
    patientNumber_--; // For keeping the last one

    logsDirectory_ = "patient_" + std::to_string(patientNumber_);

    if(!std::filesystem::exists(logsDirectory_)) // Creating the file if it doesn't exists
    {
        std::filesystem::create_directory(logsDirectory_);
    }

    // =========  Looking for the greater exp counter in the most recent patient file =============
    static int maxExpNumber = 0;
    expCounter_ = 0;

    for (const auto & entry : std::filesystem::directory_iterator(logsDirectory_))
    {
        std::string logName = entry.path().string();
        int expPosition = logName.find("EXP"); // We look for the first occurrence of pattern "EXP"
        int expNumberBegin = expPosition + 3; // Where the expNumber begins in the file name

        // We look for the next delimiter "_" position AFTER the position of EXP.
        // As we want to make sure to read all character of the filename, we create a substring of all remaining characters after the position of EXP
        std::string sublogName = logName.substr(expPosition,logName.size()- expPosition);
        int expEnd = sublogName.find("_");

        // We read the value and convert it into an int
        int currExpCounter = stoi(logName.substr(expNumberBegin, expEnd - 3));

        if (currExpCounter > maxExpNumber) {maxExpNumber = currExpCounter; }
    }
    expCounter_ = maxExpNumber;
}

void ManipCCCvsMYO::displayTrialInfos()
{
    if (!setupDone_)
    {
        setExpAndPatientCounters();
    }

    std::cout << "Evaluating patient number " << patientNumber_ << std::endl;
    std::cout << "Starting experiment " << expCounter_ << std::endl;
    std::cout << "Trial " << trialCounter_ << std::endl;
}

void ManipCCCvsMYO::setupLog()
{
    // Data for the name of the log to create
    std::string location(logsDirectory_ + "/");
    std::string expNumber("EXP" + std::to_string(expCounter_));
    std::string controlName(controlStrategyName_[controlStrategy_]);
    std::string extension(".txt");
    std::string suffix, path;

    trialCounter_ = 0;
    do // Create the first non existing file with respect to the name
    {
        ++trialCounter_;
        suffix = std::to_string(trialCounter_);

        path = location + controlName + "_" + expNumber + "_" + suffix + extension;
    }
    while (std::filesystem::exists(path));
    logsFile_ = std::ofstream(path);

}

void ManipCCCvsMYO::writeGenericLogs(clock::time_point time)
{
    uint64_t timeWithDelta = std::chrono::duration_cast<std::chrono::milliseconds>(time-startTime_).count();

    // Read encoder data
    double currPronoSupPos = robot_-> joints.wrist_pronation->read_encoder_position()/c_encoderPronoSupGain;
    double currFlexExtPos = robot_-> joints.wrist_flexion->read_encoder_position()/c_encoderFlexExtGain;
    double currPronoSupVel = robot_-> joints.wrist_pronation->read_encoder_speed()/c_encoderPronoSupGain;
    double currFlexExtVel = robot_-> joints.wrist_flexion->read_encoder_speed()/c_encoderFlexExtGain;

    // Read IMUs data and compute angles
    getQuatFromImu();
    lawImuArm_.computeJointAngles(quatRecordArm_);
    lawImuChest_.computeJointAngles(quatRecordChest_);

    // From the Prothesis
    double flexExtArmAngle = lawImuArm_.getFlexExtAng();
    double pronoSupArmAngle = lawImuArm_.getPronoSupAng();

    logsFile_ << timeWithDelta;
    logsFile_ << "\t" << currPronoSupPos << "\t" << currFlexExtPos;
    logsFile_ << "\t" << currPronoSupVel << "\t" << currFlexExtVel;
    logsFile_ << "\t" << pronoSupArmAngle << "\t" << flexExtArmAngle;
    logsFile_ << "\t" << quatRecordChest_.w() << "\t" << quatRecordChest_.x() << "\t" << quatRecordChest_.y() << "\t" << quatRecordChest_.z();
}

void ManipCCCvsMYO::writeOptitrackLogs()
{
    if(useOptiTrack_)
    {
        static int loopcnt_ = 0;
        robot_->sensors.optitrack->update();
        optitrack_data_t optitrackData = robot_->sensors.optitrack->get_last_data();

        // Read position and orientation
        float posRB[3];
        float quatRB[4];

        // Read data for each rigid body
        for(int iRB = 0 ; iRB < c_nbRigidBodies ; iRB++)
        {
            // First, we get the ID of the current rigidBody
            int idRB = optitrackData.rigidBodies[iRB].ID;

            // Then, we extract all data
            posRB[0] = optitrackData.rigidBodies[iRB].x;    // Given in m
            posRB[1] = optitrackData.rigidBodies[iRB].y;
            posRB[2] = optitrackData.rigidBodies[iRB].z;
            quatRB[0] = optitrackData.rigidBodies[iRB].qw;  // W coordinate first
            quatRB[1] = optitrackData.rigidBodies[iRB].qx;
            quatRB[2] = optitrackData.rigidBodies[iRB].qy;
            quatRB[3] = optitrackData.rigidBodies[iRB].qz;

            // We store data in the order of IDs
            optiContainer_[idRB] = {posRB[0],posRB[1],posRB[2],quatRB[0],quatRB[1],quatRB[2],quatRB[3]};
        }

        // Finally, we write data into the log file
        for(int idRB = 0 ; idRB < c_nbRigidBodies ; idRB++)
        {
            for(int dataRB = 0 ; dataRB < 7 ; dataRB++)
            {
                logsFile_ << "\t" << optiContainer_[idRB][dataRB];
            }
        }

        if (loopcnt_ == 50)
        {
            for(int idRB = 0 ; idRB < c_nbRigidBodies ; idRB++)
            {
                std::cout << "ID " << idRB << " :";
                std::cout << "x :" << 100*optiContainer_[idRB][0] << std::endl;
            }
            std::cout << "================" << std::endl;
            std::cout << "     " << std::endl;
            loopcnt_ = 0;
        }
        loopcnt_++;
    }
}

void ManipCCCvsMYO::switchOptitrack()
{
    useOptiTrack_ = !useOptiTrack_;

    if(useOptiTrack_) { std::cout << "Optitrack activated" << std::endl;}
    else { std::cout << "Optitrack disabled" << std::endl;}
}