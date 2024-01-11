#include "AutoTestLpRef.h"
#include "utils/check_ptr.h"
#include <list>
#include <numeric>

AutoTestLpRef::AutoTestLpRef(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("AutoTestLpRef", 0.01)
    , robot_(robot)
{
    b_useExternalImu = check_ptr(robot_->sensors.yellow_imu);
    bool checkImu = check_ptr(robot_->sensors.bnoImu) || b_useExternalImu;
    checkOpti = false; //check_ptr(robot_->sensors.optitrack);
    if (!(check_ptr(robot_->joints.wrist_pronation, robot_->joints.hand_rsl) && checkImu)) {
        throw std::runtime_error("AutoTestLpRef is missing components");
    } else if (b_useExternalImu) {
        robot_->sensors.yellow_imu->send_command_algorithm_init_then_tare();
    }

    _menu->set_code("atlr");
    _menu->set_description("AutoTestLpRef (automated test sequence of changing reference)");
    _menu->add_item(robot_->joints.wrist_pronation->menu());
    _menu->add_item(robot_->joints.hand_rsl->menu());
    _menu->add_item("handvel", "Set hand speed", [this](std::string arg) { if (arg.length() != 1) arg = "1"; handSpeed_ = std::stoi(arg); });
    _menu->add_item("f", "Set cutofffreq hand", [this](std::string arg) {
    try {
        double temp = std::stod(arg); // Convert string to double
        if (temp >= minCutoffFreq && temp <= maxCutoffFreq) { // Check if within valid range
            cutoffFrequency = temp;
            std::cout << "Setting cutoffFrequency to " << cutoffFrequency << std::endl;
        } else {
            std::cout << "Invalid input. Frequency must be between " << minCutoffFreq << " and " << maxCutoffFreq << std::endl;
        }
    } catch (const std::exception& e) {
        std::cout << "Invalid input. Please enter a valid number." << std::endl;
    }
});

    lawImu_.setParams(2., 5. * M_PI / 180.);

    wristActions_ = { [this]() { robot_->joints.wrist_pronation->backward(80); },  // Turn right (supination)
                      [this]() { robot_->joints.wrist_pronation->forward(80); },   // Turn left (pronation)
                      [this]() { robot_->joints.wrist_pronation->forward(0); } };  // Stop
    handActions_ = { [this]() { robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 2, handSpeed_); },  // Open
                     [this]() { robot_->joints.hand_rsl->makeContraction(RSLHand::CONTRACTION, 1, handSpeed_); },  // Close
                     [this]() { robot_->joints.hand_rsl->makeContraction(RSLHand::STOP); } };                      // Stop
    actionsArray_ = { wristActions_, handActions_ };

}

AutoTestLpRef::~AutoTestLpRef()
{
    stop_and_join();
}

bool AutoTestLpRef::setup()
{
    robot_->joints.wrist_pronation->set_encoder_position(0);
    robot_->joints.wrist_pronation->set_calibrated(true);

    // Determine which mode will be active when loop starts
    int modeValue = robot_->btn3;
    b_isImuMode_ = (modeValue == 1);  // CCC mode ON when switch is OPEN
    // Light LED strip accordingly
    robot_->user_feedback.leds->set(b_isImuMode_ ? c_imuModeColor : c_pbModeColor, 11);
    // Always start with wrist as active joint
    activeJoint_ = 0;
    StartLog();
    WriteLogHeader();
    tareImu();
    if(checkOpti) tareOpti();
    // initGraphics();
    if(cutoffFrequency==0)cutoffFrequency = 0.03; //default value
    cnt_ = 0;
    std::cout<< "Setup done" << std::endl;
    startTime_ = clock::now();
    exec_time=0;
    return true;
}

void AutoTestLpRef::cleanup()
{
    // Stop all actuators
    wristActions_[2]();
    handActions_[2]();
    robot_->user_feedback.leds->set(LedStrip::white, 11);
    _output_file.close();
}

void AutoTestLpRef::loop(double dt, clock::time_point time)
{
    static int prevModeValue = b_isImuMode_;

    // Read pin value to check if mode has been toggled
    int modeValue = robot_->btn3;
    b_isImuMode_ = (modeValue == 1);
    if (modeValue != prevModeValue) {
        resetBeforeToggle();
        if (b_isImuMode_) {
            robot_->user_feedback.leds->set(c_imuModeColor, 10);
            robot_->joints.wrist_pronation->set_encoder_position(0);
        } else {
            robot_->user_feedback.leds->set(c_pbModeColor, 10);
        }
    }
    prevModeValue = modeValue;  // Update short-term memory

    if (b_isImuMode_) {
        actionLoopImu();
        AutoTest();
        // updateGraphics();
        if(logFlag) LogData();
        //ADD
        _mqtt.publish("sam/angleDes", std::to_string(AngleDes_));
        exec_time= std::chrono::duration_cast<std::chrono::microseconds>(time-startTime_).count();
    } else {
        actionLoopPb();
    }

    cnt_++;
}

void AutoTestLpRef::driveJoint(int rightValue, int leftValue, std::array<std::function<void(void)>, 3> jointActions)
{
    // Short-term memory
    static int prevRightValue = 1, prevLeftValue = 1;  // HIGH state when button not pressed (default)

    // Detect falling and rising edges
    bool b_rightPbEdge = (rightValue == 0 && prevRightValue == 1);
    bool b_leftPbEdge = (leftValue == 0 && prevLeftValue == 1);
    bool b_justReleased = (rightValue == 1 && leftValue == 1 && (prevRightValue == 0 || prevLeftValue == 0));

    if (b_rightPbEdge) {
        jointActions[0]();
        std::cout << "Right" << std::endl;
    } else if (b_leftPbEdge) {
        jointActions[1]();
        std::cout << "Left" << std::endl;
    } else if (b_justReleased) {
        jointActions[2]();
        std::cout << "Release" << std::endl;
    }

    // Update short-term memory
    prevRightValue = rightValue, prevLeftValue = leftValue;
}

void AutoTestLpRef::changeColor()
{
    switch(ColorDes_)
    {
        case 'a':
            AngleDes_= 0;
            tReached_+=0.01;
            if(tReached_>=3) {tReached_=0, ColorDes_='b', robot_->user_feedback.buzzer->makeNoise(Buzzer::STANDARD_BUZZ),displayOrientation();} //std::cout << "RED" << std::endl, 
            break;
        case 'b': 
            AngleDes_= 45;
            tReached_+=0.01;
            if(tReached_>=3) {tReached_=0, ColorDes_='c', robot_->user_feedback.buzzer->makeNoise(Buzzer::STANDARD_BUZZ),displayOrientation();} //std::cout << "GREEN" << std::endl,
            break;
        case 'c': 
            AngleDes_= 0;
            tReached_+=0.01;
            if(tReached_>=3) {tReached_=0, ColorDes_='d', robot_->user_feedback.buzzer->makeNoise(Buzzer::STANDARD_BUZZ),displayOrientation();} //std::cout << "BLUE" << std::endl,
            break;
        case 'd': 
            AngleDes_= 90;
            tReached_+=0.01;
            if(tReached_>=3) {tReached_=0, ColorDes_='e', robot_->user_feedback.buzzer->makeNoise(Buzzer::STANDARD_BUZZ),displayOrientation();} //std::cout << "YELLOW" << std::endl,
            break;   
        case 'e': 
            AngleDes_= 0;
            tReached_+=0.01;
            if(tReached_>=3) {tReached_=0, ColorDes_='f', robot_->user_feedback.buzzer->makeNoise(Buzzer::STANDARD_BUZZ),displayOrientation();} //std::cout << "YELLOW" << std::endl,
            break;
        case 'f': 
            AngleDes_= 135;
            tReached_+=0.01;
            if(tReached_>=3) {tReached_=0, ColorDes_='g', robot_->user_feedback.buzzer->makeNoise(Buzzer::STANDARD_BUZZ),displayOrientation();} //std::cout << "YELLOW" << std::endl,
            break;
        case 'g': 
            AngleDes_= 0;
            tReached_+=0.01;
            if(tReached_>=3) {tReached_=0, ColorDes_='h', robot_->user_feedback.buzzer->makeNoise(Buzzer::STANDARD_BUZZ),displayOrientation();} //std::cout << "YELLOW" << std::endl,
            break;        
        case 'h': 
            AngleDes_= 180;
            tReached_+=0.01;
            if(tReached_>=3) {tReached_=0, ColorDes_='i', robot_->user_feedback.buzzer->makeNoise(Buzzer::STANDARD_BUZZ),displayOrientation();} //std::cout << "YELLOW" << std::endl,
            break;   
        case 'i': 
            AngleDes_= 0;
            tReached_+=0.01;
            if(tReached_>=3) {tReached_=0, ColorDes_='a', seqFinished_= true, robot_->user_feedback.buzzer->makeNoise(Buzzer::STANDARD_BUZZ),displayOrientation();} //std::cout << "YELLOW" << std::endl,
            break;      
    }
}
void AutoTestLpRef::AutoTest()
{
    switch(Testseq_)
    {
        case 1:
            if(firstTime_)
            {
                logFlag=true;
                lawImu_.setParams(2., 5. * M_PI / 180.);
                controlGain_=2;
                cutoffFrequency=1e-40;
                firstTime_=false;
                displayOrientation();
            }
            changeColor();
            if(seqFinished_==true) {seqFinished_=false, firstTime_=true, Testseq_=2;} //std::cout << "RED" << std::endl, 
            break;
        case 2: 
            if(firstTime_)
            {
                lawImu_.setParams(2., 5. * M_PI / 180.);
                controlGain_=2;
                cutoffFrequency=0.03;
                firstTime_=false;
                displayOrientation();
            }
            changeColor();
            if(seqFinished_==true) {seqFinished_=false, firstTime_=true, Testseq_=3;} //std::cout << "RED" << std::endl, 
            break;
        case 3: 
            if(firstTime_)
            {
                lawImu_.setParams(8., 5. * M_PI / 180.);
                controlGain_=8;
                cutoffFrequency=1e-40;
                firstTime_=false;
                displayOrientation();
            }
            changeColor();
            if(seqFinished_==true) {seqFinished_=false, firstTime_=true, Testseq_=4;} //std::cout << "RED" << std::endl, 
            break;
        case 4: 
            if(firstTime_)
            {
                lawImu_.setParams(8., 5. * M_PI / 180.);
                controlGain_=8;
                cutoffFrequency=0.03;
                firstTime_=false;
                displayOrientation();
            }
            changeColor();
            if(seqFinished_==true) {logFlag=false,seqFinished_=false, firstTime_=true, Testseq_=5;} //std::cout << "RED" << std::endl, 
            break; 
        case 5: 
            if(firstTime_)
            {
                lawImu_.setParams(0., 5. * M_PI / 180.);
                controlGain_=0;
                cutoffFrequency=0.03;
                firstTime_=false;
                std::cout << "FINISHED (type 'exit' to terminate program)" << std::endl;
            }
            break;  
    }
}
void AutoTestLpRef::displayOrientation() {
    const int gridSize = 20; // Grid size
    const double aspectRatioCorrection = 2.0; // Adjust for the aspect ratio
    char grid[gridSize][gridSize + 1]; // +1 for null character

    // Initialize grid with spaces and null characters
    for (int i = 0; i < gridSize; ++i) {
        for (int j = 0; j < gridSize; ++j) {
            grid[i][j] = ' ';
        }
        grid[i][gridSize] = '\0'; // Null-terminate each row for proper printing
    }

    // Calculate start and end points based on AngleDes_
    int mid = gridSize / 2;
    int startX = mid, startY = mid;
    int endX = mid + static_cast<int>((mid - 1) * cos(AngleDes_ * M_PI / 180.0) * aspectRatioCorrection);
    int endY = mid + static_cast<int>((mid - 1) * sin(AngleDes_ * M_PI / 180.0));

    // Ensure the end points are within the grid
    endX = std::max(0, std::min(endX, gridSize - 1));
    endY = std::max(0, std::min(endY, gridSize - 1));

    // Set the starting point
    grid[startY][startX] = 'O'; // 'O' for starting point

    // Bresenham's Line Algorithm to draw the line
    int dx = abs(endX - startX), sx = startX < endX ? 1 : -1;
    int dy = -abs(endY - startY), sy = startY < endY ? 1 : -1;
    int err = dx + dy, e2;

    while (true) {
        if (startX == endX && startY == endY) break;
        e2 = 2 * err;
        if (e2 >= dy) { err += dy; startX += sx; }
        if (e2 <= dx) { err += dx; startY += sy; }
        if (startX != mid || startY != mid) { // Avoid overwriting the starting point
            grid[startY][startX] = 'X'; // 'X' for the line
        }
    }

    // Display the grid
    for (int i = 0; i < gridSize; ++i) {
        std::cout << grid[i] << std::endl;
    }
}
void AutoTestLpRef::actionLoopPb()
{
    // Short-term memory
    static std::list<int> prevConsecCopress(c_nPrevCopress);  // Store multiple previous copress states
    static bool b_waitForRelease = false;  // Signal to wait for both buttons to be released after copress

    // Read pin states and detect rising edge
    int leftPbValue = robot_->btn1, rightPbValue = robot_->btn2;
    // Update copress detection
    bool b_isCopress = (1 - rightPbValue) && (1 - leftPbValue);
    prevConsecCopress.pop_front();  // Remove oldest element
    prevConsecCopress.push_back(b_isCopress);
    bool b_copressCountReached = (std::accumulate(prevConsecCopress.begin(), prevConsecCopress.end(), 0) >= c_nPrevCopress);

    if (b_copressCountReached && !b_waitForRelease){  // Toggle active joint
        actionsArray_[activeJoint_][2]();  // Stop previously active joint
        activeJoint_ = 1 - activeJoint_;   // Change to next active joint
        // Reset short-term memory
        std::fill(prevConsecCopress.begin(), prevConsecCopress.end(), 0);
        b_waitForRelease = true;
        // Indicate copress detection 
        robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    } else {
        if (b_waitForRelease) {
            b_waitForRelease = (rightPbValue * leftPbValue != 1);  // Both pins at HIGH means both buttons released
        } else {
            if (b_isCopress) {  // Do not put joint in motion if both buttons are pressed
                actionsArray_[activeJoint_][2]();
            } else {
                driveJoint(rightPbValue, leftPbValue, actionsArray_[activeJoint_]);
            }
        }
    }
}

void AutoTestLpRef::actionLoopImu()
{
    // Read current forearm orientation from IMU
    getQuatFromImu();
    if (checkOpti) getQuatFromOpti();

    // Compute angular velocities to compensate measured IMU orientation offset
    lawImu_.computeJointAngles(quatRecord_);
    lawImu_.computeJointVelocities();
    if(checkOpti)
    {
        lawOptiHand_.computeJointAngles(quatRecordOptiHand_);
        lawOptiHand_.computeJointVelocities();
        lawOptiTool_.computeJointAngles(quatRecordOptiTool_);
        lawOptiTool_.computeJointVelocities();
    }
    double pronoSupVel = lawImu_.getPronoSupVel();

    int leftPbValue = robot_->btn1, rightPbValue = robot_->btn2;
    /* Operate wrist pronation accordingly
       N.B. On this prototype, the shield's orientation differs from that of other prototypes,
       changing the IMU reference frame to:
       * X pointing backward, along forearm's axis
       * Y pointing right
       * Z pointing upward, vertically
       As a result, a positive wrist rotator velocity indicates pronation (instead of supination) */
    uint8_t absVel = static_cast<uint8_t>(std::min(127., abs(pronoSupVel) * 1.27));
    if(rightPbValue == 0 && leftPbValue == 0)
    {
        absVel=0;
    }
    if (pronoSupVel < 0) {  // Supination
        robot_->joints.wrist_pronation->backward(absVel);
    } else {                // Pronation
        robot_->joints.wrist_pronation->forward(absVel);
    }
    absVel_=absVel;
    updateRefLp();
    // In parallel, operate hand with buttons

    //dont move if both buttons are pressed
    //   if (cnt_ % 50 == 0) {
    //       printf("Button 1: %i, Button 2: %i",rightPbValue, leftPbValue);
    //   }
    //change reference posture if any button is pressed
    if (rightPbValue == 0 && leftPbValue == 0) {  // If any of the buttons is pressed
        tareImu();
        // actionsArray_[0][2]();  // Stop wrist
        // actionsArray_[1][2]();  // Stop hand
        driveJoint(1, 1, handActions_);
    }
    else
    {
        driveJoint(rightPbValue, leftPbValue, handActions_);    
    }
    if (cnt_ % 50 == 0) {
        //printf("%.1f°\t%.1f°\t%u\n\n", lawImu_.getPronoSupAng(), lawImu_.getFlexExtAng(), absVel);
    }
}

void AutoTestLpRef::getQuatFromImu()
{
    double quat[4];

    if (b_useExternalImu) {
        robot_->sensors.yellow_imu->get_quat(quat);
    } else {
        robot_->sensors.bnoImu->getQuat(quat);
    }

    quatRecord_ = Eigen::Quaterniond(quat[0], quat[1], quat[2], quat[3]).normalized();
    if (b_useExternalImu) {
        // Somehow, this fixes discrepancies with BNO reference frame
        // Was the yellow x-IMU sensor configured to output its inverse orientation?
        quatRecord_ = quatRecord_.conjugate();
    }
}

void AutoTestLpRef::tareImu()
{
    lawImu_.initialization();
    for (int iBuf = 1; iBuf <= LawImu2Dof::c_bufferSize; iBuf++) {
        getQuatFromImu();
        lawImu_.initialPositions(quatRecord_, iBuf == LawImu2Dof::c_bufferSize);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}
void AutoTestLpRef::updateRefLp()
{
        // Define your cutoff frequency and sampling period
        //const double cutoffFrequency = 0.03; // Example value in Hz
        const double samplingPeriod = 0.01; // value in seconds (10 ms)
        // Calculate alpha
        const double tau = 1 / (2 * M_PI * cutoffFrequency);
        const double alpha = samplingPeriod / (tau + samplingPeriod);

        // Apply slerp for quaternion filtering
        Eigen::Quaterniond filteredOutput = prevOutput_.slerp(alpha, quatRecord_);

        // Store the filtered output for the next iteration
        prevOutput_ = filteredOutput;

        // Now use filteredOutput as your new reference position
        lawImu_.initialPositions(filteredOutput,true);
}
void AutoTestLpRef::StartLog()
{
    remove("CccLowpassRef.txt");
    _output_file.open("CccLowpassRef.txt",std::ios::app);
    WriteLogHeader();
}
void AutoTestLpRef::WriteLogHeader()
{
    _output_file << "Time [ms]\t";
    _output_file << "ReferenceOrientation PronoSup[deg]\t" << "DiffOrientation PronoSup [deg]\t";
    _output_file << "ReferenceOrientation FlexExt[deg]\t" << "DiffOrientation FlexExt[deg]\t";
    _output_file << "Velocity FlexExt[deg/s]\t" << "Velocity PronoSup[deg/s]\t";
    _output_file << "CutOffFrequency [Hz]\t";
    _output_file << "AngleDesWall[deg]\t" << "JointVelocity [deg]\t";
    //_output_file << "SetWristPosition [rad]\t" << "MeasWristPosition [rad]\t";
    _output_file << "\n";
}
void AutoTestLpRef::LogData()
{
    _output_file << std::setprecision(5) << exec_time << "\t"; //1
    _output_file << std::setprecision(5) << lawImu_.getPronoSupAngRef() <<"\t"; //2
    _output_file << std::setprecision(5) << lawImu_.getPronoSupAng() <<"\t"; //3
    _output_file << std::setprecision(5) << lawImu_.getFlexExtAng()<<"\t"; //4
    _output_file << std::setprecision(5) << lawImu_.getFlexExtAngRef()<<"\t"; //5
    _output_file << std::setprecision(5) << lawImu_.getFlexExtVel()<<"\t"; //6
    _output_file << std::setprecision(5) << lawImu_.getPronoSupVel()<<"\t"; //7
    _output_file << std::setprecision(5) << cutoffFrequency <<"\t"; //8
    _output_file << std::setprecision(5) << AngleDes_ <<"\t"; //9
    _output_file << std::setprecision(5) << (absVel_/1.27) <<"\t"; //10
    if(checkOpti)
    {
        _output_file << std::setprecision(5) << lawOptiHand_.getPronoSupAngRef() <<"\t"; //11
        _output_file << std::setprecision(5) << lawOptiHand_.getPronoSupAng() <<"\t"; //12
        _output_file << std::setprecision(5) << lawOptiHand_.getFlexExtAng()<<"\t"; //13
        _output_file << std::setprecision(5) << lawOptiHand_.getFlexExtAngRef()<<"\t"; //14
        _output_file << std::setprecision(5) << lawOptiHand_.getFlexExtVel()<<"\t"; //15
        _output_file << std::setprecision(5) << lawOptiHand_.getPronoSupVel()<<"\t"; //16

        _output_file << std::setprecision(5) << lawOptiTool_.getPronoSupAngRef() <<"\t"; //17
        _output_file << std::setprecision(5) << lawOptiTool_.getPronoSupAng() <<"\t"; //18
        _output_file << std::setprecision(5) << lawOptiTool_.getFlexExtAng()<<"\t"; //19
        _output_file << std::setprecision(5) << lawOptiTool_.getFlexExtAngRef()<<"\t"; //20
        _output_file << std::setprecision(5) << lawOptiTool_.getFlexExtVel()<<"\t"; //21
        _output_file << std::setprecision(5) << lawOptiTool_.getPronoSupVel()<<"\t"; //22
    }
    _output_file << std::setprecision(5) << controlGain_<<"\t"; //23 (11)
    
    _output_file << "\n";
    //copying logging Data to computer: scp root@10.0.0.1:/opt/CccLowpassRef.txt ~/doc2.txt (works only in real terminal)
}
void AutoTestLpRef::resetBeforeToggle()
{
    // Stop all actuators for safety
    wristActions_[2]();
    handActions_[2]();
    if (b_isImuMode_) {
        tareImu();  // Reset reference frame
    }
    // Indicate toggle detection 
    robot_->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    startTime_ = clock::now();  // Reset timer
}
void AutoTestLpRef::SetCutOffFreqRef()
{
    std::cout << "Choose cut-off frequency [Hz]:" << std::endl;
    std::cout << "choose value between >0 and 0.1" << std::endl;
    std::cout << "Recommended: 0.03 Hz with CCC gain of 2" << std::endl;
    std::cin >> cutoffFrequency;
}
//ALL OPTI functions
void AutoTestLpRef::getQuatFromOpti()
{
    robot_->sensors.optitrack->update();
    optitrack_data_t data = robot_->sensors.optitrack->get_last_data();
    quatRecordOptiHand_ = Eigen::Quaterniond(data.rigidBodies[0].qw,
                                     data.rigidBodies[0].qx,
                                     data.rigidBodies[0].qy,
                                     data.rigidBodies[0].qz).normalized();
    quatRecordOptiTool_ = Eigen::Quaterniond(data.rigidBodies[1].qw,
                                     data.rigidBodies[1].qx,
                                     data.rigidBodies[1].qy,
                                     data.rigidBodies[1].qz).normalized();
}
void AutoTestLpRef::tareOpti()
{
    lawImu_.initialization();
    for (int iBuf = 1; iBuf <= LawImu2Dof::c_bufferSize; iBuf++) {
        if(checkOpti) getQuatFromOpti();
        lawOptiHand_.initialPositions(quatRecordOptiHand_, iBuf == LawImu2Dof::c_bufferSize);
        lawOptiTool_.initialPositions(quatRecordOptiTool_, iBuf == LawImu2Dof::c_bufferSize);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}
