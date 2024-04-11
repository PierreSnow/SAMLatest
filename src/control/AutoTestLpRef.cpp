#include "AutoTestLpRef.h"
#include "utils/check_ptr.h"
#include <list>
#include <numeric>
#include <ctime>
#include <random>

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
    // minimal value for wrist pronation/supination is 5 (found out the 08.02.2024)
    wristActions_ = { [this]() { robot_->joints.wrist_pronation->backward(10); },  // Turn right (supination)
                      [this]() { robot_->joints.wrist_pronation->forward(5); },   // Turn left (pronation)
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
    // if(cutoffFrequency==0)cutoffFrequency = 0.03; //default value
    cnt_ = 0;
    std::cout<< "Setup done" << std::endl;
    startTime_ = clock::now();
    exec_time=0.01;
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
        if (!AutoTestFinished) AutoTest();
        LogData();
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
void AutoTestLpRef::AutoTest()
{    
    // Desired angles
    static const std::vector<int> angles = 
    {
        // 0, 45, 90, 135, 180, 135, 90, 45, 
        // 0, 45, 0, 90, 0, 135, 0, 180, 
        // 0, 45, 90, 135, 180, 135, 90, 45,
        // 90, 45, 0, 180, 135, 90, 135, 0,
        // 90, 135, 180, 135, 90, 45, 0, 45,
        // 0, 45, 0, 90, 0, 135, 0, 180, 0,
        // 90, 135, 180, 135, 90, 45, 0, 45,
        // 0, 45, 0, 90, 0, 135, 0, 180, 0
        
        //ONLY 45 deg steps
        // 0, 45, 90, 135, 180, 135, 90, 45, 0,
        // 45, 90, 45, 0, 45, 90, 135, 180, 90 ,45,
        // 45, 90, 45, 0, 45, 90, 135, 90, 45,
        // 45, 0, 45, 0, 45, 90, 135, 90, 45,
        // 0, 45, 90, 45, 90, 135, 90, 45, 0
        
        0,45,0
        // 45, 90, 45, 0, 45, 90, 135, 180, 90, 45,
        // 45, 90, 45, 0, 45, 90, 135, 90, 45,

    }; 
    static const std::vector<std::pair<int, double>> testConfigs = {
        //{2, 1e-40}, {2, 0.03}, {8, 1e-40}, {8, 0.03} //1,2,3,4 (Julian1 full)
        //{2, 0.03},{8, 1e-40},{2, 1e-40}, {8, 0.03}, //"more params" 1
        //{2, 0.01},{8, 0.1},{2, 0.1},{8, 0.01}, //"more params" 2
        {2,0.01},{2,0.02},{2,0.03},
    };

    //randomise the sequence of configurations
    // static bool firstTime_ = true;
    if(firstTime_)
    {
        //very first frame
    }

    if(checkOpti) 
    {
        //_mqtt.publish("sam/eeGlobaltotx", std::to_string(lawOptiTool_.getAngRotationX()));
        _mqtt.publish("sam/eeGlobalroty", std::to_string(lawOptiTool_.getAngRotationZ()));
        //publish diff quaternion
        _mqtt.publish("sam/diffQuatForearmw", std::to_string(lawOptiTool_.getDiffQuatForearm().w()));
        _mqtt.publish("sam/diffQuatForearmx", std::to_string(lawOptiTool_.getDiffQuatForearm().x()));
        _mqtt.publish("sam/diffQuatForearmy", std::to_string(lawOptiTool_.getDiffQuatForearm().y()));
        _mqtt.publish("sam/diffQuatForearmz", std::to_string(lawOptiTool_.getDiffQuatForearm().z()));
        //_mqtt.publish("sam/eeGlobalrotz", std::to_string(lawOptiTool_.getAngRotationZ()));
    }
    else 
    {
        //_mqtt.publish("sam/eeGlobaltotx", std::to_string(0));
        _mqtt.publish("sam/eeGlobalroty", std::to_string(0));
        //_mqtt.publish("sam/eeGlobalrotz", std::to_string(0));

    }
    static double withinToleranceTime = 0.0;
    double angleTolerance = 2.0;
    double timeTolerance = 50.0;
    //if (std::abs(fabs(lawOptiTool_.getAngRotationZ()) - AngleDes_) <= angleTolerance) 
    if(1){
        withinToleranceTime += 0.01;
        if (withinToleranceTime >= timeTolerance) {
            // Check if all test sequences have been completed
            if (testIndex >= testConfigs.size()) {
                std::cout << "FINISHED (type 'exit' to terminate program)" << std::endl;
                AutoTestFinished = true;
                _output_file.close();
                return;
            }

            // Perform the current test
            const auto& config = testConfigs[testIndex];
            lawImu_.setParams(config.first, 5. * M_PI / 180.);
            controlGain_ = config.first;
            cutoffFrequency = config.second;

            AngleDes_ = angles[angleIndex]; // Set the desired angle
            angleIndex = (angleIndex + 1) % angles.size(); // Move to the next angle

            // Check if the current test sequence is finished
            if (angleIndex == 0) {
                testIndex++;  // Move to the next test configuration
                //logFlag = (testIndex < testConfigs.size());  // Disable logging after the last test
            }

            //displayOrientation();
            _mqtt.publish("sam/angleDes", std::to_string(AngleDes_));
            _mqtt.publish("sam/Gain", std::to_string(controlGain_));
            _mqtt.publish("sam/cutOff", std::to_string(cutoffFrequency));
            tReached_ = 0;
            withinToleranceTime = 0.0;
        }
    } else {
        withinToleranceTime = 0.0;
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
    std::string subjectName;
    // std::cout << "\nEnter the name of the subject: ";
    // std::cin >> subjectName;
    subjectName="JulianTest"; //for testing
    // Construct the filename
    filename_ = "AutoTestLowpass1DoF_" + subjectName + ".txt";
    // Remove file if it already exists
    std::remove(filename_.c_str());
    // Open the file for appending
    _output_file.open(filename_, std::ios::app);
    if (_output_file.fail()) {
        std::cerr << "Error opening file: " << filename_ << std::endl;
        return;
    }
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
    _output_file << std::setprecision(5) << controlGain_<<"\t"; // 11
    if(checkOpti)
    {
        //hand (input)
        _output_file << std::setprecision(5) << lawOptiHand_.getPronoSupAngRef() <<"\t"; //12
        _output_file << std::setprecision(5) << lawOptiHand_.getPronoSupAng() <<"\t"; //13
        _output_file << std::setprecision(5) << lawOptiHand_.getFlexExtAng()<<"\t"; //14
        _output_file << std::setprecision(5) << lawOptiHand_.getFlexExtAngRef()<<"\t"; //15
        _output_file << std::setprecision(5) << lawOptiHand_.getFlexExtVel()<<"\t"; //16
        _output_file << std::setprecision(5) << lawOptiHand_.getPronoSupVel()<<"\t"; //17
        _output_file << std::setprecision(5) << lawOptiHand_.getDiffQuatForearm().w()<<"\t"; //18
        _output_file << std::setprecision(5) << lawOptiHand_.getDiffQuatForearm().x()<<"\t"; //19
        _output_file << std::setprecision(5) << lawOptiHand_.getDiffQuatForearm().y()<<"\t"; //20
        _output_file << std::setprecision(5) << lawOptiHand_.getDiffQuatForearm().z()<<"\t"; //21

        //tool (end effector/ output)
        _output_file << std::setprecision(5) << lawOptiTool_.getPronoSupAngRef() <<"\t"; //22
        _output_file << std::setprecision(5) << lawOptiTool_.getPronoSupAng() <<"\t"; //23
        _output_file << std::setprecision(5) << lawOptiTool_.getFlexExtAng()<<"\t"; //24
        _output_file << std::setprecision(5) << lawOptiTool_.getFlexExtAngRef()<<"\t"; //25  
        _output_file << std::setprecision(5) << lawOptiTool_.getFlexExtVel()<<"\t"; //26
        _output_file << std::setprecision(5) << lawOptiTool_.getPronoSupVel()<<"\t"; //27
        _output_file << std::setprecision(5) << lawOptiTool_.getAngRotationX()<<"\t"; //28
        _output_file << std::setprecision(5) << lawOptiTool_.getAngRotationY()<<"\t"; //29
        _output_file << std::setprecision(5) << lawOptiTool_.getAngRotationZ()<<"\t"; //30
        _output_file << std::setprecision(5) << lawOptiTool_.getDiffQuatForearm().w()<<"\t"; //31
        _output_file << std::setprecision(5) << lawOptiTool_.getDiffQuatForearm().x()<<"\t"; //32
        _output_file << std::setprecision(5) << lawOptiTool_.getDiffQuatForearm().y()<<"\t"; //33
        _output_file << std::setprecision(5) << lawOptiTool_.getDiffQuatForearm().z()<<"\t"; //34

        //IMU current orientation (non diff)
        _output_file << std::setprecision(5) << lawOptiTool_.getCurrQuatForearm().w()<<"\t"; //35
        _output_file << std::setprecision(5) << lawOptiTool_.getCurrQuatForearm().x()<<"\t"; //36
        _output_file << std::setprecision(5) << lawOptiTool_.getCurrQuatForearm().y()<<"\t"; //37
        _output_file << std::setprecision(5) << lawOptiTool_.getCurrQuatForearm().z()<<"\t"; //38
        _output_file << std::setprecision(5) << lawOptiHand_.getDiffQuatForearm().w()<<"\t"; //39
        _output_file << std::setprecision(5) << lawOptiHand_.getDiffQuatForearm().x()<<"\t"; //40
        _output_file << std::setprecision(5) << lawOptiHand_.getDiffQuatForearm().y()<<"\t"; //41
        _output_file << std::setprecision(5) << lawOptiHand_.getDiffQuatForearm().z()<<"\t"; //42
        _output_file << std::setprecision(5) << lawImu_.getCurrQuatForearm().w()<<"\t"; //43
        _output_file << std::setprecision(5) << lawImu_.getCurrQuatForearm().x()<<"\t"; //44
        _output_file << std::setprecision(5) << lawImu_.getCurrQuatForearm().y()<<"\t"; //45
        _output_file << std::setprecision(5) << lawImu_.getCurrQuatForearm().z()<<"\t"; //46
    }
    
    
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