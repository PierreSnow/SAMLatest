#include "samanager.h"
#include "utils/log/log.h"
#include <unistd.h>
#include <bcm2835.h>

SAManager::SAManager()
    : returnValue_(0)
    , _main_menu(std::make_unique<MenuBackend>("main", "Main menu", [this] { _cv.notify_one(); }))
{
    bcm2835_init();

    if (isatty(fileno(stdin))) {
        _menu_console_binding = std::make_unique<MenuConsole>();
    } else {
        info() << "No TTY detected, console UI disabled.";
    }
    _menu_mqtt_binding = std::make_unique<MenuMQTT>();
}

SAManager::~SAManager()
{
    _menu_mqtt_binding->show_message("Exited gracefully.");
    if (_robot->user_feedback.leds)
        _robot->user_feedback.leds->setBracelet(LedStrip::none);
    _robot->mosfet_gpio = false;
}

int SAManager::returnValue()
{
    // 0 Green  - Nominal start: SAM loads main menu then waits
    // 1 Red    - Aborted start: SAM exits after initialization phase
    // 2 Blue   - Item autostart successful: SAM immediately starts running a control loop
    // 3 Yellow - Item autostart expected but failed
    return returnValue_;
}

void SAManager::run(bool calledPostBoot)
{
    // Necessary first step to read jumper switch states with GPIO
    _robot = std::make_shared<SAM::Components>();
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    // Abort immediately if SAM was called post-boot but autostart switch is OFF
    // (jumper switch 2 or btn1)
    // Switch OFF = GPIO state HIGH
    bool abort = (calledPostBoot && _robot->noAutostart && _robot->btn1);

    if (abort) {
        returnValue_ = 1;
        flashLedStrip(LedStrip::red);
    } else {
        // Release/stop all available actuators
        if (_robot->joints.twoDofWrist) {
            _robot->joints.twoDofWrist->releaseActuators();
        } else {
            if (_robot->joints.wrist_pronation)
                _robot->joints.wrist_pronation->forward(0);
            if (_robot->joints.wrist_flexion)
                _robot->joints.wrist_flexion->forward(0);
        }
        if (_robot->joints.elbow_flexion)
            _robot->joints.elbow_flexion->forward(0);
        if (_robot->joints.shoulder_medial_rotation)
            _robot->joints.shoulder_medial_rotation->forward(0);

        //_robot->mosfet_gpio = true;

        _sm = std::make_unique<SystemMonitor>(_robot);
        _sm->start();
        instantiate_controllers();
        fill_menus();

        if (calledPostBoot) {
            // SAM should also abort if it was called post-boot but failed to autostart an item
            abort = autostartItem();
        } else {
            flashLedStrip(LedStrip::green);
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            _robot->user_feedback.leds->setBracelet(LedStrip::white);
        }
    }

    if (!abort) {
        _robot->user_feedback.buzzer->makeNoise(calledPostBoot ? Buzzer::DOUBLE_BUZZ : Buzzer::SHORT_BUZZ);
        std::unique_lock lock(_cv_mutex);
        _cv.wait(lock);
    }
}

bool SAManager::autostartItem()
{
    bool ret = false;  // Whether SAM should abort after this attempt to autostart

    // Blue flash if autostart is successful, yellow flash otherwise
    if (_cyb) {
        returnValue_ = 2;
        flashLedStrip(LedStrip::blue);
        _main_menu->activate_item("cyb");
        _cyb->start();
    } else if (_demoEmgPot) {
        returnValue_ = 2;
        flashLedStrip(LedStrip::blue);
        _main_menu->activate_item("emgpot");
        _demoEmgPot->start();
    } else if (_demofds2) {
        returnValue_ = 2;
        flashLedStrip(LedStrip::blue);
        _main_menu->activate_item("demofds2");
        _demofds2->start();
    } else if (_demofds) {
        returnValue_ = 2;
        flashLedStrip(LedStrip::blue);
        _main_menu->activate_item("demofds");
        _demofds->start();
    } else if (_train) {
        returnValue_ = 2;
        flashLedStrip(LedStrip::blue);
        _main_menu->activate_item("train");
        _train->start();
    } else {
        returnValue_ = 3;
        flashLedStrip(LedStrip::yellow);
        // Stop SAM if no autostart is available
        ret = true;
    }

    return ret;
}

void SAManager::fill_menus()
{
    // Joints
    // - RoboClaw-based
    _main_menu->add_submenu_from_user(_robot->joints.elbow_flexion);
    _main_menu->add_submenu_from_user(_robot->joints.shoulder_medial_rotation);
    _main_menu->add_submenu_from_user(_robot->joints.wrist_pronation);
    _main_menu->add_submenu_from_user(_robot->joints.wrist_flexion);
    _main_menu->add_submenu_from_user(_robot->joints.twoDofWrist);
    _main_menu->add_submenu_from_user(_robot->joints.wormGearPan);
    _main_menu->add_submenu_from_user(_robot->joints.wormGearTilt);

    _main_menu->add_submenu_from_user(_robot->joints.servo);
    // - EPOS-based
    //_main_menu->add_submenu_from_user(_robot->joints.moteur_test);
    // - LKTech
    _main_menu->add_submenu_from_user(_robot->joints.lkTechElbow);
    _main_menu->add_submenu_from_user(_robot->joints.bowden);
    // - Hands
    _main_menu->add_submenu_from_user(_robot->joints.hand_taska);
    _main_menu->add_submenu_from_user(_robot->joints.hand_rsl);
    _main_menu->add_submenu_from_user(_robot->joints.hand);
    _main_menu->add_submenu_from_user(_robot->joints.hand_quantum);
    // - DAC submenu for direct access to analog output commands
    std::shared_ptr<MenuBackend> dacSubmenu = std::make_shared<MenuBackend>("dac", "DAC commands");
    dacSubmenu->add_item("devz", "Change to device address 0", [this](std::string) { _robot->joints.handDac->changeAddress(0x60); });
    dacSubmenu->add_item("devo", "Change to device address 1", [this](std::string) { _robot->joints.handDac->changeAddress(0x61); });
    dacSubmenu->add_item("c", "Output on DAC channel", [this](std::string arg) { writeDacOutput(arg); });
    dacSubmenu->add_item("s", "Stop all channels", [this](std::string) { _robot->joints.handDac->analogWrite(0, 0, 0, 0); });
    _main_menu->add_item(dacSubmenu);

    // Sensors
    _main_menu->add_item("btn", "Print button states", [this](std::string) { this->printButtonStates(); });
    _main_menu->add_submenu_from_user(_testAdc);
    _main_menu->add_submenu_from_user(_saveData);
    _main_menu->add_submenu_from_user(_testBno);
    _main_menu->add_submenu_from_user(_testNg);
    _main_menu->add_submenu_from_user(_testNgWifi);

    // User feedback
    std::shared_ptr<MenuBackend> buzzer_submenu = std::make_shared<MenuBackend>("buzzer", "Buzzer");
    buzzer_submenu->add_item("sb", "Single buzz", [this](std::string) { _robot->user_feedback.buzzer->makeNoise(Buzzer::STANDARD_BUZZ); });
    buzzer_submenu->add_item("db", "Double buzz", [this](std::string) { _robot->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ); });
    buzzer_submenu->add_item("tb", "Triple buzz", [this](std::string) { _robot->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ); });
    buzzer_submenu->add_item("sd", "Short double buzz", [this](std::string) { _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_DOUBLE); });
    _main_menu->add_item(buzzer_submenu);
    if (_robot->user_feedback.leds) {
        _main_menu->add_item("led", "Change LED color", [this](std::string args) { this->changeLedColorCli(args); });
    }

    // Main controls
    _main_menu->add_submenu_from_user(_cyb);
    _main_menu->add_submenu_from_user(_cybf);
    _main_menu->add_submenu_from_user(_cyb39);
    _main_menu->add_submenu_from_user(_cybCeac);
    _main_menu->add_submenu_from_user(_demoEmgPot);
    _main_menu->add_submenu_from_user(_demofds);
    _main_menu->add_submenu_from_user(_demofds2);
    _main_menu->add_submenu_from_user(_drillCcc);
    _main_menu->add_submenu_from_user(_drillStab);

    // Miscellaneous controls (mostly deprecated)
    std::shared_ptr<MenuBackend> misc_submenu = std::make_shared<MenuBackend>("misc", "Miscellaneous controls");
    misc_submenu->add_submenu_from_user(_test);
    misc_submenu->add_submenu_from_user(_train);
    /*misc_submenu->add_submenu_from_user(_sr);
    misc_submenu->add_submenu_from_user(_recArm);
    misc_submenu->add_submenu_from_user(_rw);
    misc_submenu->add_submenu_from_user(_hololens); */

    /*misc_submenu->add_submenu_from_user(_imu);
    misc_submenu->add_submenu_from_user(_rm);
    misc_submenu->add_submenu_from_user(_mr);
    misc_submenu->add_submenu_from_user(_mo);
    misc_submenu->add_submenu_from_user(_demo);
    misc_submenu->add_submenu_from_user(_demoimu);
    misc_submenu->add_submenu_from_user(_demoimu2dof);
    misc_submenu->add_submenu_from_user(_myo2);
    misc_submenu->add_submenu_from_user(_jfOpti);
    misc_submenu->add_submenu_from_user(_jfOptiOrientation);
    misc_submenu->add_submenu_from_user(_bretelles);
    misc_submenu->add_submenu_from_user(_vc);
    misc_submenu->add_submenu_from_user(_recordData);
    misc_submenu->add_submenu_from_user(_pb);
    misc_submenu->add_submenu_from_user(_opti);*/
    if (misc_submenu->getSize() > 1)  // A sub-menu always contains at least "exit"
        _main_menu->add_item(misc_submenu);

    _main_menu->activate();
}

void SAManager::instantiate_controllers()
{
    try {
        _cyb = std::make_unique<Cybathlon>(_robot);
    } catch (std::exception&) { }
    try {
        _cybf = std::make_unique<CybFeedback>(_robot);
    } catch (std::exception&) { }
    try {
        _cyb39 = std::make_unique<Cyb39>(_robot);
    } catch (std::exception&) { }
    try {
        _cybCeac = std::make_unique<CybCeac>(_robot);
    } catch (std::exception&) { }
    try {
        _demoEmgPot = std::make_unique<DemoEmgPot>(_robot);
        // Disable low battery warning, to avoid disturbing participants during experiment
        _sm->setThreshold(5.);
    } catch (std::exception&) { }
    try {
        _demofds = std::make_unique<DemoFDS>(_robot);
    } catch (std::exception&) { }
    try {
        _demofds2 = std::make_unique<DemoFDS2>(_robot);
    } catch (std::exception&) { }
    try {
        _drillCcc = std::make_unique<DrillCCC>(_robot);
    } catch (std::exception&) { }
    try {
        _drillStab = std::make_unique<DrillStab>(_robot);
    } catch (std::exception&) { }

    // Test sub-programs for sensors
    try {
        _testAdc = std::make_unique<TestAdc>(_robot);
    } catch (std::exception&) { }
    try {
        _saveData = std::make_unique<SaveData>(_robot);
    } catch (std::exception&) { }
    try {
        _testBno = std::make_unique<TestBNO>(_robot);
    } catch (std::exception&) { }
    try {
        _testNg = std::make_unique<TestNgimu>(_robot);
    } catch (std::exception&) { }
    try {
        _testNgWifi = std::make_unique<TestNgimuWifi>(_robot);
    } catch (std::exception&) { }

    // Rarely used control sub-programs
    try {
        _test = std::make_unique<Test>(_robot);
    } catch (std::exception&) { }
    try {
        _train = std::make_unique<TrainingBox>(_robot);
    } catch (std::exception&) { }
    /*try {
        _sr = std::make_unique<SocketReceiver>(_robot);
    } catch (std::exception&) { }
    try {
        _recArm = std::make_unique<RecordArmband>(_robot);
    } catch (std::exception&) { }
    try {
        _rw = std::make_unique<RelayWrist>(_robot);
    } catch (std::exception&) { }
    try {
        _hololens = std::make_unique<Hololens>(_robot);
    } catch (std::exception&) { }*/

    // Deprecated sub-programs
    /*try {
        _vc = std::make_unique<VoluntaryControl>(_robot);
    } catch (std::exception&) { }
    try {
        _pb = std::make_unique<pushButtons>(_robot);
    } catch (std::exception&) { }
    try {
        _myo2 = std::make_unique<myo_2electrodes>(_robot);
    } catch (std::exception&) { }
    try {
        _rm = std::make_unique<RemoteComputerControl>(_robot);
    } catch (std::exception&) { }
    try {
        _mr = std::make_unique<MatlabReceiver>(_robot);
    } catch (std::exception&) { }
    try {
        _mo = std::make_unique<MatlabOptimization>(_robot);
    } catch (std::exception&) { }
    try {
        _opti = std::make_unique<CompensationOptitrack>(_robot);
    } catch (std::exception&) { }
    try {
        _imu = std::make_unique<CompensationIMU>(_robot);
    } catch (std::exception&) { }
    try {
        _demo = std::make_unique<Demo>(_robot);
    } catch (std::exception&) { }
    try {
        _demoimu = std::make_unique<DemoIMU>(_robot);
    } catch (std::exception&) { }
    try {
        _demoimu2dof = std::make_unique<DemoIMU2dof>(_robot);
    } catch (std::exception&) { }
    try {
        _jfOpti = std::make_unique<JacobianFormulationOpti>(_robot);
    } catch (std::exception&) { }
    try {
        _jfOptiOrientation = std::make_unique<JFOptiOrientation>(_robot);
    } catch (std::exception&) { }
    try {
        _recordData = std::make_unique<RecordData>(_robot);
    } catch (std::exception&) { }
    try {
        _bretelles = std::make_unique<ControleBretelles>(_robot);
    } catch (std::exception&) { }
    */
}

void SAManager::flashLedStrip(LedStrip::color col)
{
    if (_robot->user_feedback.leds)
    {
        _robot->user_feedback.leds->setBracelet(col);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        _robot->user_feedback.leds->setBracelet(LedStrip::none);
    }
}

void SAManager::changeLedColorCli(std::string args)
{
    // Parse command-line arguments to find three to five integers
    uint8_t ledValues[3] = {50, 50, 50};  // Short-term memory arrays are
    int rangeValues[2] = {-1, 0};         // initialized with default values

    std::string substring = args;
    int argIndex = 0, parsedVal;
    bool keepParsing = true;
    while (keepParsing) {
        uint32_t nextPos = substring.find_first_of(' ');  // Arguments are separated by spaces
        try {
            parsedVal = stoi(substring.substr(0, nextPos));
        } catch (std::invalid_argument&) {
            nextPos = std::string::npos;
        }
        // Store parsed argument value in appropriate array
        if (argIndex < 3) {
            ledValues[argIndex] = parsedVal;
        } else {
            rangeValues[argIndex - 3] = parsedVal;
        }
        // Keep parsing until fifth argument or invalid argument is found
        if ((++argIndex < 5) && (nextPos < substring.size())) {
            substring = substring.substr(nextPos + 1, std::string::npos);
        } else {
            keepParsing = false;
        }
    }

    // Update LED color
    LedStrip::color newColor(ledValues[0], ledValues[1], ledValues[2], 1);
    // If only three arguments were given, only update bracelet color
    if (rangeValues[0] < 0) {
        _robot->user_feedback.leds->setBracelet(newColor);
    }  // All five arguments are needed to update range of LEDs
    else if (rangeValues[1] > 0 && rangeValues[1] > rangeValues[0]) {
        _robot->user_feedback.leds->setRange(newColor, rangeValues[0], rangeValues[1]);
    } else {
        std::cout << "LED - One or more invalid arguments in: " << args << std::endl;
    }
}

void SAManager::writeDacOutput(std::string args)
{
    // Parse command-line arguments
    int values[2] = {0, 1000};  // Initialized with default values

    bool isArgumentInvalid = false;
    std::string substring = args;
    int argIndex = 0;
    bool keepParsing = true;
    while (keepParsing) {
        uint32_t nextPos = substring.find_first_of(' ');  // Arguments are separated by spaces
        try {
            values[argIndex] = stoi(substring.substr(0, nextPos));
        } catch (std::invalid_argument&) {
            nextPos = std::string::npos;
            isArgumentInvalid = true;
        }
        // Keep parsing until second argument or invalid argument is found
        if ((++argIndex < 2) && (nextPos < substring.size())) {
            substring = substring.substr(nextPos + 1, std::string::npos);
        } else {
            keepParsing = false;
        }
    }

    if (isArgumentInvalid) {
        std::cout << "DAC - One or more invalid arguments in: " << args << std::endl;
    }

    // Write given output on given channel, after restricting values to valid ranges
    _robot->joints.handDac->analogWrite(std::max(0, std::min(values[0], 3)),
                                        std::max(0, std::min(values[1], 3000)));
}

void SAManager::printButtonStates()
{
    int val1 = _robot->btn1,
        val2 = _robot->btn2,
        val3 = _robot->btn3;
    printf("%i\t%i\t%i\n", val1, val2, val3);
}
