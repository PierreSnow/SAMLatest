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
        printf("Releasing all actuators...\n");

        //_robot->mosfet_gpio = true;

        _sm = std::make_unique<SystemMonitor>(_robot);
        _sm->start();
        instantiate_controllers();
        fill_menus();

        if (calledPostBoot) {
            // SAM should also abort if it was called post-boot but failed to autostart an item
            // abort = autostartItem();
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

void SAManager::fill_menus()
{
    // Joints
    // - Hands
    _main_menu->add_submenu_from_user(_robot->joints.hand_taska);
    _main_menu->add_submenu_from_user(_robot->joints.hand_rsl);
    _main_menu->add_submenu_from_user(_robot->joints.hand);
    _main_menu->add_submenu_from_user(_robot->joints.hand_quantum);

    // controllers
    _main_menu->add_submenu_from_user(_CEAC_3Dof);
    _main_menu->add_submenu_from_user(_CEAC_2Dof);
    _main_menu->add_submenu_from_user(_Remote_3Dof);
    _main_menu->add_submenu_from_user(_Remote_2Dof);
    // - LKTech
    _main_menu->add_submenu_from_user(_robot->joints.elbow_flexion);
    _main_menu->add_submenu_from_user(_robot->joints.wrist_pronation);
    _main_menu->add_submenu_from_user(_robot->joints.shoulder_rotation);
     //_main_menu->add_submenu_from_user(_robot->joints.moteur_test);

    // Sensors
    _main_menu->add_item("btn", "Print button states", [this](std::string) { this->printButtonStates(); });
    if (_robot->sensors.ng_imu) {
        std::shared_ptr<MenuBackend> ngimu_submenu = std::make_shared<MenuBackend>("ngimu", "NGIMU");
        ngimu_submenu->add_item("id", "Identify", [this](std::string) { _robot->sensors.ng_imu->send_command_identify(); });
        ngimu_submenu->add_item("init", "Initialise", [this](std::string) { _robot->sensors.ng_imu->send_command_algorithm_init(); });
        ngimu_submenu->add_item("serial", "Get serial number", [this](std::string) { _robot->sensors.ng_imu->send_command_serial_number(); });
        _main_menu->add_item(ngimu_submenu);
    }
    _main_menu->add_submenu_from_user(_testAdc);
    _main_menu->add_submenu_from_user(_testBno);
    _main_menu->add_submenu_from_user(_testNg);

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


    // Miscellaneous controls (mostly deprecated)
    std::shared_ptr<MenuBackend> misc_submenu = std::make_shared<MenuBackend>("misc", "Miscellaneous controls");
    if (misc_submenu->getSize() > 1)  // A sub-menu always contains at least "exit"
        _main_menu->add_item(misc_submenu);

    _main_menu->activate();
}

void SAManager::instantiate_controllers()
{

    try {
        _CEAC_3Dof = std::make_unique<CEAC_3Dof>(_robot);
    } catch (std::exception&) {
    }
    try {
        _CEAC_2Dof = std::make_unique<CEAC_2Dof>(_robot);
    } catch (std::exception&) {
    }
    try {
        _Remote_3Dof = std::make_unique<Remote_3Dof>(_robot);
    } catch (std::exception&) {
    }
    try {
        _Remote_2Dof = std::make_unique<Remote_2Dof>(_robot);
    } catch (std::exception&) {
    }

    // Test sub-programs for sensors
    try {
        _testAdc = std::make_unique<TestAdc>(_robot);
    } catch (std::exception&) { }
    try {
        _testBno = std::make_unique<TestBNO>(_robot);
    } catch (std::exception&) { }
    try {
        _testNg = std::make_unique<TestNgimuWifi>(_robot);
    } catch (std::exception&) { }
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
    } else  // All five arguments are needed to update range of LEDs
    if (rangeValues[1] > 0) {
        _robot->user_feedback.leds->setRange(newColor, rangeValues[0], rangeValues[1]);
    }
}

void SAManager::printButtonStates()
{
    int val1 = _robot->btn1,
        val2 = _robot->btn2,
        val3 = _robot->btn3;
    printf("%i\t%i\t%i\n", val1, val2, val3);
}
