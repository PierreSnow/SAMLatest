#include "samanager.h"
#include "utils/log/log.h"
#include <unistd.h>
#include <bcm2835.h>

SAManager::SAManager()
    : _main_menu(std::make_unique<MenuBackend>("main", "Main menu", [this] { _cv.notify_one(); }))
{
    bcm2835_init();

    if (isatty(fileno(stdin))) {
        _menu_console_binding = std::make_unique<MenuConsole>();
    } else {
        info() << "No TTY detected, console UI disabled.";
    }
    _menu_mqtt_binding = std::make_unique<MenuMQTT>();

    _sm = std::make_unique<SystemMonitor>();
    _sm->start();
}

SAManager::~SAManager()
{
    _menu_mqtt_binding->show_message("Exited gracefully.");
    if (_robot->user_feedback.leds)
        _robot->user_feedback.leds->set(LedStrip::none, 11);
    _robot->mosfet_gpio = false;
    //    if (_robot->joints.elbow_flexion) {
    //        _robot->joints.elbow_flexion->move_to(0, 20);
    //        usleep(4 * 1000000);
    //    }
}

void SAManager::run()
{
    _robot = std::make_shared<SAM::Components>();

    if (_robot->joints.wrist_pronation)
        _robot->joints.wrist_pronation->forward(0);
    if (_robot->joints.wrist_flexion)
        _robot->joints.wrist_flexion->forward(0);
    if (_robot->joints.elbow_flexion)
        _robot->joints.elbow_flexion->forward(0);
    if (_robot->joints.shoulder_medial_rotation)
        _robot->joints.shoulder_medial_rotation->forward(0);

    if (_robot->user_feedback.leds)
        _robot->user_feedback.leds->set(LedStrip::white, 11);

    _robot->mosfet_gpio = true;

    instantiate_controllers();
    fill_menus();
    bool keepRunning = autostart_demo();

    if (keepRunning) {
        std::unique_lock lock(_cv_mutex);
        _cv.wait(lock);
    }
    std::cout << "Exiting..." << std::endl;
}

void SAManager::fill_menus()
{
    std::shared_ptr<MenuBackend> buzzer_submenu = std::make_shared<MenuBackend>("buzzer", "Buzzer submenu");
    buzzer_submenu->add_item("sb", "Single Buzz", [this](std::string) { _robot->user_feedback.buzzer->makeNoise(Buzzer::STANDARD_BUZZ); });
    buzzer_submenu->add_item("db", "Double Buzz", [this](std::string) { _robot->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ); });
    buzzer_submenu->add_item("tb", "Triple Buzz", [this](std::string) { _robot->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ); });
    _main_menu->add_item(buzzer_submenu);

    if (_robot->sensors.ng_imu) {
        std::shared_ptr<MenuBackend> ngimu_submenu = std::make_shared<MenuBackend>("ngimu", "NGIMU submenu");
        ngimu_submenu->add_item("id", "Identify", [this](std::string) { _robot->sensors.ng_imu->send_command_identify(); });
        ngimu_submenu->add_item("init", "Initialise", [this](std::string) { _robot->sensors.ng_imu->send_command_algorithm_init(); });
        ngimu_submenu->add_item("serial", "Get serial number", [this](std::string) { _robot->sensors.ng_imu->send_command_serial_number(); });
        _main_menu->add_item(ngimu_submenu);
    }

    _main_menu->add_submenu_from_user(_adc);
    _main_menu->add_submenu_from_user(_cyb);

    _main_menu->add_submenu_from_user(_robot->joints.wrist_flexion);
    _main_menu->add_submenu_from_user(_robot->joints.shoulder_medial_rotation);
    _main_menu->add_submenu_from_user(_robot->joints.wrist_pronation);
    _main_menu->add_submenu_from_user(_robot->joints.elbow_flexion);
    _main_menu->add_submenu_from_user(_robot->joints.hand);
    _main_menu->add_submenu_from_user(_robot->joints.hand_quantum);
    _main_menu->add_submenu_from_user(_robot->joints.hand_taska);
    _main_menu->add_submenu_from_user(_robot->joints.hand_rsl);
    _main_menu->add_submenu_from_user(_robot->joints.moteur_test);
    // _main_menu->add_submenu_from_user(_vc);
    _main_menu->add_submenu_from_user(_rm);
    _main_menu->add_submenu_from_user(_mr);
    _main_menu->add_submenu_from_user(_mo);
    _main_menu->add_submenu_from_user(_imu);
    //    _main_menu->add_submenu_from_user(_opti);
    _main_menu->add_submenu_from_user(_demo);
    _main_menu->add_submenu_from_user(_test);
    _main_menu->add_submenu_from_user(_train);
    _main_menu->add_submenu_from_user(_hololens);
    _main_menu->add_submenu_from_user(_demofds);
    _main_menu->add_submenu_from_user(_demoimu);
    _main_menu->add_submenu_from_user(_demoimu2dof);
    // _main_menu->add_submenu_from_user(_pb);
    _main_menu->add_submenu_from_user(_myo2);
    _main_menu->add_submenu_from_user(_jfOpti);
    _main_menu->add_submenu_from_user(_jfOptiOrientation);
    // _main_menu->add_submenu_from_user(_recordData);
    _main_menu->add_submenu_from_user(_bretelles);
    _main_menu->add_submenu_from_user(_robot->sensors.touchsensor);

    _main_menu->activate();
}

void SAManager::instantiate_controllers()
{
    try {
        _vc = std::make_unique<VoluntaryControl>(_robot);
    } catch (std::exception&) {
    }
    try {
        _pb = std::make_unique<pushButtons>(_robot);
    } catch (std::exception&) {
    }
    try {
        _myo2 = std::make_unique<myo_2electrodes>(_robot);
    } catch (std::exception&) {
    }
    try {
        _rm = std::make_unique<RemoteComputerControl>(_robot);
    } catch (std::exception&) {
    }
    try {
        _mr = std::make_unique<MatlabReceiver>(_robot);
    } catch (std::exception&) {
    }
    try {
        _mo = std::make_unique<MatlabOptimization>(_robot);
    } catch (std::exception&) {
    }
    try {
        _opti = std::make_unique<CompensationOptitrack>(_robot);
    } catch (std::exception&) {
    }
    try {
        _imu = std::make_unique<CompensationIMU>(_robot);
    } catch (std::exception&) {
    }
    try {
        _demo = std::make_unique<Demo>(_robot);
    } catch (std::exception&) {
    }
    try {
        _demofds = std::make_unique<DemoFDS>(_robot);
    } catch (std::exception&) {
    }
    try {
        _demoimu = std::make_unique<DemoIMU>(_robot);
    } catch (std::exception&) {
    }
    try {
        _demoimu2dof = std::make_unique<DemoIMU2dof>(_robot);
    } catch (std::exception&) {
    }
    try {
        _adc = std::make_unique<ReadADC>(_robot);
    } catch (std::exception&) {
    }
    try {
        _cyb = std::make_unique<Cybathlon>(_robot);
    } catch (std::exception&) {
    }
    try {
        _test = std::make_unique<Test>(_robot);
    } catch (std::exception&) {
    }
    try {
        _train = std::make_unique<TrainingBox>(_robot);
    } catch (std::exception&) {
    }
    try {
        _hololens = std::make_unique<Hololens>(_robot);
    } catch (std::exception&) {
    }
    try {
        _jfOpti = std::make_unique<JacobianFormulationOpti>(_robot);
    } catch (std::exception&) {
    }
    try {
        _jfOptiOrientation = std::make_unique<JFOptiOrientation>(_robot);
    } catch (std::exception&) {
    }
    try {
        _recordData = std::make_unique<RecordData>(_robot);
    } catch (std::exception&) {
    }
    try {
        _bretelles = std::make_unique<ControleBretelles>(_robot);
    } catch (std::exception&) {
    }
}

bool SAManager::autostart_demo()
{
    bool ret = true;

    if (_robot->autostart_gpio) {  // Jumper switch 3
        _robot->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
        if (_cyb) {
            std::cout << "Autostart cyb" << std::endl;
            /* @SM autostart Cybathlon
            _main_menu->activate_item("cyb");
            _cyb->start();
            */
        } else if (_train) {
            std::cout << "Autostart train" << std::endl;
            _main_menu->activate_item("train");
            _train->start();
        } else if (_demofds) {
            std::cout << "Autostart demofds" << std::endl;
            _main_menu->activate_item("demofds");
            _demofds->start();
        }
        /*if (_demo) {
            _robot->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
            _main_menu->activate_item("demo");
            _demo->start();
        }*/
    } else if (_robot->demo_gpio) {  // Jumper switch 2
        std::cout << "Demo no autostart" << std::endl;
        _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);
    } else  {
            ret = false;
    }

    return ret;
}
