#include "samanager.h"
#include "utils/log/log.h"
#include <unistd.h>
#include <bcm2835.h>

#include "ux/mosquittopp/subscription_factory.h"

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
    if (_robot->user_feedback.leds) {
        _robot->user_feedback.leds->setLedColor(0, Led::none);
        _robot->user_feedback.leds->setLedColor(1, Led::none);
        _robot->user_feedback.leds->sendAllBytes();
    }
        //_robot->user_feedback.leds->setBracelet(LedStrip::none);
    _robot->mosfet_gpio = false;
    //    if (_robot->joints.elbow_flexion) {
    //        _robot->joints.elbow_flexion->move_to(0, 20);
    //        usleep(4 * 1000000);
    //    }
}

int SAManager::returnValue()
{
    // 0 - Nominal start: SAM loads main menu then waits
    // 1 - Aborted start: SAM exits after initialization phase
    // 2 - Item autostart successful: SAM immediately starts running a control loop
    // 3 - Item autostart expected but failed
    return returnValue_;
}

void SAManager::run(bool runPostBoot)
{
    // Necessary first step to read jumper switch states with GPIO
    _robot = std::make_shared<SAM::Components>();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    // Abort immediately if SAM is running post-boot but autostart switch is OFF
    // (jumper switch 3 or btn1)
    bool abort = (runPostBoot && _robot->runPostBoot);
    if (abort) {
        returnValue_ = 1;
        //flashLedStrip(LedStrip::red);
    } else {
        // if (_robot->joints.twoDofWrist) {
        //     _robot->joints.twoDofWrist->stopBoth();
        // } else {
        //     if (_robot->joints.wrist_pronation)
        //         _robot->joints.wrist_pronation->forward(0);
        //     if (_robot->joints.wrist_flexion)
        //         _robot->joints.wrist_flexion->forward(0);
        // }
        // if (_robot->joints.elbow_flexion)
        //     _robot->joints.elbow_flexion->forward(0);
        // if (_robot->joints.shoulder_medial_rotation)
        //     _robot->joints.shoulder_medial_rotation->forward(0);

        _robot->mosfet_gpio = true;
        _sm = std::make_unique<SystemMonitor>(_robot);
        _sm->start();
        instantiate_controllers();
        fill_menus();
        abort = autostartItem(runPostBoot);
    }

    // Abort later if SAM is running post-boot but failed to autostart an item
    if (!abort) {
        _robot->user_feedback.buzzer->makeNoise(runPostBoot ? Buzzer::DOUBLE_BUZZ : Buzzer::SHORT_BUZZ);
        std::unique_lock lock(_cv_mutex);
        _cv.wait(lock);
    }
}

bool SAManager::autostartItem(bool isRunningPostBoot)
{
    bool ret = false;  // Whether SAM should be stopped after attempting to autostart

    // Try autostarting an item only if jumper switch 2 or btn1 is ON
    // Blue flash if autostart is successful, purple flash otherwise
    //if (!_robot->autoStart || !_robot->btn1) {
        //if (_cyb) {
        //    returnValue_ = 2;
        //    //flashLedStrip(LedStrip::blue);
        //    std::cout << "Autostart: cyb" << std::endl;
        //    _main_menu->activate_item("cyb");
        //    _cyb->start();
        //} else if (_demofds) {
        //    returnValue_ = 2;
        //    //flashLedStrip(LedStrip::blue);
        //    std::cout << "Autostart: demofds" << std::endl;
        //    _main_menu->activate_item("demofds");
        //    _demofds->start();
        //} else if (_demofds2) {
        //    if (!_robot->joints.hand_taska->isconnected()) {
        //        _main_menu->activate_item("taska");
        //        _robot->joints.hand_taska->menu()->activate_item("connect");
        //        std::cout << "Wait..." << std::endl;
        //        std::this_thread::sleep_for(std::chrono::milliseconds(2000));
        //        _robot->joints.hand_taska->menu()->activate_item("exit");
        //        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        //    }
        //    returnValue_ = 2;
        //    //flashLedStrip(LedStrip::blue);
        //    std::cout << "Autostart: demofds2" << std::endl;
        //    _main_menu->activate_item("demofds2");
        //    _demofds2->start();
        //} else if (_train) {
        //    returnValue_ = 2;
        //    //flashLedStrip(LedStrip::blue);
        //    std::cout << "Autostart: train>" << std::endl;
        //    _main_menu->activate_item("train");
        //    _train->start();
        //else if (_ankle) {
        //    returnValue_ = 2;
        //    // flashLedStrip(LedStrip::blue);
        //    std::cout << "Autostart: ankle" << std::endl;
        //    _main_menu->activate_item("AnkleControl");
        //    _ankle->start();
        //} else {
        //    std::cout << "Found no item to autostart" << std::endl;
        //    returnValue_ = 3;
        //    // flashLedStrip(LedStrip::purple);
        //    // Stop SAM if starting post-boot but no autostart is available
        //    ret = isRunningPostBoot;
        //}
    //} else {
        returnValue_ = static_cast<int>(isRunningPostBoot);
        //flashLedStrip(isRunningPostBoot ? LedStrip::yellow : LedStrip::green);
        // Stop SAM if starting post-boot but no autostart is expected (yellow flash)
        ret = isRunningPostBoot;
        // Otherwise, set LEDs to stay white (after green flash)
        //if (!ret && _robot->user_feedback.leds) {
        //    _robot->user_feedback.leds->setBracelet(LedStrip::white);
        //    std::this_thread::sleep_for(std::chrono::milliseconds(100));
        //}
    //}

    return ret;
}

// void SAManager::flashLedStrip(LedStrip::color col)
// {
//     if (_robot->user_feedback.leds)
//     {
//         _robot->user_feedback.leds->setBracelet(col);
//         std::this_thread::sleep_for(std::chrono::milliseconds(500));
//         _robot->user_feedback.leds->setBracelet(LedStrip::none);
//         std::this_thread::sleep_for(std::chrono::milliseconds(100));
//     }
// }

// void SAManager::changeLedColorCli(std::string args)
// {
//     // Parse command-line arguments to find three to five integers
//     uint8_t ledValues[3] = {50, 50, 50};  // Short-term memory arrays are
//     int rangeValues[2] = {-1, 0};         // initialized with default values
//     std::string substring = args;
//     int argIndex = 0, parsedVal;
//
//     bool keepParsing = true;
//     while (keepParsing) {
//         uint32_t nextPos = substring.find_first_of(' ');  // Arguments are separated by spaces
//         try {
//             parsedVal = stoi(substring.substr(0, nextPos));
//         } catch (std::invalid_argument&) {
//             nextPos = std::string::npos;
//         }
//         // Store parsed argument value in appropriate array
//         if (argIndex < 3) {
//             ledValues[argIndex] = parsedVal;
//         } else {
//             rangeValues[argIndex - 3] = parsedVal;
//         }
//         // Keep parsing until fifth argument or invalid argument is found
//         if ((++argIndex < 5) && (nextPos < substring.size())) {
//             substring = substring.substr(nextPos + 1, std::string::npos);
//         } else {
//             keepParsing = false;
//         }
//     }
//
//     // Update LED color
//     LedStrip::color newColor(ledValues[0], ledValues[1], ledValues[2], 1);
//     // If only three arguments were given, only update bracelet color
//     if (rangeValues[0] < 0) {
//         _robot->user_feedback.leds->setBracelet(newColor);
//     } else  // All five arguments are needed to update range of LEDs
//     if (rangeValues[1] > 0) {
//         _robot->user_feedback.leds->setRange(newColor, rangeValues[0], rangeValues[1]);
//     }
// }

void SAManager::testButtons()
{
    int val1 = _robot->btn1;
        //val2 = _robot->btn2,
        //val3 = _robot->btn3;
    std::cout << "button : " << val1 << std::endl;
}

void SAManager::fill_menus()
{
    // Joints
    //_main_menu->add_submenu_from_user(_robot->joints.elbow_flexion);
    //_main_menu->add_submenu_from_user(_robot->joints.shoulder_medial_rotation);
    //_main_menu->add_submenu_from_user(_robot->joints.wrist_pronation);
    //_main_menu->add_submenu_from_user(_robot->joints.wrist_flexion);
    //_main_menu->add_submenu_from_user(_robot->joints.twoDofWrist);
    //_main_menu->add_submenu_from_user(_robot->joints.hand_taska);
    //_main_menu->add_submenu_from_user(_robot->joints.hand_rsl);
    //_main_menu->add_submenu_from_user(_robot->joints.hand);
    //_main_menu->add_submenu_from_user(_robot->joints.hand_quantum);
    //_main_menu->add_submenu_from_user(_robot->joints.wormGearPan);
    //_main_menu->add_submenu_from_user(_robot->joints.wormGearTilt);

   //_main_menu->add_submenu_from_user(_robot->joints.elbow_flexion_Ktech);
   //_main_menu->add_submenu_from_user(_robot->joints.elbow_flexion_KtechMG4005v2);
   //_main_menu->add_submenu_from_user(_robot->joints.elbow_flexion_KtechMG4010i36);
   // _main_menu->add_submenu_from_user(_robot->joints.elbow_flexion_KtechMG8016Ei6);
    //_main_menu->add_submenu_from_user(_robot->joints.elbow_flexion_KtechMF6010);
    _main_menu->add_submenu_from_user(_robot->joints.elbow_flexion_KtechMF9010);

   //_main_menu->add_submenu_from_user(_robot->joints.platform_acc);

    //_main_menu->add_submenu_from_user(_robot->joints.moteur_test);

    // Sensors
    //_main_menu->add_submenu_from_user(_robot->sensors.touchsensor);
    _main_menu->add_item("btn", "Test buttons", [this](std::string) { this->testButtons(); });
    // if (_robot->sensors.ng_imu) {
    //     std::shared_ptr<MenuBackend> ngimu_submenu = std::make_shared<MenuBackend>("ngimu", "NGIMU submenu");
    //     ngimu_submenu->add_item("id", "Identify", [this](std::string) { _robot->sensors.ng_imu->send_command_identify(); });
    //     ngimu_submenu->add_item("init", "Initialise", [this](std::string) { _robot->sensors.ng_imu->send_command_algorithm_init(); });
    //     ngimu_submenu->add_item("serial", "Get serial number", [this](std::string) { _robot->sensors.ng_imu->send_command_serial_number(); });
    //     _main_menu->add_item(ngimu_submenu);
    // }

    // User feedback
    std::shared_ptr<MenuBackend> buzzer_submenu = std::make_shared<MenuBackend>("buzzer", "Buzzer submenu");
    buzzer_submenu->add_item("sb", "Single buzz", [this](std::string) { _robot->user_feedback.buzzer->makeNoise(Buzzer::STANDARD_BUZZ); });
    buzzer_submenu->add_item("db", "Double buzz", [this](std::string) { _robot->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ); });
    buzzer_submenu->add_item("tb", "Triple buzz", [this](std::string) { _robot->user_feedback.buzzer->makeNoise(Buzzer::TRIPLE_BUZZ); });
    buzzer_submenu->add_item("sd", "Short double buzz", [this](std::string) { _robot->user_feedback.buzzer->makeNoise(Buzzer::SHORT_DOUBLE); });
    _main_menu->add_item(buzzer_submenu);
    //if (_robot->user_feedback.leds) {
    //    _main_menu->add_item("led", "Change LED color", [this](std::string args) { this->changeLedColorCli(args); });
    //}

    // Main controls
    //_main_menu->add_submenu_from_user(_cyb);
    //_main_menu->add_submenu_from_user(_cybf);
    //_main_menu->add_submenu_from_user(_demofds);
    //_main_menu->add_submenu_from_user(_demofds2);
    //_main_menu->add_submenu_from_user(_manipCcc);
    //_main_menu->add_submenu_from_user(_train);
    //_main_menu->add_submenu_from_user(_read);
    //_main_menu->add_submenu_from_user(_testBno);
    //_main_menu->add_submenu_from_user(_drillCcc);
    //_main_menu->add_submenu_from_user(_ankle);
    _main_menu->add_submenu_from_user(_osl);
    _main_menu->add_submenu_from_user(_test);
    //_main_menu->add_submenu_from_user(_ganesh);
    //_main_menu->add_submenu_from_user(_moteurTests);
    //_main_menu->add_submenu_from_user(_impendancebowden);

    // Miscellaneous controls (mostly deprecated)
    std::shared_ptr<MenuBackend> misc_submenu = std::make_shared<MenuBackend>("misc", "Miscellaneous controls");
    //misc_submenu->add_submenu_from_user(_optiCcc);
    //misc_submenu->add_submenu_from_user(_sr);
    //misc_submenu->add_submenu_from_user(_imu);
    //misc_submenu->add_submenu_from_user(_rm);
    //misc_submenu->add_submenu_from_user(_mr);
    //misc_submenu->add_submenu_from_user(_mo);
    //misc_submenu->add_submenu_from_user(_imu);
    //misc_submenu->add_submenu_from_user(_demo);
    //misc_submenu->add_submenu_from_user(_test);
    //misc_submenu->add_submenu_from_user(_hololens);
    //misc_submenu->add_submenu_from_user(_demoimu);
    //misc_submenu->add_submenu_from_user(_demoimu2dof);
    //misc_submenu->add_submenu_from_user(_myo2);
    //misc_submenu->add_submenu_from_user(_jfOpti);
    //misc_submenu->add_submenu_from_user(_jfOptiOrientation);
    //misc_submenu->add_submenu_from_user(_bretelles);
    // misc_submenu->add_submenu_from_user(_vc);
    // misc_submenu->add_submenu_from_user(_recordData);
    // misc_submenu->add_submenu_from_user(_pb);
    // misc_submenu->add_submenu_from_user(_opti);
    if (misc_submenu->getSize() > 1)  // Always contains at least "exit"
        _main_menu->add_item(misc_submenu);

    _main_menu->activate();
}

void SAManager::instantiate_controllers()
{
    // try {
    //     _demofds = std::make_unique<DemoFDS>(_robot);
    // } catch (std::exception&) {
    // }
    // try {
    //     _demofds2 = std::make_unique<DemoFDS2>(_robot);
    // } catch (std::exception&) {
    // }
    // try {
    //     _manipCcc = std::make_unique<ManipCCC>(_robot);
    // } catch (std::exception&) {
    // }
    // try {
    //     _optiCcc = std::make_unique<OptiCCC>(_robot);
    // } catch (std::exception&) {
    // }
    // try {
    //     _drillCcc = std::make_unique<DrillCCC>(_robot);
    // } catch (std::exception&) {
    // }
    // try {
    //     _sr = std::make_unique<SocketReceiver>(_robot);
    // } catch (std::exception&) {
    // }
    // try {
    //     _read = std::make_unique<ReadEmg>(_robot);
    // } catch (std::exception&) {
    // }
    // try {
    //     _cyb = std::make_unique<Cybathlon>(_robot);
    // } catch (std::exception&) {
    // }
    // try {
    //     _cybf = std::make_unique<CybFeedback>(_robot);
    // } catch (std::exception&) {
    // }
    // try {
    //     _train = std::make_unique<TrainingBox>(_robot);
    // } catch (std::exception&) {
    // }
    // try {
    //     _testBno = std::make_unique<TestBNO>(_robot);
    // } catch (std::exception&) {
    // }
    //try {
    //    _ankle = std::make_unique<AnkleControl>(_robot);
    //} catch (std::exception&) {
    //}
    //try {
    //    _moteurTests = std::make_unique<MoteurTests>(_robot);
    //} catch (std::exception&) {
    //}
    try {
        _osl = std::make_unique<OSLControl>(_robot);
    } catch (std::exception&) {
    }
    //try {
    //    _ganesh = std::make_unique<Ganesh>(_robot);
    //} catch (std::exception&) {
    //}

    // Older control sub-programs
    // try {
    //     _vc = std::make_unique<VoluntaryControl>(_robot);
    // } catch (std::exception&) {
    // }
    // try {
    //     _pb = std::make_unique<pushButtons>(_robot);
    // } catch (std::exception&) {
    // }
    // try {
    //     _myo2 = std::make_unique<myo_2electrodes>(_robot);
    // } catch (std::exception&) {
    // }
    // try {
    //     _rm = std::make_unique<RemoteComputerControl>(_robot);
    // } catch (std::exception&) {
    // }
    // try {
    //     _mr = std::make_unique<MatlabReceiver>(_robot);
    // } catch (std::exception&) {
    // }
    // try {
    //     _mo = std::make_unique<MatlabOptimization>(_robot);
    // } catch (std::exception&) {
    // }
    // try {
    //     _opti = std::make_unique<CompensationOptitrack>(_robot);
    // } catch (std::exception&) {
    // }
    // try {
    //     _imu = std::make_unique<CompensationIMU>(_robot);
    // } catch (std::exception&) {
    // }
    // try {
    //     _demo = std::make_unique<Demo>(_robot);
    // } catch (std::exception&) {
    // }
    // try {
    //     _demoimu = std::make_unique<DemoIMU>(_robot);
    // } catch (std::exception&) {
    // }
    // try {
    //     _demoimu2dof = std::make_unique<DemoIMU2dof>(_robot);
    // } catch (std::exception&) {
    // }
    try {
         _test = std::make_unique<Test>(_robot);
     } catch (std::exception&) {
     }
    // try {
    //     _hololens = std::make_unique<Hololens>(_robot);
    // } catch (std::exception&) {
    // }
    // try {
    //     _jfOpti = std::make_unique<JacobianFormulationOpti>(_robot);
    // } catch (std::exception&) {
    // }
    // try {
    //     _jfOptiOrientation = std::make_unique<JFOptiOrientation>(_robot);
    // } catch (std::exception&) {
    // }
    // try {
    //     _recordData = std::make_unique<RecordData>(_robot);
    // } catch (std::exception&) {
    // }
    // try {
    //     _bretelles = std::make_unique<ControleBretelles>(_robot);
    // } catch (std::exception&) {
    // }
    // try {
    //     _impendancebowden = std::make_unique<ImpedanceBowden>(_robot);
    // } catch (std::exception&) {
    // }
}
