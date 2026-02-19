#ifndef SAMANAGER_H
#define SAMANAGER_H

#include "control/sensortest/testAdc.h"
#include "control/sensortest/testBno.h"
#include "control/sensortest/testNgimuWifi.h"
#include "control/CEAC_3Dof.h"
#include "control/CEAC_2Dof.h"
#include "control/Remote_3Dof.h"
#include "control/Remote_2Dof.h"
#include "sam/sam.h"
#include "sam/system_monitor.h"
#include "ui/menu/menu_console.h"
#include "ui/menu/menu_mqtt.h"
#include "utils/interfaces/mqtt_user.h"
#include "ux/menu/menu_backend.h"
#include <condition_variable>

class SAManager : public MqttUser {
public:
    explicit SAManager();
    ~SAManager();

    void run(bool runPostBoot);
    int returnValue();

private:
    void fill_menus();
    void instantiate_controllers();
    bool autostartItem();
    void flashLedStrip(LedStrip::color);
    void changeLedColorCli(std::string args);
    void printButtonStates();

    int returnValue_;  // Value returned by SAM on exit

    std::condition_variable _cv;
    std::mutex _cv_mutex;

    // Test sub-programs for sensors
    std::unique_ptr<TestAdc> _testAdc;
    std::unique_ptr<TestBNO> _testBno;
    std::unique_ptr<TestNgimuWifi> _testNg;
    std::unique_ptr<CEAC_3Dof> _CEAC_3Dof;
    std::unique_ptr<CEAC_2Dof> _CEAC_2Dof;
    std::unique_ptr<Remote_3Dof> _Remote_3Dof;
    std::unique_ptr<Remote_2Dof> _Remote_2Dof;

    // Control sub-programs
    std::unique_ptr<SystemMonitor> _sm;

    // Menu
    std::unique_ptr<MenuBackend> _main_menu;
    std::unique_ptr<MenuMQTT> _menu_mqtt_binding;
    std::unique_ptr<MenuConsole> _menu_console_binding;

    std::shared_ptr<SAM::Components> _robot;
};

#endif // SAMANAGER_H
