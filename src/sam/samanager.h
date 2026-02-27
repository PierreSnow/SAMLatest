#ifndef SAMANAGER_H
#define SAMANAGER_H

#include "control/compensation_imu.h"
#include "control/compensation_optitrack.h"
#include "control/controle_bretelles.h"
#include "control/cybathlon.h"
#include "control/cybFeedback.h"
#include "control/cyb39.h"
#include "control/cybCeac.h"
#include "control/demo.h"
#include "control/demoEmgPot.h"
#include "control/demoFds.h"
#include "control/demoFds2.h"
#include "control/demo_imu.h"
#include "control/demo_imu_2dof.h"
#include "control/drillCcc.h"
#include "control/drillStab.h"
#include "control/hololens.h"
#include "control/jfoptiorientation.h"
#include "control/jf_opti.h"
#include "control/matlab_optimization.h"
#include "control/matlab_receiver.h"
#include "control/myo_2electrodes.h"
#include "control/pushbuttons.h"
#include "control/recorddata.h"
#include "control/recordArmband.h"
#include "control/relayWrist.h"
#include "control/remote_computer_control.h"
#include "control/socketReceiver.h"
#include "control/test.h"
#include "control/training_box.h"
#include "control/voluntary_control.h"
#include "control/sensortest/testAdc.h"
#include "control/sensortest/saveData.h"
#include "control/sensortest/testBno.h"
#include "control/sensortest/testNgimu.h"
#include "control/sensortest/testNgimuWifi.h"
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
    void writeDacOutput(std::string args);
    void printButtonStates();

    int returnValue_;  // Value returned by SAM on exit

    std::condition_variable _cv;
    std::mutex _cv_mutex;

    // Test sub-programs for sensors
    std::unique_ptr<SaveData> _saveData;
    std::unique_ptr<TestAdc> _testAdc;
    std::unique_ptr<TestBNO> _testBno;
    std::unique_ptr<TestNgimu> _testNg;
    std::unique_ptr<TestNgimuWifi> _testNgWifi;

    // Control sub-programs
    std::unique_ptr<Cybathlon> _cyb;
    std::unique_ptr<CybFeedback> _cybf;
    std::unique_ptr<Cyb39> _cyb39;
    std::unique_ptr<CybCeac> _cybCeac;
    std::unique_ptr<RelayWrist> _rw;
    std::unique_ptr<DemoEmgPot> _demoEmgPot;
    std::unique_ptr<DemoFDS> _demofds;
    std::unique_ptr<DemoFDS2> _demofds2;
    std::unique_ptr<DrillCCC> _drillCcc;
    std::unique_ptr<DrillStab> _drillStab;

    std::unique_ptr<RecordArmband> _recArm;
    std::unique_ptr<TrainingBox> _train;
    std::unique_ptr<SocketReceiver> _sr;
    std::unique_ptr<Hololens> _hololens;

    std::unique_ptr<VoluntaryControl> _vc;
    std::unique_ptr<pushButtons> _pb;
    std::unique_ptr<myo_2electrodes> _myo2;
    std::unique_ptr<JacobianFormulationOpti> _jfOpti;
    std::unique_ptr<JFOptiOrientation> _jfOptiOrientation;
    std::unique_ptr<RecordData> _recordData;
    std::unique_ptr<CompensationOptitrack> _opti;
    std::unique_ptr<RemoteComputerControl> _rm;
    std::unique_ptr<MatlabOptimization> _mo;
    std::unique_ptr<MatlabReceiver> _mr;
    std::unique_ptr<Demo> _demo;
    std::unique_ptr<DemoIMU> _demoimu;
    std::unique_ptr<DemoIMU2dof> _demoimu2dof;
    std::unique_ptr<SystemMonitor> _sm;
    std::unique_ptr<CompensationIMU> _imu;
    std::unique_ptr<Test> _test;
    std::unique_ptr<ControleBretelles> _bretelles;

    // Menu
    std::unique_ptr<MenuBackend> _main_menu;
    std::unique_ptr<MenuMQTT> _menu_mqtt_binding;
    std::unique_ptr<MenuConsole> _menu_console_binding;

    std::shared_ptr<SAM::Components> _robot;
};

#endif // SAMANAGER_H
