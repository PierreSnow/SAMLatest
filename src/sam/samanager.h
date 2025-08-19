#ifndef SAMANAGER_H
#define SAMANAGER_H

#include "control/CEAC.h"
#include "control/CEAC_2Dof.h"
#include "control/CEAC_3Dof.h"
#include "control/CEAC_2Dof_Chris.h"
#include "control/CEAC_elb_switch.h"
#include "control/wk_ceac_fil.h"
#include "control/wk_ceac_pince.h"
#include "control/wk_ceac_reach.h"
#include "control/wk_ceac_uni.h"
#include "control/wk_remote_2dof.h"
#include "control/EMG_2Dof.h"
#include "control/custom_EMG_WJ.h"
#include "control/CccRefBtn.h"
#include "control/AutoTestLpRef.h"
#include "control/compensation_imu.h"
#include "control/compensation_optitrack.h"
#include "control/cybathlon.h"
#include "control/controle_bretelles.h"
#include "control/demo.h"
#include "control/demoFds.h"
#include "control/demoFds2.h"
#include "control/demo_imu.h"
#include "control/demo_imu_2dof.h"
#include "control/drillCCC.h"
#include "control/manipCCC.h"
#include "control/optiCCC.h"
#include "control/jf_opti.h"
#include "control/jfoptiorientation.h"
#include "control/matlab_optimization.h"
#include "control/matlab_receiver.h"
#include "control/socketReceiver.h"
#include "control/myo_2electrodes.h"
#include "control/pushbuttons.h"
#include "control/read_adc.h"
#include "control/recorddata.h"
#include "control/remote_computer_control.h"
#include "control/test.h"
#include "control/testBNO.h"
#include "control/testNGIMU.h"
#include "control/testMYO.h"
#include "control/training_box.h"
#include "control/hololens.h"
#include "control/voluntary_control.h"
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
    bool autostartItem(bool isRunningPostBoot);
    // void autostart_adc();
    void flashLedStrip(LedStrip::color);
    void changeLedColorCli(std::string args);
    void testButtons();

    int returnValue_;  // Value returned by SAM on exit

    std::condition_variable _cv;
    std::mutex _cv_mutex;

    // Control sub-programs
    std::unique_ptr<Cybathlon> _cyb;
    std::unique_ptr<DemoFDS> _demofds;
    std::unique_ptr<DemoFDS2> _demofds2;
    std::unique_ptr<TrainingBox> _train;
    std::unique_ptr<ManipCCC> _manipCcc;
    std::unique_ptr<OptiCCC> _optiCcc;
    std::unique_ptr<DrillCCC> _drillCcc;
    std::unique_ptr<TestBNO> _testBno;
    std::unique_ptr<TestNGIMU> _testNGIMU;
    std::unique_ptr<TestMYO> _testMyo;
    std::unique_ptr<ReadADC> _adc;
    std::unique_ptr<SocketReceiver> _sr;
    std::unique_ptr<CccRefBtn> _CccRefBtn;
    std::unique_ptr<AutoTestLpRef> _AutoTestLpRef;
    std::unique_ptr<CEAC> _CEAC;
    std::unique_ptr<CEAC_2Dof> _CEAC_2Dof;
    std::unique_ptr<CEAC_3Dof> _CEAC_3Dof;
    std::unique_ptr<CEAC_2Dof_Chris> _CEAC_2Dof_Chris;
    std::unique_ptr<CEAC_elb_switch> _CEAC_elb_switch;

    std::unique_ptr<wk_ceac_fil> _wk_ceac_fil;
    std::unique_ptr<wk_ceac_pince> _wk_ceac_pince;
    std::unique_ptr<wk_ceac_reach> _wk_ceac_reach;
    std::unique_ptr<wk_ceac_uni> _wk_ceac_uni;
    std::unique_ptr<wk_remote_2dof> _wk_remote_2dof;
    std::unique_ptr<EMG_2Dof> _EMG_2Dof;
    std::unique_ptr<custom_EMG_WJ> _custom_EMG_WJ;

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
    std::unique_ptr<Hololens> _hololens;

    // Menu
    std::unique_ptr<MenuBackend> _main_menu;
    std::unique_ptr<MenuMQTT> _menu_mqtt_binding;
    std::unique_ptr<MenuConsole> _menu_console_binding;

    std::shared_ptr<SAM::Components> _robot;
};

#endif // SAMANAGER_H
