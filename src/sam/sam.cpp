#include "sam.h"

namespace SAM {

Sensors::Sensors()
{
    myoband = Components::make_component<Myoband>("myoband");
    // robot->sensors.myoband = myoband  // Wendo ???
    if (myoband) {
        std::cout << "Myoband found" << std::endl;
        myoband->start();
    }
    else std::cout << "Myoband not found" << std::endl;

    white_imu = Components::make_component<XIMU>("white_imu", "/dev/ximu_white", XIMU::XIMU_LOGLEVEL_NONE, B115200);
    red_imu = Components::make_component<XIMU>("red_imu", "/dev/ximu_red", XIMU::XIMU_LOGLEVEL_NONE, B115200);
    yellow_imu = Components::make_component<XIMU>("yellow_imu", "/dev/ximu_yellow", XIMU::XIMU_LOGLEVEL_NONE, B115200);

    torso_ngimu = Components::make_component<NGIMU_WIFI>("torso_ngimu","torso_ngimu", "10.0.0.1", 8004);
    int cnt = 0;
    do {
        //auto ng_imu = Components::make_component<NGIMU>("ng_imu", "/dev/ngimu"+std::to_string(cnt), B115200);
        ng_imu = Components::make_component<NGIMU>("é", "/dev/ngimu"+std::to_string(cnt), B115200);
        if (ng_imu) {
            while(!ng_imu->is_serialnumber_available())
                ng_imu->send_command_serial_number();
            if (ng_imu->get_serialnumber()=="0035F6E2") {
                //red_ngimu = std::move(ng_imu);
                info() << "red_ngimu";
            }
        }
        ++cnt;
    } while (!ng_imu && cnt<3);

    try {
        bnoImu = Components::make_component<BNO055>("bno", "/dev/i2c-1", BNO055::c_i2cAddr1);
        if (!bnoImu->resetDevice("36 3"))
            bnoImu = nullptr;
    } catch (std::exception& e) {
        std::cout << "BNO - Error while initializing: " << e.what() << std::endl;
        bnoImu = nullptr;
    }

    adc0 = Components::make_component<Adafruit_ADS1115>("adc0", "/dev/i2c-1", 0x48);
    adc1 = Components::make_component<Adafruit_ADS1115>("adc1", "/dev/i2c-1", 0x49);
    adc2 = Components::make_component<Adafruit_ADS1115>("adc2", "/dev/i2c-1", 0x4B);
    adc3 = Components::make_component<Adafruit_ADS1115>("adc3", "/dev/i2c-1", 0x4A);

    optitrack = Components::make_component<OptiListener>("optitrack");
    if (optitrack) {
        optitrack->begin(1511);
    }
    vive = Components::make_component<VIVEListener>("vive");
    if (vive) {
        vive->begin(1511);
    }
    touchsensor = Components::make_component<AT42QT1070>("touch", "/dev/i2c-1");
}

UserFeedback::UserFeedback()
{
    leds = std::make_unique<LedStrip>();
}

Joints::Joints()
{
    elbow_flexion = Components::make_component<CustomElbow>("elbow_v2");
    if (!elbow_flexion) {
        elbow_flexion = Components::make_component<OsmerElbow>("elbow_v1");
        if (!elbow_flexion) {
            elbow_flexion = Components::make_component<ElbowCybathlon>("elbow_cybathlon");
        }
    }

    wrist_pronation = Components::make_component<WristRotator>("wrist_pronation_v2");
    if (!wrist_pronation) {
        wrist_pronation = Components::make_component<PronoSupination>("wrist_pronation_v1");
        if (!wrist_pronation) {
            wrist_pronation = Components::make_component<WristCybathlon>("wrist_pronation_cybathlon");
        }
    }

    hand = Components::make_component<TouchBionicsHand>("touchbionics_hand");
    if (!hand) {
        hand_taska= Components::make_component<TaskaHand>("taska_hand");
        if (hand_taska) {
            hand_taska->connect(TaskaHand::c_TaskaRight);
            if (!hand_taska->isconnected()) {
                std::cout << "TASKA - Right hand not found." << std::endl;
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                hand_taska->connect(TaskaHand::c_TaskaLeft);
                if (!hand_taska->isconnected()) {
                    std::cout << "TASKA - Left hand not found." << std::endl;
                }
            }
        } else {
            hand_rsl = Components::make_component<RSLHand>("rsl_hand");
            // hand_quantum = Components::make_component<QuantumHand>("quantum_hand");
        }
    }

    wrist_flexion = Components::make_component<WristFlexor>("wrist_flexor");
    shoulder_medial_rotation = Components::make_component<ShoulderRotator>("shoulder_medial_rotation");

    // moteur_test = Components::make_component<MoteurTest>("moteur_test");

    // Motors for drill prototype
    wormGearPan = Components::make_component<Worm::WormGearPan>("WormGearPan");
    wormGearTilt = Components::make_component<Worm::WormGearTilt>("WormGearTilt");
}

Components::Components()
    : shield076Epos(17, GPIO::DIR_INPUT, GPIO::PULL_UP)  // Jumper switch 1
    , autoStart(27, GPIO::DIR_INPUT, GPIO::PULL_UP)      // Jumper switch 2
    , runPostBoot(22, GPIO::DIR_INPUT, GPIO::PULL_UP)    // Jumper switch 3
{
    if (shield076Epos) {  // Jumper switch 1 OFF means shield v0.76 (designed for EPOS) is used
        mosfet_gpio = GPIO(18, GPIO::DIR_OUTPUT, GPIO::PULL_DOWN);
        btn1 = GPIO(5, GPIO::DIR_INPUT, GPIO::PULL_UP);
        btn2 = GPIO(6, GPIO::DIR_INPUT, GPIO::PULL_UP);
        btn3 = GPIO(13, GPIO::DIR_INPUT, GPIO::PULL_UP);

        user_feedback.buzzer = std::make_unique<Buzzer>(26);
        user_feedback.leds->setEpos(true);
    } else {
        mosfet_gpio = GPIO(23, GPIO::DIR_OUTPUT, GPIO::PULL_DOWN);
        btn1 = GPIO(6, GPIO::DIR_INPUT, GPIO::PULL_UP);   // Right-most switch in the wrist assembly
        btn2 = GPIO(19, GPIO::DIR_INPUT, GPIO::PULL_UP);  // Central switch in the wrist assembly
        btn3 = GPIO(26, GPIO::DIR_INPUT, GPIO::PULL_UP);

        user_feedback.buzzer = std::make_unique<Buzzer>(21);
    }

    user_feedback.buzzer->set_prio(90);
    user_feedback.buzzer->set_preferred_cpu(2);
    user_feedback.leds->init();
}
}
