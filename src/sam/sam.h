#ifndef SAM_H
#define SAM_H

#include "components/external/encoder/ATM102.h"
#include "components/external/insole/insole.h"
// #include "components/external/myoband/myoband.h"
#include "components/external/optitrack/optitrack_listener.h"
#include "components/external/platformacc/platformacc.h"
#include "components/external/loadcell/loadcell.h"
// #include "components/external/ximu/ximu.h"
// #include "components/external/ngimu/ngimu.h"
#include "components/external/ngimu/wifi/ngimu_wifi.h"
#include "components/external/treadmill/treadmill_listener.h"
#include "components/internal/actuators/actuator.h"
// #include "components/internal/actuators/custom_elbow.h"
#include "components/internal/actuators/motor_platform.h"
// #include "components/internal/actuators/elbow_cybathlon.h"
// #include "components/internal/actuators/hosmer_elbow.h"
// #include "components/internal/actuators/pronosupination.h"
// #include "components/internal/actuators/shoulder_rotator.h"
// #include "components/internal/actuators/wrist_cybathlon.h"
// #include "components/internal/actuators/wrist_flexor.h"
// #include "components/internal/actuators/wrist_rotator.h"
// #include "components/internal/actuators/epos/moteur_test.h"
// #include "components/internal/actuators/wormGear.h"
// #include "components/internal/actuators/twoDofWrist/wristActuators.h"
// #include "components/internal/actuators/twoDofWrist/wristController.h"
#include "components/internal/adc/adafruit_ads1115.h"
#include "components/internal/touchsensor/at42qt1070.h"
#include "components/internal/gpio/gpio.h"
// #include "components/internal/hand/touch_bionics_hand.h"
// #include "components/internal/hand/quantum_hand.h"
// #include "components/internal/hand/taska_hand.h"
// #include "components/internal/hand/rsl_hand.h"
// #include "components/internal/imu/bno055.h"
#include "ui/sound/buzzer.h"
// #include "ui/visual/ledstrip.h"
#include "ui/visual/led.h"
#include "utils/log/log.h"
#include "utils/named_object.h"
#include "ux/mosquittopp/client.h"
#include <memory>
#include "components/internal/actuators/KtechActuator.h"
//#include "components/internal/actuators/KtechMG4005v2.h"
#include "components/internal/actuators/KtechMG4010i36.h"
//#include "components/internal/actuators/KtechMG8016Ei6.h"
//#include "components/internal/actuators/KtechMF6010.h"
#include "components/internal/actuators/KtechMF9010.h"

namespace SAM {

template <typename U, typename... Ts>
std::unique_ptr<U> make_generic(std::string type, std::string name, Ts... args)
{
    Mosquittopp::Client mqtt;
    mqtt.connect(MOSQUITTO_SERVER_IP, MOSQUITTO_SERVER_PORT);

    std::unique_ptr<U> p;
    try {
        p = std::make_unique<U>(args...);
        mqtt.publish(NamedObject::base_name + "/" + type + "/" + name, std::string("1"), Mosquittopp::Client::QoS1, true);
        info() << "Created this component: " << name;
    } catch (std::exception& e) {
        critical() << "Couldn't create this component: " << name << " (" << e.what() << ")";
        mqtt.publish(NamedObject::base_name + "/" + type + "/" + name, std::string("0"), Mosquittopp::Client::QoS1, true);
    }
    return p;
}

class Sensors {
public:
    static const int c_nElectrodes = 8;

    Sensors();
    //void readEmgChannels(uint16_t* values);

    // std::unique_ptr<Myoband> myoband;
    // std::unique_ptr<XIMU> white_imu;
    // std::unique_ptr<XIMU> red_imu;
    // std::unique_ptr<XIMU> yellow_imu;
    // std::unique_ptr<NGIMU> ng_imu;
    // std::unique_ptr<NGIMU> red_ngimu;
    std::unique_ptr<NGIMU_WIFI> tibias_ngimu;
    std::unique_ptr<NGIMU_WIFI> foot_ngimu;
    std::unique_ptr<NGIMU_WIFI> platform_ngimu;
    // std::unique_ptr<BNO055> bnoImu;
    std::unique_ptr<Adafruit_ADS1115> adc0;
    std::unique_ptr<Adafruit_ADS1115> adc1;
    std::unique_ptr<Adafruit_ADS1115> adc2;
    std::unique_ptr<Adafruit_ADS1115> adc3;
    std::unique_ptr<OptiListener> optitrack;
    // std::unique_ptr<AT42QT1070> touchsensor;
    std::unique_ptr<LOADCELL> loadcell;
    std::unique_ptr<ATM102> encoder_atm;
    std::unique_ptr<INSOLE> insole_left;
    std::unique_ptr<INSOLE> insole_right;
    std::unique_ptr<treadmill_listener> treadmill;

};

class UserFeedback {
public:
    UserFeedback();

    std::unique_ptr<Buzzer> buzzer;
    //std::unique_ptr<LedStrip> leds;
    std::unique_ptr<Led> leds;
};

class Joints {
public:
    Joints();

    // Wrist pronation and flexion actuators are stored as shared pointers so that
    // 2-DoF wrist controller can access them and be declared as a member of Joints.
    // N.B. This makes it necessary to use separate calls to check_ptr
    // for unique_ptr arguments and shared_ptr arguments
    // std::shared_ptr<Actuator> wrist_pronation;
    // std::shared_ptr<Actuator> wrist_flexion;

    // std::unique_ptr<TwoDofWristController> twoDofWrist;
    //std::unique_ptr<KtechActuator> elbow_flexion_Ktech;
     // std::unique_ptr<KtechMG4005v2> elbow_flexion_KtechMG4005v2;
     //std::unique_ptr<KtechMG4010i36> elbow_flexion_KtechMG4010i36;
	 //std::unique_ptr<KtechMG8016Ei6> elbow_flexion_KtechMG8016Ei6;
    //std::unique_ptr<KtechMF6010> elbow_flexion_KtechMF6010;
    std::unique_ptr<KtechMF9010> elbow_flexion_KtechMF9010;

    //std::unique_ptr<MotorPlatform> motor_platform_maxon;
	//std::unique_ptr<PLATFORMACC> platform_acc;

    // std::unique_ptr<Actuator> elbow_flexion;
    // std::unique_ptr<ShoulderRotator> shoulder_medial_rotation;

    // std::unique_ptr<TouchBionicsHand> hand;
    // std::unique_ptr<QuantumHand> hand_quantum;
    // std::unique_ptr<TaskaHand> hand_taska;
    // std::unique_ptr<RSLHand> hand_rsl;
    
    //std::unique_ptr<MoteurTest> moteur_test;

    // std::unique_ptr<Worm::WormGearPan> wormGearPan;
    // std::unique_ptr<Worm::WormGearTilt> wormGearTilt;

    // std::unique_ptr<PLATFORM> platform_acc;
};

class Components {
public:
    Components();

    UserFeedback user_feedback;
    Sensors sensors;
    Joints joints;

    GPIO mosfet_gpio;
    GPIO shield076Epos;
    GPIO autoStart;
    GPIO runPostBoot;



    GPIO btn1;
    GPIO btn2;
    GPIO btn3;

    template <typename U, typename... Ts>
    inline static std::unique_ptr<U> make_component(std::string name, Ts... args)
    {
        return make_generic<U>("component", name, args...);
    }
};
}

#endif // SAM_H
