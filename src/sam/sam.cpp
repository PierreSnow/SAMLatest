#include "sam.h"

namespace SAM {

UserFeedback::UserFeedback()
{
    leds = std::make_unique<LedStrip>();
}

Sensors::Sensors()
{
    myoband = Components::make_component<Myoband>("myoband");
    if (myoband) {
        myoband->start();
    }

    white_imu = Components::make_component<XIMU>("white_imu", "/dev/ximu_white", XIMU::XIMU_LOGLEVEL_NONE, B115200);

    torsoNgimu = Components::make_component<NgimuWifi>("torsoNgimu", 8004);

    int cnt = 0;
    do {
        ng_imu = Components::make_component<NGIMU>("ng_imu", "/dev/ngimu"+std::to_string(cnt), B115200);
        if (ng_imu) {
            while(!ng_imu->is_serialnumber_available())
                ng_imu->send_command_serial_number();
            if (ng_imu->get_serialnumber() == "0035F6E2") {
                //red_ngimu = std::move(ng_imu);
                info() << "red_ngimu";
            }
        }
        ++cnt;
    } while (!ng_imu && cnt < 3);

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

    vive = Components::make_component<ViveListener>("vive");
    if (vive) {
        vive->begin(5005);
    }

    // Deprecated
    // red_imu = Components::make_component<XIMU>("red_imu", "/dev/ximu_red", XIMU::XIMU_LOGLEVEL_NONE, B115200);
    // yellow_imu = Components::make_component<XIMU>("yellow_imu", "/dev/ximu_yellow", XIMU::XIMU_LOGLEVEL_NONE, B115200);
    // Deprecated 09/22
    // touchsensor = Components::make_component<AT42QT1070>("touch", "/dev/i2c-1");
}

void Sensors::readEmgChannels(uint16_t* values)
{
    /* Channel allocation
       EMG1 = A0C2
       EMG2 = A0C3
       EMG3 = A2C2
       EMG4 = A2C0
       EMG5 = A3C2
       EMG6 = A3C0
       EMG7 = A1C2
       EMG8 = A1C0
       A0C0 handles the button cluster on the left side of the wrist assembly */

    // Configuration bits
    const uint16_t config_global = ADS1015_REG_CONFIG_CQUE_NONE |     // Disable comparator (default)
                                   ADS1015_REG_CONFIG_CLAT_NONLAT |   // Non-latching (default)
                                   ADS1015_REG_CONFIG_CPOL_ACTVLOW |  // Alert/Rdy active low (default)
                                   ADS1015_REG_CONFIG_CMODE_TRAD |    // Traditional comparator (default)
                                   ADS1015_REG_CONFIG_DR_3300SPS |    // 3300 samples per second (ie 860sps for ADS1115)
                                   ADS1015_REG_CONFIG_MODE_SINGLE |   // Single-shot mode (default)
                                   adc0->getGain() |                  // Set PGA/voltage range
                                   ADS1015_REG_CONFIG_OS_SINGLE;      // Set 'start single-conversion' bit

    const uint16_t config_c0 = config_global | ADS1015_REG_CONFIG_MUX_SINGLE_0; // Channel 0
    // const uint16_t config_c1 = config_global | ADS1015_REG_CONFIG_MUX_SINGLE_1; // Channel 1
    const uint16_t config_c2 = config_global | ADS1015_REG_CONFIG_MUX_SINGLE_2; // Channel 2
    const uint16_t config_c3 = config_global | ADS1015_REG_CONFIG_MUX_SINGLE_3; // Channel 3

    // FIRST SALVO
    // Write config register to ADC
    adc0->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);
    adc1->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);
    adc2->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);
    adc3->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c2);

    // Wait for conversion to complete
    while (!(adc0->readRegister(ADS1015_REG_POINTER_CONFIG) >> 15))
        ;

    // Read the conversion results
    values[0] = adc0->readRegister(ADS1015_REG_POINTER_CONVERT);
    values[2] = adc2->readRegister(ADS1015_REG_POINTER_CONVERT);
    values[4] = adc3->readRegister(ADS1015_REG_POINTER_CONVERT);
    values[6] = adc1->readRegister(ADS1015_REG_POINTER_CONVERT);

    // SECOND SALVO
    adc0->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c3);
    adc1->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c0);
    adc2->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c0);
    adc3->writeRegister(ADS1015_REG_POINTER_CONFIG, config_c0);

    while (!(adc0->readRegister(ADS1015_REG_POINTER_CONFIG) >> 15))
        ;

    values[1] = adc0->readRegister(ADS1015_REG_POINTER_CONVERT);
    values[3] = adc2->readRegister(ADS1015_REG_POINTER_CONVERT);
    values[5] = adc3->readRegister(ADS1015_REG_POINTER_CONVERT);
    values[7] = adc1->readRegister(ADS1015_REG_POINTER_CONVERT);

    // Apply upper threshold to raw values
    for (int i = 0; i < 8; i++) {
        if (values[i] > 60000) {
            values[i] = 0;
        }
    }
}

Joints::Joints()
{
    elbow_flexion = Components::make_component<CustomElbow>("elbow_v2");
    if (!elbow_flexion) {
        elbow_flexion = Components::make_component<HosmerElbow>("elbow_v1");
        if (!elbow_flexion) {
            elbow_flexion = Components::make_component<ElbowCybathlon>("elbow_cybathlon");
        }
    }

    shoulder_medial_rotation = Components::make_component<ShoulderRotator>("shoulder_medial_rotation");

    wrist_pronation = Components::make_component<WristRotator>("wrist_pronation_v2");
    if (!wrist_pronation) {
        wrist_pronation = Components::make_component<PronoSupination>("wrist_pronation_v1");
        if (!wrist_pronation) {
            wrist_pronation = Components::make_component<WristCybathlon>("wrist_pronation_cybathlon");
        }
    }

    wrist_flexion = Components::make_component<WristFlexor>("wrist_flexor");
    if (!wrist_flexion) {
        std::shared_ptr<TwoDofWrist::Flexor> flex = Components::make_component<TwoDofWrist::Flexor>("wrist_flex_2dof");
        if (flex) {
            std::shared_ptr<TwoDofWrist::Pronosup> pronat = Components::make_component<TwoDofWrist::Pronosup>("wrist_pronat_2dof");
            twoDofWrist = Components::make_component<TwoDofWristController>("wrist_2dof", pronat, flex);
            wrist_pronation = pronat;
            wrist_flexion = flex;
        }
    }

    hand = Components::make_component<TouchBionicsHand>("touchbionics_hand");
    if (!hand) {
        handDac = std::make_shared<MCP4728>("/dev/i2c-1", 0x61);
        hand_taska = Components::make_component<TaskaHand>("taska_hand", handDac);
        if (hand_taska) {
            hand_taska->connect(TaskaHand::c_TaskaRight);
            if (!hand_taska->isConnected()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(200));
                hand_taska->connect(TaskaHand::c_TaskaLeft);
            }
        } else {
            hand_rsl = Components::make_component<RSLHand>("rsl_hand", handDac);
            // hand_quantum = Components::make_component<QuantumHand>("quantum_hand", handDac);
        }
    }

    // Motors for drill prototype
    wormGearPan = Components::make_component<Worm::WormGearPan>("WormGearPan");
    wormGearTilt = Components::make_component<Worm::WormGearTilt>("WormGearTilt");

    // LKTech motors
    if (!elbow_flexion && !wormGearPan) {
        lkTechElbow = Components::make_component<MG4010Elbow>("Elbow");
        bowden = Components::make_component<MG4010Test>("Test");
        /*if (!lkTechElbow) {
            bowden = Components::make_component<MG4005Bowden>("MG4005Bowden");
        }*/
    }
    servo = Components::make_component<Servo::ServoGpio>("servo", 18, 20.);

    // moteur_test = Components::make_component<MoteurTest>("moteur_test");
}

Components::Components()
    : shield076Epos(17, GPIO::DIR_INPUT, GPIO::PULL_UP)  // DIP 1
    , noAutostart(27, GPIO::DIR_INPUT, GPIO::PULL_UP)    // DIP 2
{
    if (shield076Epos) {  // DIP 1 OFF means shield v0.76 (designed for EPOS) is used (or no shield)
        mosfet_gpio = GPIO(18, GPIO::DIR_OUTPUT, GPIO::PULL_DOWN);
        hasNoEncoderFDS = GPIO(23, GPIO::DIR_INPUT, GPIO::PULL_UP);  // DIP 4
        btn1 = GPIO(5, GPIO::DIR_INPUT, GPIO::PULL_UP);
        btn2 = GPIO(6, GPIO::DIR_INPUT, GPIO::PULL_UP);
        btn3 = GPIO(13, GPIO::DIR_INPUT, GPIO::PULL_UP);

        user_feedback.buzzer = std::make_unique<Buzzer>(26);
        user_feedback.leds->setEpos(true);

        if (joints.twoDofWrist) {  // If prototype v3.9 is detected (based on wrist actuators)
            // RPi is upside down on this prototype, so set BNO axes at appropriate orientation
            sensors.bnoImu->setAxesTransform(0x24, 0x00);
        }
    } else {
        mosfet_gpio = GPIO(23, GPIO::DIR_OUTPUT, GPIO::PULL_DOWN);
        hasNoEncoderFDS = GPIO(24, GPIO::DIR_INPUT, GPIO::PULL_UP);  // DIP 4
        btn1 = GPIO(6, GPIO::DIR_INPUT, GPIO::PULL_UP);              // Right-most switch in the wrist assembly
        btn2 = GPIO(19, GPIO::DIR_INPUT, GPIO::PULL_UP);             // Central switch in the wrist assembly
        btn3 = GPIO(26, GPIO::DIR_INPUT, GPIO::PULL_UP);

        user_feedback.buzzer = std::make_unique<Buzzer>(21);
    }

    user_feedback.buzzer->set_prio(90);
    user_feedback.buzzer->set_preferred_cpu(2);
    user_feedback.leds->init();

    // Special tweaks for Fête de la Science prototypes
    if (joints.wrist_pronation && joints.wrist_pronation->address() == 0x80) {
        // On prototype with potentiometers, prevent buttons from staying
        // lit up after SAM start-up
        if (hasNoEncoderFDS) {
            GPIO lightGreenBtn(7, GPIO::DIR_OUTPUT, GPIO::PULL_DOWN),
                 lightRedBtn(16, GPIO::DIR_OUTPUT, GPIO::PULL_DOWN);
            lightGreenBtn = false;
            lightRedBtn = false;
            // Local variable should be deleted when it goes out of scope,
            // so it should not obstruct the creation of another GPIO object
            // associated with the same pin
        } else {
            // 02/09/25 Quick fix after DAC1 was replaced with DAC0 on this prototype's shield
            joints.handDac->changeAddress(0);
            std::cout << "DAC - Changed address to access DAC0" << std::endl;
        }
    }
}
}
