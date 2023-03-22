#ifndef TRAININGBOX_H
#define TRAININGBOX_H

#include "sam/sam.h"
#include "cybathlon.h"
#include "utils/interfaces/mqtt_user.h"
#include "utils/threaded_loop.h"
#include <fstream>
#include <random>

class TrainingBox : public ThreadedLoop, public MqttUser {
public:
    TrainingBox(std::shared_ptr<SAM::Components> robot);
    ~TrainingBox() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

private:
    static const int c_contractMinDuration = 80 / 40;
    static inline const std::array<std::string, Cybathlon::c_nElectrodes> s_instructionAudioFiles =
        { "fermer_main",
          "ouvrir_main",
          "poignet_droite",
          "poignet_gauche",
          "etendre_coude",
          "plier_coude" };
    static inline const std::array<LedStrip::color, 4> c_gripColors =
        { LedStrip::yellow,
          LedStrip::green,
          LedStrip::blue,
          LedStrip::red };

    void readAllADC();
    void handStateMachine(uint16_t emgBiceps, uint16_t emgTriceps);
    void promptRandomElectrode();
    void promptRandomSequence();
    int detectContractedSite();

    clock::time_point startTime_;

    std::shared_ptr<SAM::Components> robot_;
    std::vector<LedStrip::color> ledColors_;

    uint16_t emgValues_[Cybathlon::c_nElectrodes];

    int currStateDuration_;
    // For hand state machine mode
    int globalCurrentGrip_;
    // For prompt modes
    std::mt19937 randNumGen_;
    std::uniform_int_distribution<uint32_t> getRandTarget_;
    bool needNewPrompt_;
    std::vector<int> targetSequence_;

    std::ofstream file_;

    bool start_ = true;
};

#endif // TRAININGBOX_H
