#ifndef LAWEMG2_H
#define LAWEMG2_H

#include <array>
#include <cstdint>

class LawEMG2 {
public:
    enum class HandCommand {
        STOP,
        OPEN,
        CLOSE,
    };

    // Keep all test-relevant constants in one place for fast iteration.
    struct Parameters {
        // Channel mapping
        // false: OPEN=triceps, CLOSE=biceps (current CEAC_2Dof behavior)
        // true:  OPEN=biceps,  CLOSE=triceps
        bool useBicepsForOpen = false;

        // Gesture thresholds (ADC counts)
        uint16_t emgThresholdOpen = 3000;
        uint16_t emgThresholdClose = 3000;

        // Double-biceps trigger thresholds (ADC counts)
        uint16_t doubleBicepsHighThreshold = 3600;
        uint16_t doubleBicepsReleaseThreshold = 1500;
        bool detectDoubleOnFilteredSignal = false;

        // Double-contraction timing windows [s]
        double contractMinSec = 0.06;
        double contractMaxSec = 0.45;
        double releaseMinSec = 0.04;
        double releaseMaxSec = 0.50;

        // Boost timing [s]
        double boostActivationDelaySec = 2.0;
        double boostDurationSec = 10.0;
        double boostRetriggerCooldownSec = 2.0;

        // Hand command speeds
        int normalOpenSpeed = 9;
        int normalCloseSpeed = 9;
        int boostOpenSpeed = 9;

        // Elbow forward-bend gain
        double nominalElbowForwardGain = 8.0;
        double boostElbowForwardGain = 12.0;

        // 4-tap FIR filtering (legacy coefficients)
        bool filterOutsideBoost = true;
        std::array<double, 4> firCoefficients = {0.1881, 0.3428, 0.3428, 0.1881};
    };

    struct Output {
        HandCommand handCommand = HandCommand::STOP;
        int handSpeed = 4;
        double elbowForwardGain = 8.0;

        bool boostPending = false;
        bool boostActive = false;

        // One-shot events for user feedback
        bool triggerBoostPendingBeep = false;
        bool triggerBoostStartBeep = false;

        // Debug/telemetry values
        uint16_t bicepsUsed = 0;
        uint16_t tricepsUsed = 0;
        bool filteringApplied = true;
    };

    LawEMG2();

    void process(uint16_t bicepsRaw, uint16_t tricepsRaw, double dt, Output &out);

    const Parameters &parameters() const { return params_; }
    Parameters &parametersMutable() { return params_; }
    void setParameters(const Parameters &params) { params_ = params; }
    void resetState();

private:
    enum class DoubleBicepsState {
        IDLE,
        FIRST_HIGH,
        FIRST_RELEASE,
        SECOND_HIGH,
        COOLDOWN,
    };

    uint16_t applyFirAndUpdateHistory(int channel, uint16_t sample);
    bool detectDoubleBiceps(uint16_t bicepsForDetection, double dt);

    Parameters params_;

    std::array<std::array<uint16_t, 4>, 2> emgHistory_ = {{{0, 0, 0, 0}, {0, 0, 0, 0}}};

    DoubleBicepsState doubleState_ = DoubleBicepsState::IDLE;
    double stateTimerSec_ = 0.0;
    double boostPendingTimerSec_ = 0.0;
    double boostActiveTimerSec_ = 0.0;
};

#endif