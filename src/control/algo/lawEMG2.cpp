#include "lawEMG2.h"

#include <algorithm>
#include <cstdio>

LawEMG2::LawEMG2()
{
}

void LawEMG2::resetState()
{
    emgHistory_ = {{{0, 0, 0, 0}, {0, 0, 0, 0}}};
    doubleState_ = DoubleBicepsState::IDLE;
    stateTimerSec_ = 0.0;
    boostPendingTimerSec_ = 0.0;
    boostActiveTimerSec_ = 0.0;
}

void LawEMG2::process(uint16_t bicepsRaw, uint16_t tricepsRaw, double dt, Output &out)
{
    out = Output{};

    if (dt < 0.0) {
        dt = 0.0;
    }

    const uint16_t bicepsFiltered = applyFirAndUpdateHistory(0, bicepsRaw);
    const uint16_t tricepsFiltered = applyFirAndUpdateHistory(1, tricepsRaw);

    const bool boostActive = (boostActiveTimerSec_ > 0.0);
    const bool useFilteredForCommands = params_.filterOutsideBoost && !boostActive;

    const uint16_t bicepsForCmd = useFilteredForCommands ? bicepsFiltered : bicepsRaw;
    const uint16_t tricepsForCmd = useFilteredForCommands ? tricepsFiltered : tricepsRaw;
    const uint16_t bicepsForDetection = params_.detectDoubleOnFilteredSignal ? bicepsFiltered : bicepsRaw;

    const bool doubleDetected = detectDoubleBiceps(bicepsForDetection, dt);
    if (doubleDetected && boostPendingTimerSec_ <= 0.0 && boostActiveTimerSec_ <= 0.0) {
        std::printf("EMG2: double biceps detected (value=%u). Boost starts in %.2fs\n", bicepsForDetection, params_.boostActivationDelaySec);
        boostPendingTimerSec_ = std::max(0.0, params_.boostActivationDelaySec);
        out.triggerBoostPendingBeep = true;
    }

    if (boostPendingTimerSec_ > 0.0) {
        boostPendingTimerSec_ = std::max(0.0, boostPendingTimerSec_ - dt);
        if (boostPendingTimerSec_ <= 0.0) {
            boostActiveTimerSec_ = std::max(0.0, params_.boostDurationSec);
            out.triggerBoostStartBeep = true;
        }
    }

    if (boostActiveTimerSec_ > 0.0) {
        boostActiveTimerSec_ = std::max(0.0, boostActiveTimerSec_ - dt);
    }

    out.boostPending = (boostPendingTimerSec_ > 0.0);
    out.boostActive = (boostActiveTimerSec_ > 0.0);
    out.elbowForwardGain = out.boostActive ? params_.boostElbowForwardGain : params_.nominalElbowForwardGain;

    out.bicepsUsed = bicepsForCmd;
    out.tricepsUsed = tricepsForCmd;
    out.filteringApplied = useFilteredForCommands;

    const uint16_t openValue = params_.useBicepsForOpen ? bicepsForCmd : tricepsForCmd;
    const uint16_t closeValue = params_.useBicepsForOpen ? tricepsForCmd : bicepsForCmd;

    const bool openDetected = (openValue > params_.emgThresholdOpen) && (openValue > closeValue);
    const bool closeDetected = (closeValue > params_.emgThresholdClose) && (closeValue > openValue);

    if (out.boostActive) {
        if (openDetected) {
            out.handCommand = HandCommand::OPEN;
            out.handSpeed = params_.boostOpenSpeed;
        } else {
            out.handCommand = HandCommand::STOP;
            out.handSpeed = params_.normalOpenSpeed;
        }
        return;
    }

    if (openDetected) {
        out.handCommand = HandCommand::OPEN;
        out.handSpeed = params_.normalOpenSpeed;
    } else if (closeDetected) {
        out.handCommand = HandCommand::CLOSE;
        out.handSpeed = params_.normalCloseSpeed;
    } else {
        out.handCommand = HandCommand::STOP;
        out.handSpeed = params_.normalOpenSpeed;
    }
}

uint16_t LawEMG2::applyFirAndUpdateHistory(int channel, uint16_t sample)
{
    auto &hist = emgHistory_[channel];
    for (int i = 3; i > 0; --i) {
        hist[i] = hist[i - 1];
    }
    hist[0] = sample;

    double filtered = 0.0;
    for (int i = 0; i < 4; ++i) {
        filtered += static_cast<double>(hist[i]) * params_.firCoefficients[i];
    }

    if (filtered < 0.0) {
        filtered = 0.0;
    }
    if (filtered > 65535.0) {
        filtered = 65535.0;
    }
    return static_cast<uint16_t>(filtered);
}

bool LawEMG2::detectDoubleBiceps(uint16_t bicepsForDetection, double dt)
{
    if (boostPendingTimerSec_ > 0.0 || boostActiveTimerSec_ > 0.0) {
        return false;
    }

    const bool high = (bicepsForDetection >= params_.doubleBicepsHighThreshold);
    const bool released = (bicepsForDetection < params_.doubleBicepsReleaseThreshold);

    switch (doubleState_) {
    case DoubleBicepsState::IDLE:
        if (high) {
            doubleState_ = DoubleBicepsState::FIRST_HIGH;
            stateTimerSec_ = 0.0;
        }
        break;

    case DoubleBicepsState::FIRST_HIGH:
        if (!released) {
            stateTimerSec_ += dt;
            if (stateTimerSec_ > params_.contractMaxSec) {
                doubleState_ = DoubleBicepsState::IDLE;
                stateTimerSec_ = 0.0;
            }
        } else {
            if (stateTimerSec_ >= params_.contractMinSec) {
                doubleState_ = DoubleBicepsState::FIRST_RELEASE;
                stateTimerSec_ = 0.0;
            } else {
                doubleState_ = DoubleBicepsState::IDLE;
                stateTimerSec_ = 0.0;
            }
        }
        break;

    case DoubleBicepsState::FIRST_RELEASE:
        if (!high) {
            stateTimerSec_ += dt;
            if (stateTimerSec_ > params_.releaseMaxSec) {
                doubleState_ = DoubleBicepsState::IDLE;
                stateTimerSec_ = 0.0;
            }
        } else {
            if (stateTimerSec_ >= params_.releaseMinSec) {
                doubleState_ = DoubleBicepsState::SECOND_HIGH;
                stateTimerSec_ = 0.0;
            } else {
                doubleState_ = DoubleBicepsState::IDLE;
                stateTimerSec_ = 0.0;
            }
        }
        break;

    case DoubleBicepsState::SECOND_HIGH:
        if (!released) {
            stateTimerSec_ += dt;
            if (stateTimerSec_ > params_.contractMaxSec) {
                doubleState_ = DoubleBicepsState::IDLE;
                stateTimerSec_ = 0.0;
            }
        } else {
            if (stateTimerSec_ >= params_.contractMinSec) {
                doubleState_ = DoubleBicepsState::COOLDOWN;
                stateTimerSec_ = 0.0;
                return true;
            }
            doubleState_ = DoubleBicepsState::IDLE;
            stateTimerSec_ = 0.0;
        }
        break;

    case DoubleBicepsState::COOLDOWN:
        stateTimerSec_ += dt;
        if (stateTimerSec_ >= params_.boostRetriggerCooldownSec) {
            doubleState_ = DoubleBicepsState::IDLE;
            stateTimerSec_ = 0.0;
        }
        break;

    default:
        doubleState_ = DoubleBicepsState::IDLE;
        stateTimerSec_ = 0.0;
        break;
    }

    return false;
}