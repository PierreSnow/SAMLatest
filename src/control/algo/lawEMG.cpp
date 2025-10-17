#include "lawEMG.h"
#include <cmath>
#include <numeric>


LawEMG::LawEMG()
{
}

LawEMG::~LawEMG()
{
}

// for now:
// filter in cybathlon loop, not here
// no hand processing/action (this stays in cybathlon class)
// 
void LawEMG::ComputeStatesCyb(uint16_t emgValues[8], WristMode &wrist_mode_new, ElbowMode &elbow_mode_new, bool &global_switch_new, LedStrip::color &led_color_new)
{
    // basic idea:
    // switch on/off every single joint (elbow/wrist) via double-cocontraction (state machine always on)
    // STOP in this state machine means emg control
    // hand always controlled by emg
    // feedback? using sounds: double cocontr -> double buzz

    static ElbowMode elbow_mode = ElbowMode::CEAC;
    static WristMode wrist_mode = WristMode::CEAC;
    static LedStrip::color led_color = LedStrip::none;

    static CocontrStateMachine elbowState;
    static CocontrStateMachine wristState;

    static Control_signal prev_wrist_signal_ = control_signal_idle;

    // below: normalize Cyb EMG values to 50 for one electrode / 100 for cocontr
    // one value equals one electrode input
    const std::array<uint16_t, 8> c_emgTh = { 5000, 4000, 3000, 2500, 1700, 2500, 3000, 3000 };
    
    // determine what electrodes are processed
    int emg_sum_elbow  = emgGainElbow_ *(emgValues[2]/c_emgTh[2] + emgValues[4]/c_emgTh[4]); // 50*(emgValues[2]/c_emgTh[2] + emgValues[4]/c_emgTh[4]); // 50 * (value1 + value2) ~ 100 % each
    int emg_sum_wrist = emgGainWrist_ *(emgValues[3]/c_emgTh[3] + emgValues[5]/c_emgTh[5]); // 50*(emgValues[3]/c_emgTh[3] + emgValues[5]/c_emgTh[5]);
    //printf("emg_sum_elbow: %i   emg_sum_wrist: %i \n", emg_sum_elbow, emg_sum_wrist);

    LawEMG::Control_signal control_signal_received_elbow = ProcessCocontr(emg_sum_elbow, elbowState);
        //printf("print1: state.cocontr_state: %d\n", elbowState_.cocontr_state);
    auto control_signal_received_wrist = ProcessCocontr(emg_sum_wrist, wristState);
        //printf("print2: state.cocontr_state: %d\n", elbowState_.cocontr_state);
    // define mapping between control signals and wrist, elbow mode here.
    // if no new value is assigned, old value is kept -> always valid state submitted to return function
    switch (control_signal_received_elbow)
    {
    case control_signal_idle: // keep state, ggf. return to stationary state // is only stable if no direct transition from short to idle is possible
        if (elbow_mode == ElbowMode::STOP) break; // keep STOP if in STOP
        elbow_mode = ElbowMode::CEAC; // if needed, return to stationary state
        break;
    // temporary state changes
    case control_signal_hold: // get into temporary state
        elbow_mode = (elbow_mode==ElbowMode::STOP) ? ElbowMode::STOP : ElbowMode::CCC;
        break;
    case control_signal_short_hold: // get into temporary state
        //elbow_mode = (elbow_mode==ElbowMode::STOP) ? ElbowMode::STOP : ElbowMode::CECC;
        break;

    // from now: stationary state changes    
    case control_signal_short:
        break;
    case control_signal_short_short:
        //elbow_mode = (elbow_mode==ElbowMode::CEAC) ? ElbowMode::STOP : ElbowMode::CEAC;
        break;
    default:
        elbow_mode = ElbowMode::STOP;
        break;
    }

    // for toggle logic of CEAC_2Dof_Chris2.cpp, 
    // toggle logic: only send STOP once: if (wrist_mode == WristMode::STOP) wrist_mode = WristMode::CEAC; // if wrist is in STOP from previous cycle -> reset

    // define mapping between control signals and wrist, elbow mode here.
    // if no new value is assigned, old value is kept -> always valid state submitted to return function
    switch (control_signal_received_wrist)
    {
    case control_signal_idle: // keep state, ggf. return to stationary state // is only stable if no direct transition from short to idle is possible
        break;
    // temporary state changes
    case control_signal_hold: // get into temporary state
        break;
    case control_signal_short_hold: // get into temporary state
        break;

    // from now: stationary state changes    
    case control_signal_short: // wrist stab<->CEAC
        if (wrist_mode == WristMode::STOP) break; // keep STOP if in STOP
        wrist_mode = (wrist_mode==WristMode::CEAC) ? WristMode::STAB : WristMode::CEAC;
        break;
    case control_signal_short_short:
        // toggle logic of CEAC_2Dof_Chris2.cpp:
        // toggle logic: wrist_mode = WristMode::STOP;
        //wrist_mode = (wrist_mode==WristMode::STOP) ? WristMode::CEAC : WristMode::STOP;
        // maybe add: "wrist_mode_prev to store former wrist mode for direct return from STOP to STAB OR CEAC"
        break;
    default:
        wrist_mode = WristMode::STOP;
        break;
    }

    // one-shot: true only when we see a rising edge into short_short
    global_switch_new = (control_signal_received_wrist == control_signal_short_short
                         && prev_wrist_signal_ != control_signal_short_short);
    
    // update previous-signal for next call
    prev_wrist_signal_ = control_signal_received_wrist;
    
    //global_switch_new = (control_signal_received_wrist == control_signal_short_short);


    //printf("Wrist Mode: %d     Elbow Mode: %d\n",
    //   static_cast<int>(wrist_mode),
    //   static_cast<int>(elbow_mode));

    wrist_mode_new = wrist_mode;
    elbow_mode_new = elbow_mode;
    led_color_new = led_color;

    // lightshow
    // difficult, as light is already set for different grasping modes
    // anyway, we set light an this can then still be neglected or translated into sound signals
    if (elbow_mode == ElbowMode::STOP || wrist_mode == WristMode::STOP)
    {
        led_color = LedStrip::none;
    }
    else if (elbow_mode==ElbowMode::CCC)
    {
        led_color = LedStrip::purple;
    }
    else if (elbow_mode==ElbowMode::CECC)
    {
        led_color = LedStrip::yellow;
    }
    else if (wrist_mode==WristMode::CEAC)
    {
        led_color = LedStrip::green;
    }
    else if (wrist_mode==WristMode::STAB)
    {
        led_color = LedStrip::blue;
    }
}

void LawEMG::ComputeStates(std::vector<int32_t> emgs_values, HandAction &hand_action_new, WristMode &wrist_mode_new, ElbowMode &elbow_mode_new, LedStrip::color &led_color_new)
{
    static HandAction hand_action = HandAction::STOP;
    static ElbowMode elbow_mode = ElbowMode::CEAC;
    static WristMode wrist_mode = WristMode::CEAC;
    static LedStrip::color led_color = LedStrip::none;

    static CocontrStateMachine state; // create variable for the state machine that is used in this loop

    // filter all (8) emg values
    emgs_values = FilterEmg(emgs_values);

    // apply masks open, close, calculate sums + overall sum
    int emg_handopen  = std::inner_product(MaskOpen_.begin(), MaskOpen_.end(), emgs_values.begin(), 0);
    int emg_handclose = std::inner_product(MaskClose_.begin(), MaskClose_.end(), emgs_values.begin(), 0);
    int emg_sum = emg_handopen + emg_handclose;

    // figure out if open/close/cocontr
    // here, the hierarchy of hand vs. cocontr is defined (what has priority)
    hand_action = ProcessHandAction(emg_handopen, emg_handclose);

    // set wrist_mode, elbow_mode, hand_action according to cocontr state
    // This is where control state is assigned to input signal state
    Control_signal control_signal_received = ProcessCocontr(emg_sum, state);
    
    // define mapping between control signals and wrist, elbow mode here.
    // if no new value is assigned, old value is kept -> always valid state submitted to return function
    switch (control_signal_received)
    {
    case control_signal_idle: // keep state, ggf. return to stationary state // is only stable if no direct transition from short to idle is possible
        elbow_mode = ElbowMode::CEAC; // if needed, return to stationary state;
        led_color = (wrist_mode==WristMode::CEAC) ? LedStrip::green : LedStrip::blue;
        break;
    // temporary state changes
    case control_signal_hold: // get into temporary state
        elbow_mode = ElbowMode::CCC;
        led_color = LedStrip::purple;
        break;
    case control_signal_short_hold: // get into temporary state
        elbow_mode = ElbowMode::CECC;
        led_color = LedStrip::yellow;
        break;

    // from now: stationary state changes    
    case control_signal_short: // switch stationary state
        wrist_mode = (wrist_mode==WristMode::CEAC) ? WristMode::STAB : WristMode::CEAC; // switch wrist: stab <-> CEAC 
        led_color = LedStrip::red; // a bit useless here, but flashing red for longer or only during contraction is a bit more complicated to implement.
        break;
    case control_signal_short_short:
        // no update
        break;
    default:
        elbow_mode = ElbowMode::CEAC;
        wrist_mode = WristMode::CEAC;
        hand_action = HandAction::STOP;
        led_color = LedStrip::none;
        break;
    }

    hand_action_new = hand_action;
    wrist_mode_new = wrist_mode;
    elbow_mode_new = elbow_mode;
    led_color_new = led_color;
}

std::vector<int32_t> LawEMG::FilterEmg(std::vector<int32_t> emgs_values)
{
     // Parameters for EMG acquisition
    static const int c_nElectrodes = 8;
    static const bool c_applyEmgFilter = true;
    static const int c_filterOrder = 6; //* (0.02/samplingPeriod_) change declaration //3 for 0.02 sampling period;
    static const std::array<double, c_filterOrder + 1>
    c_filterCoef = { 0.1, 0.1, 0.2, 0.2, 0.2, 0.1, 0.1}; //{ 0.1881, 0.3428, 0.3428, 0.1881 }; // when declared in .h: static inline const std::array<double, c_filterOrder + 1> ...

    static uint16_t tmpEmg[c_nElectrodes][c_filterOrder + 1] = { {0} };
    static double tmpEmgFilt[c_nElectrodes] = {0.};
    static uint16_t emgFilt[c_nElectrodes] = {0};


    for (int i = 0; i < c_nElectrodes; i++) {
        for (int j = c_filterOrder; j > 0; j--) {
            tmpEmg[i][j] = tmpEmg[i][j - 1];
        }
        tmpEmg[i][0] = emgs_values[i];
        tmpEmgFilt[i] = 0.;
    }
    for (int i = 0; i < c_nElectrodes; i++) {
        for (int j = 0; j < c_filterOrder + 1; j++) {
            tmpEmgFilt[i] = tmpEmgFilt[i] + static_cast<double>(tmpEmg[i][j]) * c_filterCoef[j];
        }
        emgFilt[i] = static_cast<uint16_t>(tmpEmgFilt[i]);
    }
    if (c_applyEmgFilter) {
        for (int i = 0; i < c_nElectrodes; i++) {
            emgs_values[i] = emgFilt[i];
        }
    }
    
    return emgs_values;
}

HandAction LawEMG::ProcessHandAction(int currentEmgOpen, int currentEmgClose) // sets hand_action_ according to emg_handopen, emg_handclose, emg_sum
{   
    // N.B.: All durations are given in number of timesteps (ms divided by loop period)
    // base system is .02 samplingPeriod
    const int handOpenMinDuration = 15 * (0.02/samplingPeriod_); // as accidental opening could cause objects to drop etc.
    const int handCloseMinDuration =  10 * (0.02/samplingPeriod_);
    static int handOpenDuration = 0;
    static int handCloseDuration = 0; 

    HandAction handAction = HandAction::STOP; // init of variable

    if ((currentEmgOpen + currentEmgClose) < emgThreshCocontrShort_)
    {
        if (currentEmgOpen > emgThreshOpen_ && currentEmgOpen > 2*currentEmgClose)
        {
            handOpenDuration++;
            // Prevent simultaneous hand gestures
            handCloseDuration = std::max(0, handCloseDuration - 1);
            
            // Execute hand open if threshold reached
            if (handOpenDuration >= handOpenMinDuration) {
                printf("Gesture <Out> detected. Open rsl steeper hand.\n");
                handAction = HandAction::OPEN;
                handOpenDuration = 0; // maybe do not reset or reset to emg_handopen_threshold_/2 etc
            }
        } else {
            // Decay hand open counter more gradually
            handOpenDuration -= 0.5;
        }

        if (currentEmgClose > emgThreshClose_ && currentEmgClose > 2*currentEmgOpen)
        {
            handCloseDuration++;
            // Prevent simultaneous hand gestures
            handOpenDuration = std::max(0, handOpenDuration - 1);
            // Execute hand close if threshold reached
            if (handCloseDuration >= handCloseMinDuration) {
                printf("Gesture <In> detected. Close rsl steeper hand.\n");
                handAction = HandAction::CLOSE;
                handCloseDuration = 0; // maybe do not reset or reset to emg_handopen_threshold_/2 etc
            }
        } else {
            // Decay hand close counter more gradually
            handCloseDuration -= 0.5;
        }

    }
    
    else // reduce counter when in cocontraction mode
    {
        handCloseDuration = std::max(0, handCloseDuration - 1);
        handOpenDuration = std::max(0, handOpenDuration - 1);
        // return: handAction = HandAction::STOP; // only activate this when intermediate hand positions are needed
    }

    return handAction;
}

// similar to the state machine in cybathlon.cpp
LawEMG::Control_signal LawEMG::ProcessCocontr(int currentEmg, CocontrStateMachine& state) // sets cocontr_state_ according to currentEmg
{    
    // N.B.: All durations are given in number of timesteps (ms divided by loop period)
    // Valid duration ranges for contraction and release phases
    // base system is .02 samplingPeriod
    const int contractMinDuration =  3 * (0.02/samplingPeriod_);
    const int contractMaxDuration =  20 * (0.02/samplingPeriod_);
    const int releaseMinDuration = 3 * (0.02/samplingPeriod_);
    const int releaseMaxDuration =  16 * (0.02/samplingPeriod_);

    //static int currStateDuration = 0;  // Duration of current state

    //enum Cocontr_state {cocontr_idle, cocontr_first_high, cocontr_low_again, cocontr_second_high, cocontr_again_low_again, cocontr_hold, cocontr_short_hold}; 
    //static Cocontr_state cocontr_state = cocontr_idle;

    //static Control_signal control_signal = control_signal_idle;

    // CONTRACTION STATE MACHINE
    // state machine logic (highest level) not state-based, but input-based

//printf("currentEmg: %i, emgThreshCocontrShort_: %i\n", currentEmg, emgThreshCocontrShort_);
//printf("state.cocontr_state: %d\n", state.cocontr_state);

    switch (state.cocontr_state)
    {

    case cocontr_idle:
        if (currentEmg < emgThreshCocontrShort_)
        {
            state.currStateDuration++; // stay idle
            state.control_signal = control_signal_idle;
            //printf("cocontr_idle -> stay idle");
        }
        else if (currentEmg >= emgThreshCocontrShort_)
        {
            state.cocontr_state = cocontr_first_high; // Start first contraction
            printf("state switch: cocontr_idle -> cocontr_first_high\n\n");
            state.currStateDuration = 0;
        }
        break;

    case cocontr_first_high:
        if (currentEmg < emgThreshCocontrShort_)
        {
            if (state.currStateDuration < contractMinDuration) // Contraction was too short
            {
                state.cocontr_state = cocontr_idle; // Go back to neutral state
                state.currStateDuration = 0;
                printf("state switch: cocontr_first_high -> cocontr_idle, contraction too short\n\n");
            }
            else if (state.currStateDuration >= contractMinDuration)
            {
                state.cocontr_state = cocontr_low_again; // Start first release
                state.currStateDuration = 0;
                printf("state switch: cocontr_first_high -> cocontr_low_again\n\n");
            }
        }
        else if (currentEmg >= emgThreshCocontrShort_)
        {
           //if (currStateDuration >= contractMinDuration/4)
            //{
            //    robot_->user_feedback.leds->set(LedStrip::red, 10* std::min(1,currStateDuration / contractMinDuration));
            //}
            if (state.currStateDuration > contractMaxDuration) // Contraction is too long for short signal
            {
                state.cocontr_state = cocontr_hold; // Go to "held contraction" state
                state.currStateDuration = 0;
                printf("state switch: cocontr_first_high -> cocontr_hold\n\n");
                printf("----\ncocontr_hold detected\n\n");
                state.control_signal = control_signal_hold;
            }
            else if (state.currStateDuration <= contractMaxDuration)
            {
                state.currStateDuration++;
            }
        }
        break;

    case cocontr_hold:
        if (currentEmg < emgThreshCocontrHold_)
        {
            // Go back to neutral state, reset all necessary parameters
            state.cocontr_state = cocontr_idle;
            state.currStateDuration = 0;
            printf("state switch: cocontr_hold -> cocontr_idle\n\n");
            printf("----\ndetected: cocontr_hold released\n\n");
        }
        else if (currentEmg >= emgThreshCocontrHold_)
        {
            printf("no state switch, keep holding tight\n\n");
            state.currStateDuration++;
        }
        break;

    case cocontr_low_again:
        if (currentEmg < emgThreshCocontrShort_)
        {
            if (state.currStateDuration > releaseMaxDuration)
            {                                  // Release is long enough not to expect short-short
                state.cocontr_state = cocontr_idle; // Go back to neutral state
                state.currStateDuration = 0;
                printf("state switch: cocontr_low_again -> cocontr_idle\n\n");
                printf("----\ndetected: cocontr short\n\n"); 
                state.control_signal = control_signal_short;
            }
            else if (state.currStateDuration <= releaseMaxDuration)
            {
                state.currStateDuration++;
            }
        }
        else if (currentEmg >= emgThreshCocontrShort_)
        {
            if (state.currStateDuration > releaseMinDuration)
            {
                state.cocontr_state = cocontr_second_high; // We have spent enough time in the low to let us be lifted up by a high EMG signal.
                printf("state switch: cocontr_low_again -> cocontr_second_high\n\n");
                state.currStateDuration = 0;
            }
            else // confusion, noisy signal
            {
                state.cocontr_state = cocontr_idle; // maybe go back to first_high?!
                state.currStateDuration = 0;
            }
        }
        break;

    case cocontr_second_high:
        if (currentEmg < emgThreshCocontrShort_)
        {
            if (state.currStateDuration < contractMinDuration) // Contraction was too shortconfusion, noisy signal?! ie duration of second_high
            {
                state.cocontr_state = cocontr_idle;           // Go back to neutral state?! Maybe go back to low_again?
                printf("state switch: cocontr_second_high -> cocontr_idle\n\n");
                state.currStateDuration = 0;
            }
            else if (state.currStateDuration >= contractMinDuration) 
            {
                state.cocontr_state = cocontr_again_low_again;
                state.currStateDuration = 0; // Start second release
                printf("state switch: cocontr_second_high -> cocontr_again_low_again\n\n");
                printf("----\ndetected: cocontr short-short\n\n");
                state.control_signal = control_signal_short_short;
            }
        }
        else if (currentEmg >= emgThreshCocontrShort_)
        {
            if (state.currStateDuration > contractMaxDuration) // second contraction is too long for short-short
            {
                state.cocontr_state = cocontr_short_hold;
                state.currStateDuration = 0;
                printf("state switch: cocontr_second_high -> cocontr_short_hold\n\n");
                printf("----\ndetected: cocontr_short_hold\n\n");
                state.control_signal = control_signal_short_hold;
            }
            else if (state.currStateDuration <= contractMaxDuration)
            {
                state.currStateDuration++;
            }
        }
        break;

    case cocontr_short_hold:
        if (currentEmg < emgThreshCocontrHold_) // cocontr short-hold isch over
        {
            state.cocontr_state = cocontr_idle; // Go back to neutral state
            state.currStateDuration = 0;
            printf("state switch: cocontr_short_hold -> cocontr_idle\n\n");
            printf("----\ndetected: cocontr_short_hold released\n\n");
        }
        else if (currentEmg >= emgThreshCocontrHold_)
        {
            printf("no state switch, keep holding tight\n\n");
            state.currStateDuration++; // Increase current contraction duration
        }
        break;

        // eradicate this case? -> directly return to idle? // better keep to wait after signal
    case cocontr_again_low_again:
        if (currentEmg < emgThreshCocontrShort_)
        {
            if (state.currStateDuration > releaseMinDuration)
            {
                state.cocontr_state = cocontr_idle;
                state.currStateDuration = 0;
            }
            else
            {
                state.currStateDuration++;
            }
        }
        else if (currentEmg >= emgThreshCocontrShort_) // stay where we are to avoid triggering another single short contraction
        {
            if (state.currStateDuration > releaseMinDuration) // maybe go back to second_high?! // could be relevant in case of triple contraction
            {
                state.currStateDuration++;
            }
            else if (state.currStateDuration <= releaseMinDuration)
            state.cocontr_state = cocontr_idle; 
            state.currStateDuration = 0;
        }
        break;

    default:
        printf("cocontr_default");
        state.cocontr_state = cocontr_idle;
        state.currStateDuration = 0;
        state.control_signal = control_signal_idle;
        break;
    }

    return state.control_signal;
}
