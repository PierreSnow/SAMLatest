#include "demoFds2.h"
#include "cybathlon.h"
#include "utils/check_ptr.h"
#include <list>
#include <numeric>

DemoFDS2::DemoFDS2(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Demo FDS2", c_period / 1000.)
    , robot_(robot)
{
    // This variant of DemoFDS is only available on FdS prototype with encoder and 12V rotator
    // GPIO state LOW = jumper switch ON = wrist encoder
    if (!(check_ptr(robot_->joints.hand_taska) &&
          check_ptr(robot_->joints.wrist_pronation) &&
          robot_->joints.wrist_pronation->address() == 0x80 &&
          !robot_->hasNoEncoderFDS)) {
        throw std::runtime_error("Demo Fds2 is missing components");
    }

    _menu->set_code("demofds2");
    _menu->set_description("Demo 2 Fête de la Science");
    _menu->add_item(robot_->joints.hand_taska->menu());
    _menu->add_item("handvel", "Set hand speed", [this](std::string arg) { if (arg.length() != 1) arg = "6"; handSpeed_ = std::stoi(arg); });
}

DemoFDS2::~DemoFDS2()
{
    stop_and_join();
}

bool DemoFDS2::setup()
{
    changeGripPattern(c_gripSeq[0]);

    startTime_ = clock::now();
    robot_->user_feedback.buzzer->makeNoise(Buzzer::SHORT_BUZZ);

    return true;
}

void DemoFDS2::cleanup()
{
    // Stop hand
    robot_->joints.hand_taska->makeContraction(TaskaHand::STOP);
    robot_->user_feedback.leds->setBracelet(LedStrip::white);
}

void DemoFDS2::loop(double dt, clock::time_point time)
{
    // Read pin states (LOW pin state means button is pressed)
    bool b_rightBtnPressed = !robot_->btn1, b_leftBtnPressed = !robot_->btn2;

    // N.B.: All durations are given in number of timesteps (ms divided by loop period)
    // Valid duration ranges for contraction and release phases
    const int contractMinDuration = 80 / c_period,
              contractMaxDuration = 200 / c_period,
              releaseMinDuration = 80 / c_period,
              releaseMaxDuration = 200 / c_period;

    // Current state in contraction detection machine
    static Cybathlon::HandMachineState currState = Cybathlon::NEUTRAL;
    static int currStateDuration = 0;

    // ## BICEPS CONTRACTING
    if (b_rightBtnPressed && !b_leftBtnPressed) {
        switch (currState) {
        case Cybathlon::NEUTRAL:
            // Start first contraction
            currState = Cybathlon::Cybathlon::BIC_FIRST_CONTRACT;
            currStateDuration = 1;
            break;
        // Contraction ongoing (first, second or third)
        case Cybathlon::BIC_FIRST_CONTRACT:
        case Cybathlon::BIC_SECOND_CONTRACT:
            if (currStateDuration > contractMaxDuration) {  // Contraction is too long
                currState = Cybathlon::BIC_HELD_CONTRACT;
            } else {
                currStateDuration++;  // Increase current contraction duration
            }
            break;
        // Release just stopped (first or second)
        case Cybathlon::BIC_FIRST_RELEASE:
            if (currStateDuration < releaseMinDuration) {  // Release was too short
                currState = Cybathlon::NEUTRAL;
                currStateDuration = 0;
            } else {
                currStateDuration = 1;  // Start next contraction
                currState = Cybathlon::BIC_SECOND_CONTRACT;
            }
            break;
        // Held contraction
        case Cybathlon::BIC_HELD_CONTRACT:
            robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 2, handSpeed_);
            handState_ = SAM::Joints::PRONAT_EXTEND_CLOSE;
            break;
        default:
            currState = Cybathlon::NEUTRAL;
            currStateDuration = 0;
            break;
        }
    // ## TRICEPS CONTRACTING
    } else if (b_leftBtnPressed && !b_rightBtnPressed) {
        switch (currState) {
        case Cybathlon::NEUTRAL:
            currState = Cybathlon::TRIC_FIRST_CONTRACT;
            currStateDuration = 1;
            break;
        case Cybathlon::TRIC_FIRST_CONTRACT:
        case Cybathlon::TRIC_SECOND_CONTRACT:
            if (currStateDuration > contractMaxDuration) {
                currState = Cybathlon::TRIC_HELD_CONTRACT;
            } else {
                currStateDuration++;
            }
            break;
        case Cybathlon::TRIC_FIRST_RELEASE:
            if (currStateDuration < releaseMinDuration) {
                currState = Cybathlon::NEUTRAL;
                currStateDuration = 0;
            } else {
                currStateDuration = 1;
                currState = Cybathlon::TRIC_SECOND_CONTRACT;
            }
            break;
        // Held contraction
        case Cybathlon::TRIC_HELD_CONTRACT:
            robot_->joints.hand_taska->makeContraction(TaskaHand::CONTRACTION, 1, handSpeed_);
            handState_ = SAM::Joints::SUPIN_FLEX_OPEN;
            break;
        default:
            currState = Cybathlon::NEUTRAL;
            currStateDuration = 0;
            break;
        }
    // ## NO CONTRACTION
    } else if (!b_leftBtnPressed && !b_rightBtnPressed) {
        switch (currState) {
        // Held contraction just stopped
        case Cybathlon::BIC_HELD_CONTRACT:
        case Cybathlon::TRIC_HELD_CONTRACT:
            currState = Cybathlon::NEUTRAL;  // Go back to neutral state
            currStateDuration = 0;
            if (handState_ != SAM::Joints::STOP) {
                robot_->joints.hand_taska->makeContraction(TaskaHand::STOP);
                handState_ = SAM::Joints::STOP;
            }
            break;
        // Contraction just stopped (first or second)
        case Cybathlon::BIC_FIRST_CONTRACT: case Cybathlon::TRIC_FIRST_CONTRACT:
        case Cybathlon::BIC_SECOND_CONTRACT: case Cybathlon::TRIC_SECOND_CONTRACT:
            if (currStateDuration < contractMinDuration) {  // Contraction was too short
                currState = Cybathlon::NEUTRAL;  // Go back to neutral state
                currStateDuration = 0;
            } else {
                currStateDuration = 1;  // Start next release
                currState = static_cast<Cybathlon::HandMachineState>(static_cast<int>(currState) + 1);
            }
            break;
        // First release ongoing
        case Cybathlon::BIC_FIRST_RELEASE:
        case Cybathlon::TRIC_FIRST_RELEASE:
            if (currStateDuration > releaseMaxDuration) {
                currState = Cybathlon::NEUTRAL;
                currStateDuration = 0;
            } else {
                currStateDuration++;
            }
            break;
        // Second single-contraction release ongoing
        case Cybathlon::BIC_SECOND_RELEASE:
        case Cybathlon::TRIC_SECOND_RELEASE:
            if (currStateDuration > releaseMaxDuration) {
                // Go forward (triceps) or backward (biceps) along current grip sequence
                gripSeqIndex_ = (currState == Cybathlon::TRIC_SECOND_RELEASE ?
                                (gripSeqIndex_ + c_gripSeq.size() + 1) % c_gripSeq.size() :
                                (gripSeqIndex_ + c_gripSeq.size() - 1) % c_gripSeq.size());
                std::cout << "Grip #" << gripSeqIndex_ << std::endl;
                changeGripPattern(c_gripSeq[gripSeqIndex_]);
                robot_->user_feedback.buzzer->makeNoise(Buzzer::DOUBLE_BUZZ);
                currState = Cybathlon::NEUTRAL;
                currStateDuration = 0;
            } else {
                currStateDuration++;
            }
            break;
        default:
            currState = Cybathlon::NEUTRAL;
            currStateDuration = 0;
            break;
        }
    }
}

void DemoFDS2::changeGripPattern(std::string gripCode)
{
    std::map<std::string, Cybathlon::GripSetting>::const_iterator keyVal = Cybathlon::c_gripMap.find(gripCode);
    if (keyVal != Cybathlon::c_gripMap.end()) {
        robot_->user_feedback.leds->setBracelet(keyVal->second.col);
        robot_->joints.hand_taska->setGripPattern(keyVal->second.grip);
    }
}
