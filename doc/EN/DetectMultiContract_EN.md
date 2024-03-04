# Detecting series of contractions

## General principle

When driving the Cybathlon prototype, the corresponding sub-program is capable of detecting double and triple contractions from the biceps (EMG1) or the triceps (EMG2) in order to trigger hand motion. This detection relies on a state machine, whose transitions depend on the contraction levels as measured by the electrodes. Three cases are considered for engaging a transition:

  * Only biceps contracted
  * Only triceps contracted
  * Biceps and triceps simultaneously relaxed

However, no transition is engaged if both the biceps and triceps are contracted. Besides, the machine does not handle the detection of alternating biceps-triceps contractions.

## Transition graph

![Transition graph of the state machine](/doc/img/ContractStateMachine_EN.png)

*From each state, a transition to 0 is possible but for the sake of readability, some of the corresponding arrows are omitted here.*

Given that the machine works identically for each of the two muscles, this graph exhibits a symmetrical structure. On each side, the machine start from the neutral state (0), counts the occurrences of alternating "contracted"-"relaxed" states, then triggers and action before going back to the neutral state :

| Step               | Biceps | Triceps |
|--------------------|--------|---------|
| First contraction  | 11     | 21      |
| First release      | 01     | 04      |
| Second contraction | 12     | 22      |
| Second release     | 02     | 05      |
| Third contraction  | 13     | 23      |
| Third release      | 03     | 06      |
| Held contraction   | 19     | 29      |

If a period of contraction or release is too short, the machine goes back to the neutral state, which equals to resetting the contraction counter. If a period of contraction is held instead of being followed by a release, this triggers the closing (biceps) or opening (triceps) of the hand. The changes of grip postures are triggered by a second or third release having lasted enough time. The way the new posture is determined depends on the muscle and the number of successive contractions:

  * Double biceps contraction toggles between postures 1 and 2
  * Double triceps contraction toggles between postures 3 and 4
