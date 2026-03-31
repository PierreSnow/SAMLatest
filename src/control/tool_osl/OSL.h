//
// Created by apolline on 04/03/2026.
//

#ifndef OSL_H
#define OSL_H

class OSLControl;

#include <cmath>

namespace OSL {
    class MODEL {
    public:
        // Reduction variables
        static constexpr float a_th2 = 3.49652092; // rad
        static constexpr float b_th2 = 1.5770328549554056; // rad
        static constexpr float a_th3 = 0.87954299; // rad
        static constexpr float b_th3 = -0.1256014; // rad
        static constexpr float c_th3 = 0.5099047275144183; // rad
        static constexpr float r2 = 14.0;  // crank mm
        static constexpr float r4 = 49.0;  // rocker mm
        static constexpr float reduc = (59.0*59.0)/(17.0*17.0);
        static constexpr float a_cmd = 481.14464824121; // cmd/Nm

        // Functions
        static float compute_cmd_current(float torque, double angle);
        static void setupMenu(OSLControl* ctrl);
        static bool check_limits(OSLControl* ctrl);
        static char getKeyPress();
        static void setupUDPServer(OSLControl* ctrl);
        static void set_position_consigne(float t, OSLControl* ctrl);
        static void set_current_consigne(float t, OSLControl* ctrl);
        static void update_external_sensor(OSLControl* ctrl);

        // Filters
        struct ButterworthLowpass {
            double b0{0.0}, b1{0.0}, b2{0.0};
            double a1{0.0}, a2{0.0};
            double x1{0.0}, x2{0.0};
            double y1{0.0}, y2{0.0};

            void init(double cutoff_freq, double sample_freq) {
                const double Q = 1.0 / std::sqrt(2.0); // Butterworth
                double omega = 2.0 * M_PI * cutoff_freq / sample_freq;
                double sinw = std::sin(omega);
                double cosw = std::cos(omega);
                double alpha = sinw / (2.0 * Q);

                double a0 = 1.0 + alpha;

                b0 = (1.0 - cosw) / 2.0 / a0;
                b1 = (1.0 - cosw) / a0;
                b2 = (1.0 - cosw) / 2.0 / a0;
                a1 = -2.0 * cosw / a0;
                a2 = (1.0 - alpha) / a0;

                reset();
            }

            inline double process(double x) {
                double y = b0 * x + b1 * x1 + b2 * x2
                           - a1 * y1 - a2 * y2;

                x2 = x1; x1 = x;
                y2 = y1; y1 = y;

                return y;
            }

            void reset() {
                x1 = x2 = y1 = y2 = 0.0;
            }
        };
    };

    class FSM {
    public:

        // Define states
        enum State_name {
            IDLE,
            SWING,
            EARLY_STANCE,
            LATE_STANCE,
            STANDING,
        };

        // main
        static void fsm_simple_init(OSLControl* ctrl);
        static void fsm_simple(OSLControl* ctrl);
        static void fsm(OSLControl* ctrl);

        // Transition function for simple FSM
        static void update_state_simple(OSLControl* ctrl, bool H, bool T, float F, float F_threshold);
        static void update_state(OSLControl* ctrl, bool H, bool T, float F, float F_threshold, float F_threshold_walking);

        struct State {
            State_name from;
            State_name actual;
        };



    };
}


#endif //OSL_H