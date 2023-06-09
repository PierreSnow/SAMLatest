#include "sam/sam.h"
#include <components/internal/gpio/gpio.h>
#include "components/internal/imu/bno055.h"
#include "control/algo/lawimu2dof.h"
#include "utils/threaded_loop.h"
#include <array>

class ManipCCCvsMYO : public ThreadedLoop{
    public :
        explicit ManipCCCvsMYO(std::shared_ptr<SAM::Components> robot);
        ~ManipCCCvsMYO() override;

    private:

        void getQuatFromImu();
        void tareImu();

        bool setup() override;
        void loop(double dt, clock::time_point time) override;
        void cleanup() override;

        void actionLoopCCC();
        void actionLoopMyo();

        std::shared_ptr<SAM::Components> robot_;
        clock::time_point startTime_;

        // IMU control
        Eigen::Quaterniond quatRecord_ ;
        LawImu2Dof lawImu_;

        // Constants
        static constexpr double c_encoderPronoSupGain = 1000. * 180. / M_PI;
        static constexpr double c_encoderFlexExtGain = 8500. * 180. / M_PI;

        // Choice of the control strategy
        bool myoMode_;
        bool cccMode_;
}
