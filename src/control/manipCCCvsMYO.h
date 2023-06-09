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

        std::shared_ptr<SAM::Components> robot_;
        clock::time_point startTime;

        // IMU control
        Eigen:: Quaterniond quatRecord_ ;
        LawImu2Dof lawImu_;

}
