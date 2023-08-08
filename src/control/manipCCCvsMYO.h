#include "sam/sam.h"
#include <components/internal/gpio/gpio.h>
#include "components/internal/imu/bno055.h"
#include "control/algo/lawimu2dof.h"
#include "utils/threaded_loop.h"
#include <array>
#include <fstream>
#include "utils/socket.h"

class ManipCCCvsMYO : public ThreadedLoop{
    public :
        explicit ManipCCCvsMYO(std::shared_ptr<SAM::Components> robot);
        ~ManipCCCvsMYO() override;

    private:

        // ============= Methods ==================

        bool setup() override;
        void standardSetup();
        void setInitPose();
        void cleanup() override;

        void startNONE();
        void startMYO();
        void startCCC();

        void loop(double dt, clock::time_point time) override;
        void actionLoopNONE();
        void actionLoopMYO();
        void actionLoopCCC();

        void getQuatFromImu();
        void tareImu();
        void driveJoint(int rightValue, int leftValue, int topValue, int bottomValue);
        bool buttonCallCheck(int rightValue, int leftValue, int topValue, int bottomValue);

        /**
         * @brief This function ensures that the limit of the prosthesis are not reached when in Myo (open-loop) control.
         * It takes for input the values of the button of the telecommand
         * It takes as input the state of telecommand's buttons
        */
        void checkSafety(int rightValue, int leftValue, int topValue, int bottomValue);

        void setupLog();
        void writeGenericLogs(clock::time_point time);
        void switchOptitrack();
        void writeOptitrackLogs();

        void addNewPatient();
        void showCurrentPatient();
        void showStrategy();
        void increaseExpCounter();
        void displayTrialInfos();


        // ============= Attributes ==================
        // Constants
        static constexpr double c_encoderPronoSupGain = 1000. * 180. / M_PI;
        static constexpr double c_encoderFlexExtGain = 8500. * 180. / M_PI;
        static constexpr int c_encoderExtLimit = -350000; // Limit in extension in encoder unit
        static constexpr int c_encoderFlexLimit = 200000; // Limit in flexion in encoder unit
        static constexpr int c_encoderPronoSupinationLimit = 35000;
        static constexpr double c_pronoSupGainCCC = 2; // Gain used in CCC control for pronosupination axis
        static constexpr double c_flexExtGainCCC = 1; // Gain used in CCC control for flexion-extension axis

        std::shared_ptr<SAM::Components> robot_;
        clock::time_point startTime_;
        bool setupDone_ = false;
        int expCounter_ = 0; // counter for tracking experiments
        int trialCounter_ = 0; // Counter for trials within one experiment
        bool positionInitialized_ = false;

        // Possible actions for each degree of freedom of the wrist
        std::array<std::function<void(void)>, 3> wristFlexExt_; // Flexion extension of the wrist
        std::array<std::function<void(void)>, 3> wristPronoSup_; // Prono-supinationi of the wrist

        // Choice of the control strategy
        int controlStrategy_ = 1; // Choose 0 for No control, 1 for myo-like strategy and 2 for CCC mode
        std::array<std::string,3> controlStrategyName_ = {"NONE", "MYO", "CCC"};

        // Myo-like control
        GPIO btn4; // New button

        // IMU control
        Eigen::Quaterniond quatRecordArm_ ;
        Eigen::Quaterniond quatRecordChest_;
        LawImu2Dof lawImuArm_;
        LawImu2Dof lawImuChest_;
        double c_lambdaAngToVel_ = 2;
        double c_angThreshold = 6. * M_PI / 180;
        bool useChestControl_ = true;

        // For converting ChestImu frame into ArmImu frame, so that they use same conventions
        double c_converterChestToArm = 0.7071067811865475;
        Eigen::Quaterniond c_quatConverterChestToArm = Eigen::Quaterniond(0, c_converterChestToArm, 0, c_converterChestToArm);

        // Creating logs
        std::ofstream logsFile_;
        std::string logsDirectory_;
        int patientNumber_ = 0;

        // Elements for Optitrack
        static const int c_nbRigidBodies = 4; // Number of rigid bodies to track
        Socket optiReceiver_; // Socket receiving data packets from Optitrack
        std::array<std::array<float,7>,c_nbRigidBodies> optiContainer_ ;// Container of the data extracted from optitrack system. It is made of nb_rigidBodies arrays of size 7 (x,y,z,qw,qx,qy,qz)
        bool useOptiTrack_ = true; // To enable Optitrack or not
};
