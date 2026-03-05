#include "sam/sam.h"
#include "utils/threaded_loop.h"
#include "utils/interfaces/mqtt_user.h"
#include "testAdc.h"

class SaveData : public ThreadedLoop, public MqttUser {
public:
    explicit SaveData(std::shared_ptr<SAM::Components> robot);
    ~SaveData() override;
    std::shared_ptr<SAM::Components> _robot;
    std::ofstream _file;
    bool _need_to_write_header;
    std::string _filename;
    clock::time_point _start_time;

    static const bool c_applyEmgFilter = true;
    static const int c_filter = 3;

    static inline const std::array<double, c_filter + 1>
        c_filterCoef = { 0.1881, 0.3428, 0.3428, 0.1881 };
    static inline const std::array<uint16_t, SAM::Sensors::c_nElectrodes>
        c_emgTh = { 5000, 4000, 3000, 2500, 1700, 2500, 3000, 3000 };

private:
    bool setup() override;
    uint16_t adcValues_[SAM::Sensors::c_nElectrodes];
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;
    bool recordFile;
    void record();
    void stopRecord();

    std::shared_ptr<SAM::Components> robot_;
};