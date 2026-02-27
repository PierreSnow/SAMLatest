#include "sam/sam.h"
#include "utils/threaded_loop.h"
#include "testAdc.h"

class SaveData : public ThreadedLoop {
public:
    explicit SaveData(std::shared_ptr<SAM::Components> robot);
    ~SaveData() override;
    std::shared_ptr<SAM::Components> _robot;
    std::ofstream _file;
    bool _need_to_write_header;
    std::string _filename;
    clock::time_point _start_time;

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