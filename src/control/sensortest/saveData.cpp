#include "saveData.h"
#include "utils/check_ptr.h"
#include <filesystem>
#include "testAdc.h"

SaveData::SaveData(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Save Data", 0.01)
    , robot_(robot)
{
    if (!check_ptr(robot_)) {
        throw std::runtime_error("Save Data is missing components");
    }

    _menu->set_code("save");
    _menu->set_description("Save Data");
    _menu->add_item("record", "Enregistrement data EMG",  [this](std::string) { record(); });
    _menu->add_item("stopRecord", "Arret de l'enregistrement",  [this](std::string) { stopRecord(); });

    recordFile = false;
}

SaveData::~SaveData()
{
    stop_and_join();
}

bool SaveData::setup()
{
    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        adcValues_[i] = 0;
    }

    std::string _filename(std::filesystem::current_path().string()+"/data");
    _file = std::ofstream(_filename);
    std::string suffix;

    int cnt = 0;
    std::string extension(".txt");
    do {
        ++cnt;
        suffix = "_" + std::to_string(cnt);
    } while (std::filesystem::exists(_filename + suffix + extension));

    _file = std::ofstream(_filename + suffix + extension);
    if (!_file.good()) {
        critical() << "Failed to open" << (_filename + suffix + extension);
        return false;
    }
    _need_to_write_header = true;
    _start_time = clock::now();

    return true;
}

void SaveData::cleanup()
{
    _file.close();
}

void SaveData::loop(double dt, clock::time_point time)
{
    robot_->sensors.readEmgChannels(adcValues_);

    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        std::cout << adcValues_[i] << "\t";
        if(recordFile){
            _file << adcValues_[i] <<"\t";
        };
    }
    std::cout << std::endl;
    if(recordFile){
        _file << std::endl;

    }

}


void SaveData::record(){
    recordFile = true;
    std::cout<<"ENREGISTREMENT\n\n\n\n\n\n\n\n"<<std::endl; // debug
}

void SaveData::stopRecord(){
    recordFile = false;
    // _file.close();
    // std::cout << "Fichier créé sur le Raspberry Pi : "<< std::filesystem::absolute(_filename) << "\n";
    std::cout<<"FIN ENREGISTREMENT\n\n\n\n\n\n\n\n"<<std::endl; // debug
    
}