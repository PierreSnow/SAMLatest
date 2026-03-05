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
    static double tmpEmgFilt[SAM::Sensors::c_nElectrodes] = {0.};
    static uint16_t tmpEmg[SAM::Sensors::c_nElectrodes][c_filter + 1] = { {0} },
                    emgFilt[SAM::Sensors::c_nElectrodes] = {0};
    std::vector<uint32_t> emgLevels(SAM::Sensors::c_nElectrodes, 0);
    robot_->sensors.readEmgChannels(adcValues_);

    for (int i=0; i<SAM::Sensors::c_nElectrodes; i++) {
        for (int j = c_filter;j>0;j--){
            tmpEmg[i][j] = tmpEmg[i][j-1];
        }
        tmpEmg[i][0] = adcValues_[i];
        tmpEmgFilt[i] = 0.;
    }
    for (int i=0; i<SAM::Sensors::c_nElectrodes; i++) {
        for (int j = 0;j<c_filter;j++){
            tmpEmgFilt[i] = tmpEmgFilt[i]+ static_cast<double>(tmpEmg[i][j])*c_filterCoef[j];
        }
        emgFilt[i] = static_cast<uint16_t>(tmpEmgFilt[i]);
    }

    if (c_applyEmgFilter) {
        for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
            adcValues_[i] = emgFilt[i];
            // 4-level scale relative to corresponding threshold
            emgLevels[i] = std::min(4, (4 * adcValues_[i]) / c_emgTh[i]); 
        }
    }

    // Donnée non filtré
    // for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
    //     std::cout << adcValues_[i] << "\t";
    //     if(recordFile){
    //         _file << adcValues_[i] <<"\t";
    //     };
    // }


    // Afficher et enregistrer donnée filtrer
    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        if(emgFilt[i]<40){emgFilt[i]=0;}; // Attention pas très bien de faire ça (meilleure visualisation)
        std::cout << emgFilt[i] << "\t";
        if(recordFile){
            _file << emgFilt[i] <<"\t";
        };
    }

    std::cout << std::endl;
    if(recordFile){
        _file << std::endl;

    }
    std::string payload = "";
    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        payload += std::to_string(emgFilt[i]) + ",";
    }


    _mqtt.publish("sam/emg/values1to8", payload);

}


void SaveData::record(){
    recordFile = true;
    std::cout<<"ENREGISTREMENT\n\n\n\n\n\n\n\n"<<std::endl; // debug
}

void SaveData::stopRecord(){
    recordFile = false;
    std::cout<<"FIN ENREGISTREMENT\n\n\n\n\n\n\n\n"<<std::endl; // debug
    
}