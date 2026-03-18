//
// Created by apolline on 1/10/25.
//

#include "ngimu_wifi.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <fcntl.h>
#include <unistd.h>

NGIMU_WIFI::NGIMU_WIFI(std::string filename, const char* DEST_IP, int PORT, int level)
    : ThreadedLoop(filename, 0.02)  // Loop period of 0.02s = 50Hz
{
    if((sockfd = socket(AF_INET, SOCK_DGRAM,0))<0){
        throw std::runtime_error("UDP server creation failed");
    }

    port_ = PORT;
    dest_ip_ = DEST_IP;

    //_menu->set_code("ngimu");
    //_menu->set_description("Example: read data from imu wireless");

    std::cout << PORT << std::endl;

    set_loglevel(level);
    init();
    start();
}

NGIMU_WIFI::~NGIMU_WIFI()
{
    shutdown(sockfd, 0);
    stop_and_join();
    if (tare_thread_.joinable()) tare_thread_.join();
    close(sockfd);
}

int NGIMU_WIFI::set_loglevel(int i)
{
    loglevel = i;
    return 0;
}

void NGIMU_WIFI::init()
{
    startTime_ = clock::now();
    memset(&localAddr, 0, sizeof(localAddr));
    localAddr.sin_family = AF_INET;
    localAddr.sin_port = htons(port_);
    localAddr.sin_addr.s_addr = inet_addr(dest_ip_);

    if(bind(sockfd, (sockaddr*)&localAddr, sizeof(localAddr)) < 0){
        close(sockfd);
        throw std::runtime_error("Erreur liaison socket");
    }
}

bool NGIMU_WIFI::get_quat(float* q)
{
    std::lock_guard scoped_lock(_mutex); //will be freed on function exit
    // std::cout << "Received /quaternion: [" << imudata_quat[3] << ", " << imudata_quat[2] << ", " << imudata_quat[1] << ", " << imudata_quat[0] << "]\n";
    //access data
    q[0] = imudata_quat[0];
    q[1] = imudata_quat[1];
    q[2] = imudata_quat[2];
    q[3] = imudata_quat[3];

    return true;
}

bool NGIMU_WIFI::get_acc(float* a)
{
    std::lock_guard scoped_lock(_mutex); //will be freed on function exit

    //access data
    a[0] = imudata_acc[0];
    a[1] = imudata_acc[1];
    a[2] = imudata_acc[2];

    return true;
}

bool NGIMU_WIFI::get_acc_filtred(float* a, float fc, float dt)
{
    std::lock_guard scoped_lock(_mutex); //will be freed on function exit
    float alpha = dt / ((1/(2*3.1416*fc))+dt);
    a_f[0] = alpha * imudata_acc_l[0] + (1.0 - alpha) * a_f[0];
    a_f[1] = alpha * imudata_acc_l[1] + (1.0 - alpha) * a_f[1];
    a_f[2] = alpha * imudata_acc_l[2] + (1.0 - alpha) * a_f[2];

    //access data
    a[0] = a_f[0];
    a[1] = a_f[1];
    a[2] = a_f[2];

    return true;
}

bool NGIMU_WIFI::get_acc_filtred2(float* a)
{
    std::lock_guard scoped_lock(_mutex); //will be freed on function exit

    float x_pred = a_f[0];
	float y_pred = a_f[1];
	float z_pred = a_f[2];

	float P_pred = P + Q;
	float K = P_pred / (P_pred + R);
	P = (1 - K) * P_pred;

    a_f[0] = x_pred + K * (imudata_acc_l[0] - x_pred);
    a_f[1] = y_pred + K * (imudata_acc_l[1] - y_pred);
    a_f[2] = z_pred + K * (imudata_acc_l[2] - z_pred);

    //access data
    a[0] = a_f[0];
    a[1] = a_f[1];
    a[2] = a_f[2];

    return true;
}

void NGIMU_WIFI::set_R(float r)
{
    std::lock_guard scoped_lock(_mutex); //will be freed on function exit
    R = r;
}

void NGIMU_WIFI::set_Q(float q)
{
    std::lock_guard scoped_lock(_mutex); //will be freed on function exit
    Q = q;
}

bool NGIMU_WIFI::get_acc_l(float* a)
{
    std::lock_guard scoped_lock(_mutex); //will be freed on function exit

    //access data
    a[0] = imudata_acc_l[0];
    a[1] = imudata_acc_l[1];
    a[2] = imudata_acc_l[2];

    return true;
}

bool NGIMU_WIFI::get_gyro(float* g)
{
    std::lock_guard scoped_lock(_mutex); //will be freed on function exit

    //access data
    g[0] = imudata_gyro[0];
    g[1] = imudata_gyro[1];
    g[2] = imudata_gyro[2];

    return true;
}

bool NGIMU_WIFI::get_mag(float* m)
{
    std::lock_guard scoped_lock(_mutex); //will be freed on function exit

    //access data
    m[0] = imudata_mag[0];
    m[1] = imudata_mag[1];
    m[2] = imudata_mag[2];

    return true;
}

bool NGIMU_WIFI::get_baro(float* b)
{
    std::lock_guard scoped_lock(_mutex); //will be freed on function exit

    //access data
    b[0] = imudata_baro;

    return true;
}

bool NGIMU_WIFI::get_euler(float* e)
{
    std::lock_guard scoped_lock(_mutex); //will be freed on function exit

    //access data
    e[0] = imudata_euler[0]-euler_ref_[0];
    e[1] = imudata_euler[1]-euler_ref_[1];
    e[2] = imudata_euler[2]-euler_ref_[2];

    return true;
}

void NGIMU_WIFI::parseMessage(const osc::ReceivedMessage& message)
{
    try {
        if (std::strcmp(message.AddressPattern(), "/quaternion")==0) {
            osc::ReceivedMessageArgumentStream args = message.ArgumentStream();
            args >> imudata_quat[0] >> imudata_quat[1] >> imudata_quat[2] >> imudata_quat[3] >> osc::EndMessage;
            // std::cout <<port_<< "Received /quaternion: [" << imudata_quat[3] << ", " << imudata_quat[2] << ", " << imudata_quat[1] << ", " << imudata_quat[0] << "]\n";
        }
        else if (std::strcmp(message.AddressPattern(), "/sensors")==0) {
            osc::ReceivedMessageArgumentStream args = message.ArgumentStream();
            args >> imudata_gyro[0] >> imudata_gyro[1] >> imudata_gyro[2] >> imudata_acc[0] >> imudata_acc[1] >> imudata_acc[2] >> imudata_mag[0] >> imudata_mag[1] >> imudata_mag[2] >> imudata_baro >> osc::EndMessage;
            //std::cout << "Received /sensors: [" << imudata_gyro[0] << ", " << imudata_gyro[1] << ", " << imudata_gyro[2] << ", " << imudata_acc[0] << ", " << imudata_acc[1] << ", " << imudata_acc[2] << ", " << imudata_mag[0] << ", " << imudata_mag[1] << ", " << imudata_mag[2] << ", " << imudata_baro << "]\n";
        }
        else if (std::strcmp(message.AddressPattern(), "/linear")==0) {
            osc::ReceivedMessageArgumentStream args = message.ArgumentStream();
            args >> imudata_acc_l[0] >> imudata_acc_l[1] >> imudata_acc_l[2] >> osc::EndMessage;
            //std::cout << "Received /sensors: [" << imudata_gyro[0] << ", " << imudata_gyro[1] << ", " << imudata_gyro[2] << ", " << imudata_acc[0] << ", " << imudata_acc[1] << ", " << imudata_acc[2] << ", " << imudata_mag[0] << ", " << imudata_mag[1] << ", " << imudata_mag[2] << ", " << imudata_baro << "]\n";
        }
        else if (std::strcmp(message.AddressPattern(), "/euler")==0) {
            osc::ReceivedMessageArgumentStream args = message.ArgumentStream();
            args >> imudata_euler[0] >> imudata_euler[1] >> imudata_euler[2] >> osc::EndMessage;
            //std::cout << "Received /sensors: [" << imudata_euler[0] << ", " << imudata_euler[1] << "]\n";
        }
        else {
            //std::cout << "Received unknown OSC message: " << message.AddressPattern() << "\n";
        }
    } catch (const osc::Exception& e) {
        std::cerr << "Error processing OSC message: " << e.what() << "\n";
    }
}

void NGIMU_WIFI::loop(double dt, clock::time_point time)
{
    ssize_t bytes_received = recvfrom(sockfd, buffer, sizeof(buffer) - 1, 0, (sockaddr*)&sender_address, &sender_address_len);

    if (bytes_received > 0) {
        buffer[bytes_received] = '\0';

        try {
            // Parse the OSC packet
            osc::ReceivedPacket packet(buffer, bytes_received);
            if (packet.IsBundle()) {
                osc::ReceivedBundle bundle(packet);
                for (auto element = bundle.ElementsBegin(); element != bundle.ElementsEnd(); ++element) {
					if (element->IsBundle()) {
                    	osc::ReceivedBundle sub_bundle(*element);
                        for (auto sub_element = sub_bundle.ElementsBegin(); sub_element != sub_bundle.ElementsEnd(); ++sub_element) {
                        	osc::ReceivedMessage message(*sub_element);
                            parseMessage(message);
                        }
                    } else {
                  		parseMessage(osc::ReceivedMessage(*element));}
                	}
            } else {
                osc::ReceivedMessage message(packet);
                parseMessage(message);
            }
        } catch (const osc::Exception& e) {
            std::cerr << "Error parsing OSC message: " << e.what() << "\n";
        }
    } else {
        std::cerr << "Error receiving data\n";
    }
}


/////////////////////////////////////
///////// NEW OWN FUNCTIONS /////////
/////////////////////////////////////
#include <cmath>
#include <chrono>
#include <thread>

void NGIMU_WIFI::startTare()
{
    if (taring_) return;
    if (tare_thread_.joinable()) tare_thread_.join();
    taring_ = true;
    tare_thread_ = std::thread([this]() {
        tare();
        taring_ = false;
    });
}

void NGIMU_WIFI::tare()
{
    double sum_w = 0.0, sum_x = 0.0, sum_y = 0.0, sum_z = 0.0;
    const int num_samples = 50; // 50 valid samples = ~1 second of data
    double q_first[4] = {0.0};
    double q_prev[4] = {0.0};
    
    printf("NGIMU (Port %d): Taring... Please hold still.\n", port_);

    int samples_collected = 0;
    
    while (samples_collected < num_samples) {
        float q_current[4];
        get_quat(q_current);

        // UDP SAFETY CHECK: Did we already read this exact packet?
        if (samples_collected > 0 && 
            q_current[0] == q_prev[0] && q_current[1] == q_prev[1] && 
            q_current[2] == q_prev[2] && q_current[3] == q_prev[3]) 
        {
            // Data hasn't updated yet. Sleep a tiny bit and try again.
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            continue; 
        }

        // Save this valid sample to check against the next loop
        q_prev[0] = q_current[0]; q_prev[1] = q_current[1];
        q_prev[2] = q_current[2]; q_prev[3] = q_current[3];

        // Store the very first valid sample to handle hemisphere flipping
        if (samples_collected == 0) {
            q_first[0] = q_current[0]; q_first[1] = q_current[1];
            q_first[2] = q_current[2]; q_first[3] = q_current[3];
        } 
        else {
            // Check for quaternion hemisphere flip
            float dot = q_first[0]*q_current[0] + q_first[1]*q_current[1] + 
                         q_first[2]*q_current[2] + q_first[3]*q_current[3];
            
            // Negate to keep on the same hemisphere before adding
            if (dot < 0.0) {
                q_current[0] = -q_current[0];
                q_current[1] = -q_current[1];
                q_current[2] = -q_current[2];
                q_current[3] = -q_current[3];
            }
        }

        // Add to the running total
        sum_w += q_current[0];
        sum_x += q_current[1];
        sum_y += q_current[2];
        sum_z += q_current[3];

        samples_collected++;

        // Standard wait for the next 50Hz packet
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    // Calculate the arithmetic mean
    sum_w /= num_samples;
    sum_x /= num_samples;
    sum_y /= num_samples;
    sum_z /= num_samples;

    // Normalize to return the averaged quaternion to the unit sphere
    float norm = std::sqrt(sum_w*sum_w + sum_x*sum_x + sum_y*sum_y + sum_z*sum_z);
    
    if (norm > 0.0) {
        sum_w /= norm;
        sum_x /= norm;
        sum_y /= norm;
        sum_z /= norm;
    } else {
        sum_w = 1.0; sum_x = 0.0; sum_y = 0.0; sum_z = 0.0; 
    }

    // Store the conjugate (inverse) of the averaged baseline
    q_calib_inv_[0] =  sum_w; 
    q_calib_inv_[1] = -sum_x; 
    q_calib_inv_[2] = -sum_y; 
    q_calib_inv_[3] = -sum_z;

    printf("NGIMU (Port %d): Tare complete.\n", port_);
}
void NGIMU_WIFI::getQuat_Tared(float* quat)
{
    float quat_raw[4];
    get_quat(quat_raw);
    
    // Create local variables for readability and slight memory access speedup
    float aw = q_calib_inv_[0];
    float ax = q_calib_inv_[1];
    float ay = q_calib_inv_[2];
    float az = q_calib_inv_[3];
    
    float bw = quat_raw[0];
    float bx = quat_raw[1];
    float by = quat_raw[2];
    float bz = quat_raw[3];
    
    // Multiply: q_tared = q_calib_inv_ * quat_raw
    quat[0] = aw*bw - ax*bx - ay*by - az*bz; // w
    quat[1] = aw*bx + ax*bw + ay*bz - az*by; // x
    quat[2] = aw*by - ax*bz + ay*bw + az*bx; // y
    quat[3] = aw*bz + ax*by - ay*bx + az*bw; // z
}