//
// Created by apolline on 11/13/25.
//

#include "ATM102.h"

ATM102::ATM102() : ThreadedLoop("ATM102", 0.01)
{
    init();
    start();
}

ATM102::~ATM102()
{
    stop_and_join();
    close(serial_fd);
}

void ATM102::init()
{
    const char* port = "/dev/ttyACM0";

    // Open the serial port
    serial_fd = open(port, O_RDWR | O_NOCTTY | O_NDELAY);
    if (serial_fd == -1) {
        std::cerr << "Error opening " << port << std::endl;

    } else {
        // Configure serial port
        struct termios tty;
        memset(&tty, 0, sizeof tty);

        if (tcgetattr(serial_fd, &tty) != 0) {
            std::cerr << "Error getting terminal attributes\n";
            close(serial_fd);
        }

        // Set baud rate
        cfsetospeed(&tty, B230400);
        cfsetispeed(&tty, B230400);

        // 8N1 Mode
        tty.c_cflag &= ~PARENB; // No parity
        tty.c_cflag &= ~CSTOPB; // 1 stop bit
        tty.c_cflag &= ~CSIZE;
        tty.c_cflag |= CS8;     // 8 bits per byte
        tty.c_cflag &= ~CRTSCTS; // No hardware flow control
        tty.c_cflag |= CREAD | CLOCAL; // Enable reading

        tty.c_lflag &= ~ICANON;
        tty.c_lflag &= ~ECHO;   // Disable echo
        tty.c_lflag &= ~ECHOE;
        tty.c_lflag &= ~ISIG;   // Disable signals

        tty.c_iflag &= ~(IXON | IXOFF | IXANY); // Disable software flow control
        tty.c_iflag &= ~(ICRNL | INLCR); // Disable CR-to-NL mapping

        tty.c_oflag &= ~OPOST; // Raw output

        // Set read timeout
        tty.c_cc[VMIN] = 0;  // Minimum number of characters to read
        tty.c_cc[VTIME] = 10; // Timeout in deciseconds (1 second)

        if (tcsetattr(serial_fd, TCSANOW, &tty) != 0) {
            std::cerr << "Error setting terminal attributes\n";
            close(serial_fd);
        }
    }

}

void ATM102::loop(double dt, clock::time_point time)
{
    // Read data from serial port
    char buffer[256];
    memset(buffer, 0, sizeof(buffer));
    int n = read(serial_fd, buffer, sizeof(buffer) - 1);
    if (n <= 0) {
        //std::cerr << "Waiting\n";
        return;
    }

    rx_buffer_.append(buffer, n);
    size_t pos;
    while ((pos = rx_buffer_.find('\n')) != std::string::npos) {
        // Extract one full line (without newline)
        std::string line = rx_buffer_.substr(0, pos);
        rx_buffer_.erase(0, pos + 1);

        // Process the line
        try {
            enc_value_ = std::stol(line); // ATM102 gives 2 counts per pulse
        }
        catch (...) {
            std::cerr << "Invalid data: " << line << std::endl;
            continue;
        }
    }
    //std::cout << "Encoder value: " << (enc_value_ % (4 * ppr_)) * (360.0 / double(4 * ppr_)) << std::endl;
}

long ATM102::get_enc()
{
    return enc_value_;
}

double ATM102::get_angle()
{
    return (enc_value_ % (2 * ppr_)) * (360.0 / double(2 * ppr_));
}

void ATM102::cleanup()
{

}

