#include "led.h"

Led::Led()
{
    currColors_= std::vector<color>(ledCount_, none);
}

Led::~Led()
{
    // Turn off all LEDs up to address 50 to avoid edge effects
    sendOpeningBytes();
    for (int i = 0; i < 6; i++) {
        sendColorBytes(none);
    }
    sendClosingBytes();
    // Close SPI connection
    if (useEpos_) {
        bcm2835_aux_spi_end();
    } else {
        bcm2835_spi_end();
    }
}

void Led::sendOpeningBytes()
{
    char buf[4] = { 0x00, 0x00, 0x00, 0x00 };
    if (useEpos_) {
        bcm2835_aux_spi_writenb(reinterpret_cast<char*>(&buf), 4);
    } else {
        bcm2835_spi_writenb(reinterpret_cast<char*>(&buf), 4);
    }
}

void Led::sendClosingBytes()
{
    char buf[4] = { 0xff, 0xff, 0xff, 0xff };
    if (useEpos_) {
        bcm2835_aux_spi_writenb(reinterpret_cast<char*>(&buf), 4);
    } else {
        bcm2835_spi_writenb(reinterpret_cast<char*>(&buf), 4);
    }
}

void Led::sendColorBytes(color c)
{
    char led_frame[4];
    led_frame[0] = 0b11100000 | (0b00011111 & c.brightness);
    led_frame[1] = c.b;
    led_frame[2] = c.g;
    led_frame[3] = c.r;

    if (useEpos_) {
        //std::cout << "send LED color bytes: "
        //          << static_cast<int>(led_frame[0]) << " "
        //          << static_cast<int>(led_frame[1]) << " "
        //          << static_cast<int>(led_frame[2]) << " "
        //          << static_cast<int>(led_frame[3]) << std::endl;
        bcm2835_aux_spi_writenb(reinterpret_cast<char*>(&led_frame), 4);
    } else {
        bcm2835_spi_writenb(reinterpret_cast<char*>(&led_frame), 4);
    }
}

void Led::sendAllBytes()
{
    sendOpeningBytes();
    for (color c : currColors_) {
        sendColorBytes(c);
    }
    sendClosingBytes();
}

void Led::init()
{
    if (useEpos_) {
        if (bcm2835_aux_spi_begin() < 0) {
            critical() << "bcm2835_aux_spi_begin failed";
        }
        bcm2835_aux_spi_setClockDivider(BCM2835_SPI_CLOCK_DIVIDER_512);
    } else {
        if (bcm2835_spi_begin() < 0) {
            critical() << "bcm2835_spi_begin failed";
        }
        bcm2835_spi_setClockDivider(BCM2835_SPI_CLOCK_DIVIDER_512);
        bcm2835_spi_chipSelect(BCM2835_SPI_CS0);
    }
}

void Led::colormapGreenRed(double t, double t_min, double t_max, int id)
{
    t = (t - t_min) / (t_max - t_min);

    color c;
    c.r = static_cast<uint8_t>(255 * t);         // 0 → 255
    c.g = static_cast<uint8_t>(255 * (1.0 - t)); // 255 → 0
    c.b = 0;
    c.brightness = 1;

    currColors_[id] = c;

}

void Led::setLedColor(int id, color c)
{
    currColors_[id] = c;
}
