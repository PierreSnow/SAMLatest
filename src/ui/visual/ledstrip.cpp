#include "ledstrip.h"
#include "utils/log/log.h"
#include <bcm2835.h>

LedStrip::LedStrip() : useEpos_(false)
{
}

LedStrip::~LedStrip()
{
    if (useEpos_) {
        bcm2835_aux_spi_end();
    } else {
        bcm2835_spi_end();
    }
}

void LedStrip::set(std::vector<color> colors, unsigned int start)
{
    for (unsigned int i = start; i < std::min(start + colors.size(), ledCount_); i++) {
        currColors_[i] = colors[i - start];
    }

    sendAllBytes();
}


void LedStrip::setRange(color c, unsigned int start, unsigned int n)
{
    for (unsigned int i = start; i < std::min(start + n, ledCount_); i++) {
        currColors_[i] = c;
    }

    sendAllBytes();
}

void LedStrip::sendOpeningBytes()
{
    char buf[4] = { 0x00, 0x00, 0x00, 0x00 };
    if (useEpos_) {
        bcm2835_aux_spi_writenb(reinterpret_cast<char*>(&buf), 4);
    } else {
        bcm2835_spi_writenb(reinterpret_cast<char*>(&buf), 4);
    }
}

void LedStrip::sendClosingBytes()
{
    char buf[4] = { 0xff, 0xff, 0xff, 0xff };
    if (useEpos_) {
        bcm2835_aux_spi_writenb(reinterpret_cast<char*>(&buf), 4);
    } else {
        bcm2835_spi_writenb(reinterpret_cast<char*>(&buf), 4);
    }
}

void LedStrip::sendColorBytes(color c)
{
    char led_frame[4];
    led_frame[0] = 0b11100000 | (0b00011111 & c.brightness);
    led_frame[1] = c.b;
    led_frame[2] = c.g;
    led_frame[3] = c.r;

    if (useEpos_) {
        bcm2835_aux_spi_writenb(reinterpret_cast<char*>(&led_frame), 4);
    } else {
        bcm2835_spi_writenb(reinterpret_cast<char*>(&led_frame), 4);
    }
}

void LedStrip::sendAllBytes()
{
    sendOpeningBytes();
    for (color c : currColors_) {
        sendColorBytes(c);
    }
    sendClosingBytes();
}

void LedStrip::init()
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

// Static methods
std::vector<LedStrip::color> LedStrip::getCenteredGauge(unsigned int level, color col)
{
    std::vector<color> res;

    if (level > 0 && level < 5) {
        res = std::vector<color>(5 - level, none);
        res.insert(res.end(), level * 2, col);
        res.insert(res.end(), 6 - level, none);
    } else {
        res = std::vector<color>(11, (level < 1 ? none : col));
    }

    return res;
}

std::vector<LedStrip::color> LedStrip::getMatrixGauges(std::vector<unsigned int> levels, color col)
{
    std::vector<color> res(32, none);

    if (levels.size() == 8) {
        for (unsigned int i = 0; i < 8; i++) {
            for (unsigned int l = 0; l < 4; l++) {
                if (levels[i] > l) {
                    res[c_matrixSwapArray[i][l]] = col;
                }
            }
        }
    }

    return res;
}