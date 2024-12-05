#include "ledstrip.h"
#include "utils/log/log.h"
#include <bcm2835.h>
#include <iostream>

LedStrip::LedStrip() : useEpos_(false)
{
    currColors_= std::vector<color>(ledCount_, none);
}

LedStrip::~LedStrip()
{
    // Turn off all LEDs up to address 50 to avoid edge effects
    sendOpeningBytes();
    for (int i = 0; i < 50; i++) {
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

void LedStrip::setLedCount(int count)
{
    if (count > 0) {
        ledCount_ = count;
        // Resize vector of current colors accordingly
        currColors_ = std::vector<color>(ledCount_, none);
        std::cout << "LED - Count set to " << ledCount_ << std::endl;
    }
}

void LedStrip::set(std::vector<color> colors, uint32_t start)
{
    for (uint32_t i = start; i < std::min(start + colors.size(), ledCount_); i++) {
        currColors_[i] = colors[i - start];
    }

    sendAllBytes();
}


void LedStrip::setRange(color c, uint32_t start, uint32_t n)
{
    for (uint32_t i = start; i < std::min(start + n, ledCount_); i++) {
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


/*/ Static methods /*/
// 5-level gauge displayed symmetrically on bracelet
std::vector<LedStrip::color> LedStrip::getCenteredGauge(uint32_t level, color col)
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

// 8-dimensional set of 4-level vertical gauges
std::vector<LedStrip::color> LedStrip::getMatrixGauges(std::vector<uint32_t> levels)
{
    std::vector<color> res(32, none);

    if (levels.size() == 8) {  // Argument should have 8 elements
        for (uint32_t i = 0; i < 8; i++) {      // Iterate over columns (EMG sites)
            for (uint32_t l = 0; l < 4; l++) {  // Iterate over rows (levels)
                if (levels[i] > l) {
                    res[c_matrixSwapArray[i][l]] = c_matrixColors[i];
                }
            }
        }
    }

    return res;
}

// Light each of the two 16-LED halves of the matrix with a specific color
std::vector<LedStrip::color> LedStrip::getMatrixHalves(color c1, color c2)
{
    std::vector<color> res(32, none);

    for (uint32_t i = 0; i < 8; i++) {      // Iterate over columns
        for (uint32_t l = 0; l < 4; l++) {  // Iterate over rows
            res[c_matrixSwapArray[i][l]] = (i < 4 ? c1 : c2);
        }
    }

    return res;
}

std::vector<LedStrip::color> LedStrip::getMatrix4Strips(color c1, color c2, color c3, color c4)
{
    std::vector<color> res(32, none);

    for (uint32_t l = 0; l < 4; l++) {  // Iterate over rows
        for (int i = 0; i < 2; i++) {   // Columns are two-LED wide
            res[c_matrixSwapArray[i][l]] = c1;
            res[c_matrixSwapArray[i + 2][l]] = c2;
            res[c_matrixSwapArray[i + 4][l]] = c3;
            res[c_matrixSwapArray[i + 6][l]] = c4;
        }
    }

    return res;
}
