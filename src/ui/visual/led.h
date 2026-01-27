#ifndef LED_H
#define LED_H

#include <vector>
#include <bcm2835.h>
#include <iostream>
#include "utils/log/log.h"
#include <stdint.h>

class Led
{
public:
    Led();
    ~Led();

    void init();
    void colormapGreenRed(double t, double t_min, double t_max, int id);

    struct color {
        color()
            : r(0)
            , g(0)
            , b(0)
            , brightness(0)
        {
        }
        color(uint8_t r_, uint8_t g_, uint8_t b_, uint8_t brightness_)
            : r(r_)
            , g(g_)
            , b(b_)
            , brightness(brightness_)
        {
        }

        uint8_t r;
        uint8_t g;
        uint8_t b;
        uint8_t brightness;
    };

    // Definitions of standard colors as RGB + intensity
    static inline const color
        white     = {100, 40, 50, 1},
        red       = { 70,  0,  0, 1},
        green     = {  0, 50,  0, 1},
        blue      = {  0,  0, 50, 1},
        yellow    = { 80, 30,  0, 1},
        purple    = { 50,  0, 50, 1},
        cyan      = {  0, 35, 50, 1},
        orange    = {120, 12,  0, 1},
        none      = {  0,  0,  0, 0};

    void setLedColor(int id , color c);
    void sendAllBytes();
    void setEpos(bool useEpos) {useEpos_ = useEpos;}

private:
    void sendOpeningBytes();
    void sendClosingBytes();
    void sendColorBytes(color c);

    bool useEpos_;
    uint32_t ledCount_ = 4;
    std::vector<color> currColors_;

};

#endif // LED_H