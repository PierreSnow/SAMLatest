#ifndef LEDSTRIP_H
#define LEDSTRIP_H

#include <stdint.h>
#include <vector>

class LedStrip {
public:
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

    static const uint8_t c_ledValue = 50;
    static inline const color
        white =      {c_ledValue,         c_ledValue, c_ledValue, 1},
        red =        {c_ledValue,         0,          0,          1},
        red_bright = {3 * c_ledValue,     0,          0,          1},
        green =      {0,                  c_ledValue, 0,          1},
        blue =       {0,                  0,          c_ledValue, 1},
        yellow =     {5 * c_ledValue / 2, c_ledValue, 0,          1},
        purple =     {c_ledValue,         0,          c_ledValue, 1},
        orange =     {3 * c_ledValue / 2, c_ledValue/2, 0,        1},
        none =       {0,                  0,          0,          0};
        

    static std::vector<color> getCenteredGauge(unsigned int level, LedStrip::color col);

    LedStrip();
    ~LedStrip();
    void set(std::vector<color> colors);
    void set(color c, unsigned int n);
    void init();
    void setEpos(bool epos) {_epos = epos;}

private:
    void send_opening_bytes();
    void send_closing_bytes();
    void send_color_bytes(color c);
    bool _epos;
};

#endif // LEDSTRIP_H
