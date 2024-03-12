#ifndef LEDSTRIP_H
#define LEDSTRIP_H

#include <stdint.h>
#include <vector>
#include <array>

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

    static std::vector<color> getCenteredGauge(unsigned int level, color col);
    static std::vector<color> getMatrixGauges(std::vector<unsigned int> levels, color col);

    // LED indices when arranged as a 8x4 matrix
    static inline const std::array<std::array<unsigned int, 4>, 8>
        c_matrixSwapArray = { 24, 23, 8, 7,
                              25, 22, 9, 6,
                              26, 21, 10, 5,
                              27, 20, 11, 4,
                              28, 19, 12, 3,
                              29, 18, 13, 2,
                              30, 17, 14, 1,
                              31, 16, 15, 0 };

    // Definitions of standard colors as RGB + intensity
    static const uint8_t c_ledValue = 50;
    static inline const color
        white =     {c_ledValue,         c_ledValue, c_ledValue, 1},
        red =       {c_ledValue,         0,          0,          1},
        redBright = {3 * c_ledValue,     0,          0,          1},
        green =     {0,                  c_ledValue, 0,          1},
        blue =      {0,                  0,          c_ledValue, 1},
        yellow =    {5 * c_ledValue / 2, c_ledValue, 0,          1},
        purple =    {c_ledValue,         0,          c_ledValue, 1},
        none =      {0,                  0,          0,          0};

    LedStrip();
    ~LedStrip();
    // Functions that update memory vector
    void setRange(color c, unsigned int start, unsigned int n);
    void set(std::vector<color> colors, unsigned int start = 0);
    void set(color c, unsigned int n) {setRange(c, 0, n);}

    void init();
    void setEpos(bool useEpos) {useEpos_ = useEpos;}
    void setLedCount(int count) {ledCount_ = count;}

private:
    // Functions that send a byte sequence through SPI
    void sendOpeningBytes();
    void sendClosingBytes();
    void sendColorBytes(color c);
    void sendAllBytes();

    // Depending on shield version (0.76 for EPOS4, earlier for RoboClaw), LEDs are wired to aux or main SPI port
    bool useEpos_;
    // Total LED count. Default is 10 for bracelet + 1 "mock" LED to avoid edge effects on 10th LED
    unsigned int ledCount_ = 10 + 1;
    // Memory of current LED colors, useful when modifying only a subset of them
    std::vector<color> currColors_ = std::vector<color>(ledCount_, none);

};

#endif // LEDSTRIP_H
