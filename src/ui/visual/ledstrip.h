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

    // Definitions of standard colors as RGB + intensity
    static const uint8_t c_ledValue = 50;
    static inline const color
        white     = {c_ledValue,     c_ledValue,     c_ledValue, 1},
        red       = {c_ledValue,     0,              0,          1},
        green     = {0,              c_ledValue,     0,          1},
        blue      = {0,              0,              c_ledValue, 1},
        yellow    = {2 * c_ledValue, c_ledValue,     0,          1},
        purple    = {c_ledValue,     0,              c_ledValue, 1},
        cyan      = {0,              c_ledValue / 2, c_ledValue, 1},
        orange    = {2 * c_ledValue, c_ledValue / 2, 0,          1},
        none      = {0,              0,              0,          0};

    // LEDs are arranged as an 8x4 matrix by laying back-and-forth 4 strips of 8 LEDs
    // Strip starts from bottom left corner [0][0] and ends in top left corner [0][3]
    static inline const std::array<std::array<uint32_t, 4>, 8>
        c_matrixSwapArray = { 0, 15, 16, 31,
                              1, 14, 17, 30,
                              2, 13, 18, 29,
                              3, 12, 19, 28,
                              4, 11, 20, 27,
                              5, 10, 21, 26,
                              6,  9, 22, 25,
                              7,  8, 23, 24 };
    // Color code for matrix columns
    static inline const std::array<color, 8>
        c_matrixColors = {red, green, blue, yellow, purple, cyan, white, white};

    static std::vector<color> getCenteredGauge(uint32_t level, color col);
    static std::vector<color> getMatrixGauges(std::vector<uint32_t> levels);

    LedStrip();
    ~LedStrip();
    // Functions that update memory vector across specific range (defined by start index and length)
    void setRange(color c, uint32_t start, uint32_t n);       // Same color across given range
    void set(color c) {setRange(c, 0, ledCount_ - 1);}        // Same color everywhere
    void set(std::vector<color> colors, uint32_t start = 0);  // Specific color sequence across given range
    // Same color or specific color sequence across range corresponding to wrist bracelet
    void setBracelet(color c) {setRange(c, ledCount_ - 11, 10);}
    void setBracelet(std::vector<color> colors) {set(colors, ledCount_ - 11);}

    void init();
    void setEpos(bool useEpos) {useEpos_ = useEpos;}
    void setLedCount(int count);

private:
    // Functions that send a byte sequence through SPI
    void sendOpeningBytes();
    void sendClosingBytes();
    void sendColorBytes(color c);
    void sendAllBytes();

    // Depending on shield version (0.76 for EPOS4, earlier for RoboClaw), LEDs are wired to aux or main SPI port
    bool useEpos_;
    // Total LED count. Default is 10 for bracelet + 1 "mock" LED to avoid edge effects on 10th LED
    uint32_t ledCount_ = 10 + 1;
    // Memory of current LED colors, useful when modifying only a subset of them
    std::vector<color> currColors_ = std::vector<color>(ledCount_, none);

};

#endif // LEDSTRIP_H
