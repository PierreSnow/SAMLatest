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

    static std::vector<color> getCenteredGauge(uint32_t level, color col);
    static std::vector<color> getMatrixGauges(std::vector<uint32_t> levels);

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

    // LED indices when arranged as a 8x4 matrix
    // Strip starts from top right corner [7][3]
    // and ends in bottom right corner [7][0]
    static inline const std::array<std::array<uint32_t, 4>, 8>
        c_matrixSwapArray = { 24, 23, 8,  7,
                              25, 22, 9,  6,
                              26, 21, 10, 5,
                              27, 20, 11, 4,
                              28, 19, 12, 3,
                              29, 18, 13, 2,
                              30, 17, 14, 1,
                              31, 16, 15, 0 };
    // Color code for matrix columns
    static inline const std::array<color, 8>
        c_matrixColors = {red, green, blue, yellow, purple, cyan, white, white};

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
    uint32_t ledCount_ = 10 + 1;
    // Memory of current LED colors, useful when modifying only a subset of them
    std::vector<color> currColors_ = std::vector<color>(ledCount_, none);

};

#endif // LEDSTRIP_H
