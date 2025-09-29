#ifndef CONTROL_TYPES_H
#define CONTROL_TYPES_H

enum class HandAction { STOP = 0, OPEN = 1, CLOSE = -1 };
enum class WristMode { CEAC = 1, STAB = 2, STOP = 3 };
enum class ElbowMode { CEAC = 1, CCC = 2, CECC = -1, STOP = 0, CECC2CEAC = 3 };

#endif