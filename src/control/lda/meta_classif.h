#ifndef METACLASSIF_H
#define METACLASSIF_H

#include "sam/sam.h"
#include "utils/threaded_loop.h"
#include <fstream>

#define NUMCHANNELS 8
#define WINSIZE 256
#define WININC 64

class MetaClassif : public MenuUser
{
public:
    MetaClassif();
    ~MetaClassif() override;

};

#endif // METACLASSIF_H