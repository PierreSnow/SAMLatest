#include "sam/samanager.h"
#include <malloc.h>
#include <sys/mman.h>

#define MEMORY_POOL (100 * 1024 * 1024) // 100MB

int main(int argc, char** argv)
{
    // Now lock all current and future pages from preventing of being paged
    mlockall(MCL_CURRENT | MCL_FUTURE);
    // Turn off malloc trimming.
    mallopt(M_TRIM_THRESHOLD, -1);
    // Turn off mmap usage.
    mallopt(M_MMAP_MAX, 0);
    void* buf = malloc(MEMORY_POOL);
    free(buf);
    // Check if program was called from Shell script in /etc/init.d/
    bool calledPostBoot = false;
    if (argc == 2) {
        try {
            calledPostBoot = (argv[1][0] == '9' && argv[1][1] == '9');
        } catch (std::exception&) { }
    }

    SAManager sam;
    sam.run(calledPostBoot);
    std::cout << "SAM exited with code : " << sam.returnValue() << std::endl;
    return 0;
}
