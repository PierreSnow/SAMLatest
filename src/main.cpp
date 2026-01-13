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
    // Actually, only checks if
    // - exactly one command-line argument was provided
    // - and this argument starts with "99"
    bool calledPostBoot = false;
    if (argc == 2) {
        try {
            calledPostBoot = (argv[1][0] == '9' && argv[1][1] == '9');
        } catch (std::exception&) { }
    }

    SAManager sam;
    sam.run(calledPostBoot);  // Unusual rainbow: black white grey purple blue green yellow orange red brown
    std::cout << "Exit SAM " << sam.returnValue() << std::endl;

    return 0;
}
