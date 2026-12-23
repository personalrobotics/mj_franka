/* dl_bench (bench/pygap/CMakeLists.txt): run libgap_frozen.so's instrument, loaded with dlopen. */
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>

int main(int argc, char **argv) {
  const char *lib = getenv("MJF_GAP_FROZEN");
  void *h = dlopen(lib ? lib : "libgap_frozen.so", RTLD_NOW | RTLD_LOCAL);
  if (!h) {
    fprintf(stderr, "dlopen: %s\n", dlerror());
    return 1;
  }
  int (*frozen_main)(int, char **) = (int (*)(int, char **))dlsym(h, "_Z11frozen_mainiPPc");
  if (!frozen_main) {
    fprintf(stderr, "dlsym: %s\n", dlerror());
    return 1;
  }
  return frozen_main(argc, argv);
}
