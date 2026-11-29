#define _GNU_SOURCE
#include <dlfcn.h>
#include <fcntl.h>
#include <stdarg.h>
#include <string.h>
#include <sys/types.h>
#include <unistd.h>
/* Test-only schedule hook, loaded into the isolated test process only. */
int openat(int dir, const char *name, int flags, ...) {
  static int (*real_openat)(int, const char *, int, ...);
  mode_t mode = 0;
  if (flags & O_CREAT) {
    va_list ap; va_start(ap, flags); mode = va_arg(ap, int); va_end(ap);
  }
  if (!real_openat) *(void **)(&real_openat) = dlsym(RTLD_NEXT, "openat");
  if (!real_openat) _exit(80);
  if (strcmp(name, ".slot.0.tmp") == 0) {
    void (*gate)(void) = 0;
    *(void **)(&gate) = dlsym(RTLD_DEFAULT, "p6_allocator_test_gate");
    if (gate) gate();
  }
  return flags & O_CREAT ? real_openat(dir, name, flags, mode)
                         : real_openat(dir, name, flags);
}
