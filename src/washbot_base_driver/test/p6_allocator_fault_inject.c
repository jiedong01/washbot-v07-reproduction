#define _GNU_SOURCE
#include <dlfcn.h>
#include <fcntl.h>
#include <stdarg.h>
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

// Test-only library: scoped by LD_PRELOAD to the isolated helper child.
static int selected(const char *name, unsigned count) {
  const char *wanted = getenv("P6_ALLOC_FAULT_CALL");
  const char *nth = getenv("P6_ALLOC_FAULT_NTH");
  return wanted && nth && strcmp(wanted, name) == 0 && strtoul(nth, NULL, 10) == count;
}
static int error_before(void) {
  const char *mode = getenv("P6_ALLOC_FAULT_MODE");
  return mode && strcmp(mode, "error_before") == 0;
}
static void crash_after(void) {
  const char *mode = getenv("P6_ALLOC_FAULT_MODE");
  if (mode && strcmp(mode, "crash_after") == 0) _exit(91);
}
static int temp_fd = -1, failed_close_fd = -1, temp_synced = 0;
static unsigned temp_close_count = 0;
int openat(int dir, const char *name, int flags, ...) {
  static int (*next)(int, const char *, int, ...);
  mode_t mode = 0;
  if (flags & O_CREAT) { va_list ap; va_start(ap, flags); mode = va_arg(ap, int); va_end(ap); }
  if (!next) *(void **)(&next) = dlsym(RTLD_NEXT, "openat");
  if (!next) _exit(90);
  const int fd = flags & O_CREAT ? next(dir, name, flags, mode) : next(dir, name, flags);
  if (fd >= 0 && fd == failed_close_fd) failed_close_fd = -1; // descriptor was reused legitimately
  if (fd >= 0 && (!strcmp(name, ".slot.0.tmp") || !strcmp(name, ".slot.1.tmp"))) {
    temp_fd = fd;
    temp_synced = 0;
  }
  return fd;
}
int close(int fd) {
  static int (*next)(int);
  if (!next) *(void **)(&next) = dlsym(RTLD_NEXT, "close");
  if (!next) _exit(90);
  if (fd == failed_close_fd) { (void)write(2, "P6_TEST_DOUBLE_CLOSE\n", sizeof("P6_TEST_DOUBLE_CLOSE\n") - 1); _exit(93); }
  if (fd == temp_fd) {
    temp_fd = -1;
    const int hit = selected("close", ++temp_close_count);
    const int was_synced = temp_synced;
    int rc = next(fd);  // real close always happens before the injected error
    const char *mode = getenv("P6_ALLOC_FAULT_MODE");
    if (hit && rc == 0 && mode && !strcmp(mode, "error_after")) {
      if (!was_synced) _exit(94);
      failed_close_fd = fd;
      (void)write(2, "P6_TEST_CLOSE_EIO_AFTER_REAL_CLOSE\n", sizeof("P6_TEST_CLOSE_EIO_AFTER_REAL_CLOSE\n") - 1);
      errno = EIO;
      return -1;
    }
    return rc;
  }
  return next(fd);
}
int fsync(int fd) {
  static int (*next)(int);
  static unsigned count;
  if (!next) *(void **)(&next) = dlsym(RTLD_NEXT, "fsync");
  if (!next) _exit(90);
  const int hit = selected("fsync", ++count);
  if (hit && error_before()) { errno = EIO; return -1; }
  int rc = next(fd);
  if (rc == 0 && fd == temp_fd) temp_synced = 1;
  if (hit && rc == 0) crash_after();
  return rc;
}
int renameat(int olddir, const char *oldname, int newdir, const char *newname) {
  static int (*next)(int, const char *, int, const char *);
  static unsigned count;
  if (!next) *(void **)(&next) = dlsym(RTLD_NEXT, "renameat");
  if (!next) _exit(90);
  const int hit = selected("renameat", ++count);
  if (hit && error_before()) { errno = EIO; return -1; }
  int rc = next(olddir, oldname, newdir, newname);
  if (hit && rc == 0) crash_after();
  return rc;
}
