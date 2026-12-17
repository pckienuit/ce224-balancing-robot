#include <errno.h>
#include <stdint.h>
#include <sys/stat.h>
#include <sys/types.h>

#include "stm32f4xx_hal.h"

extern uint8_t end;
extern uint32_t _estack;

static uint8_t *s_heap_end;

void *_sbrk(ptrdiff_t incr)
{
    uint8_t *prev = s_heap_end ? s_heap_end : &end;
    uint8_t *next = prev + incr;

    if (next > (uint8_t *)&_estack - 0x400) {
        errno = ENOMEM;
        return (void *)-1;
    }
    s_heap_end = next;
    return prev;
}

int _write(int fd, char *buf, int len)
{
    (void)fd;
    (void)buf;
    return len;
}

int _read(int fd, char *buf, int len)
{
    (void)fd; (void)buf; (void)len;
    errno = ENOSYS;
    return -1;
}

int _close(int fd) { (void)fd; return -1; }
int _fstat(int fd, struct stat *st) { (void)fd; st->st_mode = S_IFCHR; return 0; }
int _isatty(int fd) { (void)fd; return 1; }
int _lseek(int fd, int off, int whence) { (void)fd; (void)off; (void)whence; return 0; }
int _kill(int pid, int sig) { (void)pid; (void)sig; errno = EINVAL; return -1; }
int _getpid(void) { return 1; }
