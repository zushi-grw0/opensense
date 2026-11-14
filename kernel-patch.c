// clang-format off
#include "opensense.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
// clang-format on
#define SYS_READ 3
#define SYS_WRITE 4
#define SYS_OPEN 5
#define SYS_CLOSE 6
#define SYS_KEXEC 11
#define SYS_KILL 37
#define SYS_GETPID 20
#define SYS_IOCTL 54
#define SYS_MKDIR 136
#define SYS_CLOCKGETTIME 232
#define SYS_NANOSLEEP 240
#define SYS_DLSYM 591
#define SYS_LOAD_PRX 594
#define O_RDONLY_ 0
#define O_WRONLY_ 1
#define O_CREAT_ 0x0200
#define O_TRUNC_ 0x0400
#define CLOCK_REALTIME_ 0
#define CLOCK_MONOTONIC_ 4
#define PID_PATH "/data/opensense/instance.pid"
#define PID_DIR "/data/opensense"
#define DATA_DIR "/data"

// It’s a libc stub. FreeBSD defines ```errno``` as
// ```(*__error())```,
// so ```__error()``` has to return a pointer to the int. That’s how both reading and assigning errno work.
static int s_dummy_errno;
int *__error(void)
{
    return &s_dummy_errno;
}
// Link stub for dynamic TLS helper
// (m is really a struct tls_index *: module id + TLS offset)
// Nothing here performs a dynamic TLS access
// NULL is never dereferenced
// This exists just for the bare link.
void *__tls_get_addr(void *m)
{
    return NULL;
}
// open(2) returns a fd, negative on failure (the mode should only matter with ```O_CREAT_```)
int os_open(const char *path, int flags, int mode)
{
    return (int)os_syscall(SYS_OPEN, (long)path, flags, mode, 0, 0, 0);
}
// read(2) returns bytes read. 0 at EOF, and negative on failure.
int os_read(int fd, void *buf, size_t count)
{
    return (int)os_syscall(SYS_READ, fd, (long)buf, (long)count, 0, 0, 0);
}
// write(2) returns bytes written. negative on failure.
int os_write(int fd, const void *buf, size_t count)
{
    return (int)os_syscall(SYS_WRITE, fd, (long)buf, (long)count, 0, 0, 0);
}
// close(2) avoid closing it more than once
// as the descriptor number will maybe get reused by the system
int os_close(int fd)
{
    return (int)os_syscall(SYS_CLOSE, fd, 0, 0, 0, 0, 0);
}
// mkdir(2) create a directory. used to make sure the directory exists
int os_mkdir(const char *path, int mode)
{
    return (int)os_syscall(SYS_MKDIR, (long)path, mode, 0, 0, 0, 0);
}
// ioctl(2) something device specific. request is ```u_long``` wide like *BSD's cmd
int os_ioctl(int fd, unsigned long request, void *arg)
{
    return (int)os_syscall(SYS_IOCTL, fd, (long)request, (long)arg, 0, 0, 0);
}

typedef struct
{
    uint32_t pid;
    uint64_t mono_us;
    uint64_t real_us;
} OsInstanceRec;

static uint64_t clock_us(long clock_id)
{
    struct
    {
        int64_t sec;
        int64_t nsec;
    } ts;

    ts.sec = 0;
    ts.nsec = 0;
    os_syscall(SYS_CLOCKGETTIME, clock_id, (long)&ts, 0, 0, 0, 0);
    return (uint64_t)ts.sec * 1000000ull + (uint64_t)ts.nsec / 1000ull;
}

static int record_same_boot(const OsInstanceRec *rec)
{
    uint64_t now_mono = clock_us(CLOCK_MONOTONIC_);
    uint64_t now_real = clock_us(CLOCK_REALTIME_);
    uint64_t predicted, diff;

    if (rec->mono_us > now_mono)
        return 0;
    predicted = rec->real_us + (now_mono - rec->mono_us);
    diff = (predicted > now_real) ? predicted - now_real : now_real - predicted;
    return diff < 120000000ull; // 120 s
}

int os_instance_lock(void)
{
    OsInstanceRec rec;
    uint32_t my_pid;
    long n;
    int fd;
    os_mkdir(DATA_DIR, 0777); // Makes directory if doesn't exist yet...
    os_mkdir(PID_DIR, 0777);
    fd = os_open(PID_PATH, O_RDONLY_, 0);
    if (fd >= 0)
    {
        n = os_read(fd, &rec, sizeof(rec));
        os_close(fd);
    }
    else
        n = -1;

    my_pid = (uint32_t)os_syscall(SYS_GETPID, 0, 0, 0, 0, 0, 0);

    // only kill a different live owner when the record proves same boot...
    // an old 4 byte pid file reads short, so it just gets reclaimed
    if (n == (long)sizeof(rec) && record_same_boot(&rec) &&
        rec.pid != 0 && rec.pid != my_pid)
    {
        if (os_syscall(SYS_KILL, (long)rec.pid, 9 /* SIGKILL */, 0, 0, 0, 0) == 0)
        {
            os_usleep(500000u); // give the old owner a beat to let go of /dev/bt
        }
    }

    rec.pid = my_pid;
    rec.mono_us = clock_us(CLOCK_MONOTONIC_);
    rec.real_us = clock_us(CLOCK_REALTIME_);

    fd = os_open(PID_PATH, O_WRONLY_ | O_CREAT_ | O_TRUNC_, 0666);
    if (fd < 0)
        return -1;
    os_write(fd, &rec, sizeof(rec));
    os_close(fd);

    return 0;
}

long os_kexec(void *func, void *arg, long arg2)
{
    return os_syscall(SYS_KEXEC, (long)func, (long)arg, arg2, 0, 0, 0);
}

int os_usleep(uint32_t usec)
{
    struct
    {
        int64_t sec;
        int64_t nsec;
    } req;

    req.sec = (int64_t)(usec / 1000000u);
    req.nsec = (int64_t)(usec % 1000000u) * 1000;
    return (int)os_syscall(SYS_NANOSLEEP, (long)&req, 0, 0, 0, 0, 0);
}

uint64_t os_time_us(void)
{
    return clock_us(CLOCK_MONOTONIC_);
}

int os_load_prx(const char *path, int *out_handle)
{
    int handle = 0;
    long ret;

    if (!path || !out_handle)
        return -1;

    ret = os_syscall(SYS_LOAD_PRX, (long)path, 0, (long)&handle, 0, 0, 0);

    if (ret >= 0 && handle != 0)
    {
        *out_handle = handle;
        return 0;
    }

    *out_handle = 0;
    return (int)(ret < 0 ? ret : -1);
}

int os_dlsym(int handle, const char *symbol, void **out_addr)
{
    void *addr = NULL;
    long ret;

    if (!symbol || !out_addr)
        return -1;

    ret = os_syscall(SYS_DLSYM, handle, (long)symbol, (long)&addr, 0, 0, 0);
    if (ret >= 0 && addr != NULL)
    {
        *out_addr = addr;
        return 0;
    }

    *out_addr = NULL;
    return (int)(ret < 0 ? ret : -1);
}

// kernel exports

static int s_kernel_ready;

typedef struct
{
    int32_t type;
    int32_t reqId;
    int32_t priority;
    int32_t msgId;
    int32_t targetId;
    int32_t userId;
    int32_t unk1;
    int32_t unk2;
    int32_t appId;
    int32_t errorNum;
    int32_t unk3;
    uint8_t useIconImageUri;
    char message[1024];
    char iconUri[1024];
    char unk[1024];
} OsNotifyRequest;

typedef int (*os_notify_fn)(int, OsNotifyRequest *, size_t, int);

static os_notify_fn s_send_notify;

int os_kernel_init(void)
{
    if (s_kernel_ready)
        return 0;
    // GoldHEN exposes libkernel under the well known dynlib handle 0x2001
    os_dlsym(0x2001, "sceKernelSendNotificationRequest", (void **)&s_send_notify);
    s_kernel_ready = 1;
    return s_send_notify ? 0 : -1;
}

int os_notify(const char *fmt, ...)
{
    OsNotifyRequest req;
    char msg[512];
    va_list ap;

    if (!s_send_notify)
        return -1;

    va_start(ap, fmt);
    vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);

    memset(&req, 0, sizeof(req));
    req.targetId = -1;
    strncpy(req.message, msg, sizeof(req.message) - 1);

    return s_send_notify(0, &req, sizeof(req), 0);
}
