#ifndef OPENSENSE_H
#define OPENSENSE_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
/*
 * ... Dualsense over Sony's ID's + Thrustmaster pair the kernel
 * ... allowlist knows so the scans have both endpoints of the patch
 */
#define SONY_VID 0x054C
#define DUALSENSE_PID 0x0CE6
#define TM_VID 0x044F
#define TM_PID 0x1000
long os_syscall(long number, long a, long b, long c,
                long d, long e, long f);
int os_open(const char *path, int flags, int mode);
int os_read(int fd, void *buf, size_t count);
int os_write(int fd, const void *buf, size_t count);
int os_close(int fd);
int os_mkdir(const char *path, int mode);
int os_ioctl(int fd, unsigned long request, void *arg);
long os_kexec(void *func, void *arg, long arg2);
int os_usleep(uint32_t usec);
uint64_t os_time_us(void);
int os_instance_lock(void);
int os_load_prx(const char *path, int *out_handle);
int os_dlsym(int handle, const char *symbol, void **out_addr);
int os_kernel_init(void);
int os_notify(const char *fmt, ...);
typedef struct
{
    int restore;

    int used_dynamic;
    int already_patched;
    int detail_code;
    uint32_t pair_count;
    uint32_t offsets[12];
} OsPatchRequest;
int os_patch_apply(int restore, OsPatchRequest *out);
#define OS_BUTTON_SHARE 0x0001u
#define OS_BUTTON_PS 0x010000u
#define OS_BUTTON_TOUCHPAD 0x100000u
int os_vpad_init(void);
int os_vpad_open(void);
void os_vpad_close(void);
int os_vpad_send(const void *pad_data);
int os_vpad_get_rumble(uint8_t *large, uint8_t *small, uint8_t color[3]);
int os_vpad_is_open(void);
int os_bt_init(void);
void os_bt_shutdown(void);
int os_bt_poll(void);
void os_bt_send_rumble(uint8_t large, uint8_t small, const uint8_t color[3]);
bool os_bt_connected(void);
static inline uint32_t os_abs_diff_u8(uint8_t a, uint8_t b)
{
    return (a > b) ? (uint32_t)(a - b) : (uint32_t)(b - a);
}
#endif
