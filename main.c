#include "opensense.h"
#include <orbis/_types/pad.h>
#include <stdio.h>
#include <string.h>
#define BT_RETRY_US 5000000ull
#define BT_GAP_SOFT_US 5000000ull
#define BT_GAP_HARD_US 20000000ull
#define BT_POLL_TIMEOUT_MS 4
#define RUMBLE_POLL_US 40000ull  // 25hz rumble poll

typedef struct
{
       uint32_t size;
       uint32_t type;
       uint32_t flags;
       uint32_t reserved;
} OsVpadParam;
typedef int (*os_pad_init_fn)(void);
typedef int (*os_pad_mbus_init_fn)(void);
typedef int (*os_pad_privilege_fn)(int);
typedef int (*os_pad_set_connection_fn)(int handle, int connection);
typedef int (*os_pad_add_device_fn)(const OsVpadParam *param, int *out_handle);
typedef int (*os_pad_insert_fn)(int handle, const void *data);
typedef int (*os_pad_delete_fn)(int handle);
typedef int (*os_pad_get_setting_fn)(int handle, void *setting);
typedef int (*os_mbus_init_fn)(void);
static int s_h_mbus;
static int s_h_pad;
static os_pad_init_fn s_pad_init;
static os_pad_mbus_init_fn s_pad_mbus_init;
static os_pad_privilege_fn s_pad_privilege;
static os_pad_set_connection_fn s_pad_set_connection;
static os_pad_add_device_fn s_pad_add_device;
static os_pad_insert_fn s_pad_insert;
static os_pad_delete_fn s_pad_delete;
static os_pad_get_setting_fn s_pad_get_setting;
static os_mbus_init_fn s_mbus_init;
static int s_vpad_handle = -1;
static uint64_t s_last_send_us;
static uint32_t s_last_buttons;
static uint8_t s_last_lx;
static uint8_t s_last_ly;
static uint8_t s_last_rx;
static uint8_t s_last_ry;
static uint8_t s_last_l2;
static uint8_t s_last_r2;
static bool s_ps_pulsed_once;

static int load_prx(const char *name, int *out_handle)
/*
 * ```load_prx``` loads a Playstation 4 system module into the process right?
 * thennnn it gives back a handle you can pull functions from for later...
 */
{
    char path[256];
    int handle = 0;
    // Looks for pull path ```/system/common/lib/libScePad.sprx```
    // If that fails then it uses the bare name libScePad.sprx
    snprintf(path, sizeof(path), "/system/common/lib/%s", name);
    if (os_load_prx(path, &handle) == 0 && handle != 0)
    {
        *out_handle = handle;
        return 0;
    }
    if (os_load_prx(name, &handle) == 0 && handle != 0)
    {
        *out_handle = handle;
        return 0;
    }
    // -1 if both fail :[
    return -1;
}

static void *resolve(int handle, const char *symbol)
{
    void *addr = NULL;
    os_dlsym(handle, symbol, &addr);
    return addr;
}

static int load_mbus(void)
{
    // If already loaded once... skip it
    if(s_h_mbus)
        return 0;
    if (load_prx("libSceMbus.sprx", &s_h_mbus) != 0)
        return -1;
    s_mbus_init = (os_mbus_init_fn)resolve(s_h_mbus, "sceMbusInit");
    if(s_mbus_init)
        s_mbus_init();
    return 0;
}

int os_vpad_init(void)
{
    if(s_h_pad)
        return (s_pad_add_device && s_pad_insert) ? 0 : -1; // 0 = good... -1 = half failed/failed
    if (load_mbus() != 0)
        return -1; // Mbus needs to exist and be initialized first
    if(load_prx("libScePad.sprx", &s_h_pad) != 0)
        return -1;
    // gaw these sce names....! ARE LONG AS .....
    s_pad_init  = (os_pad_init_fn)resolve(s_h_pad, "scePadInit");
    s_pad_mbus_init = (os_pad_mbus_init_fn)resolve(s_h_pad, "scePadMbusInit");
    s_pad_privilege = (os_pad_privilege_fn)resolve(s_h_pad, "scePadSetProcessPrivilege");
    s_pad_set_connection = (os_pad_set_connection_fn)resolve(s_h_pad, "scePadSetConnection");
    s_pad_add_device = (os_pad_add_device_fn)resolve(s_h_pad, "scePadVirtualDeviceAddDevice");
    s_pad_insert = (os_pad_insert_fn)resolve(s_h_pad, "scePadVirtualDeviceInsertData");
    s_pad_delete = (os_pad_delete_fn)resolve(s_h_pad, "scePadVirtualDeviceDeleteDevice");
    s_pad_get_setting = (os_pad_get_setting_fn)resolve(s_h_pad, "scePadVirtualDeviceGetRemoteSetting");
    if (s_pad_init)
        s_pad_init();
    if (s_pad_mbus_init)
        s_pad_mbus_init();
    // ```s_pad_privilege``` is interesting... This tells libScePad this process
    // Should be allowed to use virtual devices. This won't work without it
    if (s_pad_privilege)
        s_pad_privilege(1);
    if (!s_pad_add_device || !s_pad_insert)
        return -1;
    return 0;
}

static int insert(const OrbisPadData *data)
{
    if(s_vpad_handle < 0 || !s_pad_insert)
        return -1;
    return s_pad_insert(s_vpad_handle, data);
}


static void pulse_ps_button(void)
// This whole thing fake press and release
// When the first virtual pad open.
// Tells the console pad is alive [woohooo]
{
    OrbisPadData pulse;
    memset(&pulse, 0, sizeof(pulse));
    // 128 just means stick center
    pulse.leftStick.x = 128;
    pulse.leftStick.y = 128;
    pulse.rightStick.x = 128;
    pulse.rightStick.y = 128;
    pulse.connected = 1;
    pulse.count = 1;
    pulse.buttons = OS_BUTTON_PS;
    pulse.timestamp = os_time_us();
    insert(&pulse);
    os_usleep(120000); // 120 ms. sleep gap...
    pulse.buttons = 0;
    pulse.timestamp = os_time_us();
    insert(&pulse);
    s_last_buttons = 0;
    s_last_send_us = pulse.timestamp;
}

int os_vpad_open(void)
{
    OsVpadParam param;
    int handle = -1;
    int rc;
    if(s_vpad_handle >= 0)
        return 0;
    if(os_vpad_init() != 0)
        return -1;
    memset(&param, 0, sizeof(param)); // zero everything.
    param.size = sizeof(param); // handshake bros..
    param.type = 1; // 1 means Dualshock 4
    rc = s_pad_add_device(&param, &handle);
    if(rc < 0 || handle < 0)
        return rc < 0 ? rc : -1;
    s_vpad_handle = handle;
    // connection type 1 is bluetooth
    if (s_pad_set_connection)
        s_pad_set_connection(handle, 1);
    if(!s_ps_pulsed_once)
    {
        s_ps_pulsed_once = true;
        pulse_ps_button();
    }
    return 0;
}

void os_vpad_close(void)
{
    if (s_vpad_handle < 0) // Nothing open.. has nothing to do...
        return;
    if(s_pad_set_connection)
        s_pad_set_connection(s_vpad_handle, 0);
    // Unregister reach the pad bus before delete
    os_usleep(30000); // 30 ms
    if(s_pad_delete)
        s_pad_delete(s_vpad_handle);
    s_vpad_handle = -1; // reset.
}

int os_vpad_send(const void *pad_data)
{
    const OrbisPadData *data = pad_data;
    OrbisPadData copy;
    uint64_t now;
    if (!data)
        return -1;
    if (s_vpad_handle < 0 || !s_pad_insert)
        return -1;
    now = os_time_us();
    if (data->buttons == s_last_buttons && // ```data->buttons == .....``` this is a button bitmap byte for byte for our last frame we sent
        // ```leftStick.x/y.``` <= 1 = sticks moved by at most 1 sensor tick
        // ```rightStick.x/y.``` <= 1 = the same thing i explained at ```leftStick.x/y.```
           os_abs_diff_u8(data->leftStick.x, s_last_lx) <= 1 &&
           os_abs_diff_u8(data->leftStick.y, s_last_ly) <= 1 &&
           os_abs_diff_u8(data->rightStick.x, s_last_rx) <= 1 &&
           os_abs_diff_u8(data->rightStick.y, s_last_ry) <= 1 &&
           os_abs_diff_u8(data->analogButtons.l2, s_last_l2) <= 2 &&
           os_abs_diff_u8(data->analogButtons.r2, s_last_r2) <= 2)
    {
        if (now - s_last_send_us < 20000ull)
            return 0;
    }

    copy = *data;
    copy.connected = 1;
    copy.timestamp = now;
   // ```count``` tracks the number of samples in this
   // packet, not the frame count.
   // Oh yeah, OneFamily sets it to 1 every frame... [vpad.c:393]
   // So if I keep incrementing it, it'll just keep growing
   // until it eventually wraps around. [emmm... thats ```copy.count++```]
    copy.count = 1;
    s_last_buttons = copy.buttons;
    s_last_lx = copy.leftStick.x;
    s_last_ly = copy.leftStick.y;
    s_last_rx = copy.rightStick.x;
    s_last_ry = copy.rightStick.y;
    s_last_l2 = copy.analogButtons.l2;
    s_last_r2 = copy.analogButtons.r2;
    s_last_send_us = now;
    return insert(&copy);
}

int os_vpad_get_rumble(uint8_t *large, uint8_t *small, uint8_t color[3])
{
    uint8_t setting[128];
    int rc;
    if(!large || !small || !color)
        return -1;
    if (s_vpad_handle < 0 || !s_pad_get_setting)
        return -1;
    memset(setting, 0, sizeof(setting));
    rc = s_pad_get_setting(s_vpad_handle, setting);
    if (rc != 0)
        return -1;
    *large = setting[3];
    *small = setting[4];
    color[0] = setting[5];
    color[1] = setting[6];
    color[2] = setting[7];
    return 0;
}

int os_vpad_is_open(void)
{
    return s_vpad_handle >= 0;
}

#define BT_IOCTL_REGISTER 0x8004622Bul // 0x2B: Put this on the bluetooth event listener
#define BT_IOCTL_UNREGISTER 0x8004622Cul // 0x2C: Take me off of this
#define BT_IOCTL_GET_REPORT 0x80206233ul // 0x33: Fetch input report
#define BT_IOCTL_SEND_REPORT 0x80206232ul // 0x32: push a report TO the pad [rumble, leds]
#define BT_EVENT_FIRST 0x18
#define BT_EVENT_LAST 0x20
typedef struct
{
    uint64_t ident;
    short filter;
    uint16_t flags;
    uint32_t fflags;
    long data;
    void *udata;
} OsKevent; // freebsd kevent

typedef struct
{
    uint64_t address;
    void *buffer;
    uint64_t capacity;
    uint64_t reserved;
} OsBtReportReq;

typedef struct
{
    uint64_t address;
    void *buffer;
    uint64_t size;
    uint64_t report_id;
} OsBtSendReq;

typedef struct
{
    uint16_t vendor;
    uint16_t product;
} OsBtDeviceId;
static int s_bt_fd = -1;
static int s_bt_kq = -1;
static bool s_bt_registered;
static bool s_bt_connected;
static uint64_t s_bt_address;
static uint64_t s_last_input_us;
static bool s_gap_neutral;
static uint8_t s_rumble_seq;
static bool s_output_ready;
static bool s_output_force;

static void ds_decode_common(const uint8_t *data, size_t len)
{
    // nibble 0 thru 7 clockwise.. 8 means nothing pressed
    static const uint32_t dpad_map[9] =
    {
        ORBIS_PAD_BUTTON_UP,
        ORBIS_PAD_BUTTON_UP | ORBIS_PAD_BUTTON_RIGHT,
        ORBIS_PAD_BUTTON_RIGHT,
        ORBIS_PAD_BUTTON_DOWN | ORBIS_PAD_BUTTON_RIGHT,
        ORBIS_PAD_BUTTON_DOWN,
        ORBIS_PAD_BUTTON_DOWN | ORBIS_PAD_BUTTON_LEFT,
        ORBIS_PAD_BUTTON_LEFT,
        ORBIS_PAD_BUTTON_UP | ORBIS_PAD_BUTTON_LEFT,
        0
    };
    unsigned direction;
    OrbisPadData pad;
    if (!data || len < 10)
        return;
    direction = data[7] & 0x0F;
    if (direction > 8)
        return;
    memset(&pad, 0, sizeof(pad));
    pad.leftStick.x = data[0];
    pad.leftStick.y = data[1];
    pad.rightStick.x = data[2];
    pad.rightStick.y = data[3];
    pad.analogButtons.l2 = data[4];
    pad.analogButtons.r2 = data[5];
    pad.buttons = dpad_map[direction];
    if (data[7] & 0x10) pad.buttons |= ORBIS_PAD_BUTTON_SQUARE;
    if (data[7] & 0x20) pad.buttons |= ORBIS_PAD_BUTTON_CROSS;
    if (data[7] & 0x40) pad.buttons |= ORBIS_PAD_BUTTON_CIRCLE;
    if (data[7] & 0x80) pad.buttons |= ORBIS_PAD_BUTTON_TRIANGLE;
    if (data[8] & 0x01) pad.buttons |= ORBIS_PAD_BUTTON_L1;
    if (data[8] & 0x02) pad.buttons |= ORBIS_PAD_BUTTON_R1;
    if (data[8] & 0x04) pad.buttons |= ORBIS_PAD_BUTTON_L2;
    if (data[8] & 0x08) pad.buttons |= ORBIS_PAD_BUTTON_R2;
    if (data[8] & 0x10) pad.buttons |= OS_BUTTON_SHARE;
    if (data[8] & 0x20) pad.buttons |= ORBIS_PAD_BUTTON_OPTIONS;
    if (data[8] & 0x40) pad.buttons |= ORBIS_PAD_BUTTON_L3;
    if (data[8] & 0x80) pad.buttons |= ORBIS_PAD_BUTTON_R3;
    if (data[9] & 0x01) pad.buttons |= OS_BUTTON_PS;
    if (data[9] & 0x02) pad.buttons |= OS_BUTTON_TOUCHPAD;
    if ((pad.buttons & (OS_BUTTON_SHARE | ORBIS_PAD_BUTTON_OPTIONS)) ==
        (OS_BUTTON_SHARE | ORBIS_PAD_BUTTON_OPTIONS))
    {
        pad.buttons &= ~(OS_BUTTON_SHARE | ORBIS_PAD_BUTTON_OPTIONS);
        pad.buttons |= OS_BUTTON_TOUCHPAD;
    }
    if ((pad.buttons & (OS_BUTTON_SHARE | ORBIS_PAD_BUTTON_DOWN)) ==
        (OS_BUTTON_SHARE | ORBIS_PAD_BUTTON_DOWN))
    {
        pad.buttons &= ~(OS_BUTTON_SHARE | ORBIS_PAD_BUTTON_DOWN);
        pad.buttons |= OS_BUTTON_PS;
    }
    if (!os_vpad_is_open())
        os_vpad_open();

    os_vpad_send(&pad);
}

// crc32 (https://github.com/torvalds/linux/blob/master/drivers/hid/hid-playstation.c)
static uint32_t crc_byte(uint32_t crc, uint8_t value)
{
    crc ^= value; // ??? i think this folds the byte into low 8 bits?
    for (unsigned i = 0; i < 8; i++)
        crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    return crc;
}

static uint32_t crc32_prefix(uint8_t prefix, const uint8_t *data, size_t len)
{
    uint32_t crc = crc_byte(0xFFFFFFFFu, prefix); // This seeds with 0xFFFFFFFF and then fold prefix in first

    for (size_t i = 0; i < len; i++)
        crc = crc_byte(crc, data[i]); // then the report body

    return ~crc; // final
}

static void handle_report(const uint8_t *report, size_t length)
{
    uint8_t simple[10];
    const uint8_t *data;
    size_t data_len;
    if(!report)
        return;
    if(length == 78 && report[0] == 0x31)
    {
        // The crc travels little endian in the last four bytes
        uint32_t expected = (uint32_t)report[74] |
            ((uint32_t)report[75] << 8) |
            ((uint32_t)report[76] << 16) |
            ((uint32_t)report[77] << 24);
        uint32_t computed = crc32_prefix(0xA1, report, 74);

        if (expected != computed)
            return;
        data = report + 2;
        data_len = 76;
    }

    else if (length == 10 && report[0] == 0x01)
    {
        memset(simple, 0, sizeof(simple));
        for (unsigned i = 0; i < 4; i++)
            simple[i] = report[i + 1];
        simple[4] = report[8];
        simple[5] = report[9];
        simple[7] = report[5];
        simple[8] = report[6];
        simple[9] = report[7] & 3;
        data = simple;
        data_len = sizeof(simple);
    }
    else
        return;
    if ((data[7] & 0x0F) > 8)
        return;

    if (!s_bt_connected)
    {
        s_bt_connected = true;
        s_output_ready = false;
        s_output_force = true;
    }

    s_last_input_us = os_time_us();
    s_gap_neutral = false;

    ds_decode_common(data, data_len);
}

static void close_transport(void)
{
    if (s_bt_kq >= 0)
    {
        os_close(s_bt_kq);
        s_bt_kq = -1;
    }
    if (s_bt_fd >= 0)
    {
        os_close(s_bt_fd);
        s_bt_fd = -1;
    }
}

int os_bt_init(void)
{
    OsKevent change;
    OsBtDeviceId device;
    // report types 0x18 thru 0x20... 9 bits needs a 8 byte write
    uint64_t mask = 0x1FF000000ull;
    long rc;
    // Opens the bluetooth driver
    // Also 2 means O_RDWR
    s_bt_fd = os_open("/dev/bt", 2, 0);
    if (s_bt_fd < 0)
        return -1; // no file means no pad [give up for now.....]
    // 362 is kqueue syscall
    s_bt_kq = (int)os_syscall(362, 0, 0, 0, 0, 0, 0);
    if (s_bt_kq < 0)
    {
        close_transport(); // fd already opened so put it down
        return -1;
    }
    memset(&change, 0, sizeof(change));
    change.ident = (uint64_t)s_bt_fd;
    change.filter = -1; // EVFILT_READ
    change.flags = 1; // EV_ADD
    rc = os_syscall(363, s_bt_kq, (long)&change, 1, 0, 0, 0); // kevent
    if (rc != 0)
    {
        close_transport();
        return -1;
    }

    rc = os_write(s_bt_fd, &mask, sizeof(mask));
    if (rc != (long)sizeof(mask))
    {
        close_transport();
        return -1;
    }

    // let the DualSense vid/pid through the kernel bthid allowlist
    if (os_patch_apply(0, NULL) != 0)
    {
        close_transport();
        return -1;
    }

    device.vendor = SONY_VID;
    device.product = DUALSENSE_PID;
    rc = os_ioctl(s_bt_fd, BT_IOCTL_REGISTER, &device);
    if (rc != 0)
    {
        // undo the allowlist patch before leaving
        os_patch_apply(1, NULL);
        close_transport();
        return -1;
    }

    s_bt_registered = true;
    return 0;
}
void os_bt_shutdown(void)
{
    OsBtDeviceId device;

    if (s_bt_fd < 0 && !s_bt_registered)
        return;

    s_bt_registered = false;

    if (s_bt_fd >= 0)
    {
        device.vendor = SONY_VID;
        device.product = DUALSENSE_PID;
        os_ioctl(s_bt_fd, BT_IOCTL_UNREGISTER, &device);
    }

    // Kernel allowlist should be stock...
    os_patch_apply(1, NULL);

    if (s_bt_connected)
    {
        s_bt_connected = false;
        os_vpad_close();
    }

    close_transport();
}

int os_bt_poll(void)
{
    OsKevent event;
    struct
    {
        long sec;
        long nsec;
    } timeout;
    uint8_t buffer[256];
    int processed = 0;
    while (s_bt_fd >= 0 && s_bt_kq >= 0 && processed < 32)
    {
        timeout.sec = 0;
        timeout.nsec = BT_POLL_TIMEOUT_MS * 1000000L; // the 4 ms wait itself

        long ready = os_syscall(363, s_bt_kq, 0, 0, (long)&event, 1, (long)&timeout); // kevent
        if (ready <= 0)
        {
            if (processed == 0 && s_bt_connected)
            {
                uint64_t gap = os_time_us() - s_last_input_us;

                if (gap > BT_GAP_SOFT_US && !s_gap_neutral)
                {
                    OrbisPadData blank;

                    memset(&blank, 0, sizeof(blank));
                    blank.leftStick.x = 128;
                    blank.leftStick.y = 128;
                    blank.rightStick.x = 128;
                    blank.rightStick.y = 128;

                    s_gap_neutral = true;
                    os_vpad_send(&blank);
                }
                if (gap > BT_GAP_HARD_US)
                {
                    s_bt_connected = false;
                    s_bt_address = 0;
                    os_vpad_close();
                }
            }
            break;
        }

        long count = os_read(s_bt_fd, buffer, sizeof(buffer));
        if (count <= 0 || count > (long)sizeof(buffer))
            break;
        // 16 bytes each record... first byte is the event type
        // next 7 are padding... the address sits at offset 8
        for (long pos = 0; pos + 16 <= count; pos += 16)
        {
            uint8_t ev_type = buffer[pos];
            uint64_t address = 0;
            OsBtReportReq req;
            uint8_t report[80];
            long result;

            if (ev_type < BT_EVENT_FIRST || ev_type > BT_EVENT_LAST)
                continue;

            for (unsigned i = 0; i < 8; i++)
                address |= ((uint64_t)buffer[pos + 8 + i]) << (8 * i);

            memset(&req, 0, sizeof(req));
            req.address = address;
            req.buffer = report;
            req.capacity = sizeof(report);

            result = os_ioctl(s_bt_fd, BT_IOCTL_GET_REPORT, &req);

            // The kernel returns [len][0x1f] followed by the report body
            // Since len include these 2 bytes... must equal to body length + 2
            if (result >= 2 && result <= (long)sizeof(report) &&
                (long)report[0] + 2 == result && report[1] == 0x1F)
            {
                s_bt_address = address;
                handle_report(report + 2, (size_t)(result - 2));
            }
        }

        processed++;
    }

    return processed != 0;
}

static void bt_send_output(uint8_t *out)
{
    OsBtSendReq req;
    uint32_t crc;

    crc = crc32_prefix(0xA2, out, 74);
    for (unsigned i = 0; i < 4; i++)
        out[74 + i] = crc >> (8 * i);

    memset(&req, 0, sizeof(req));
    req.address = s_bt_address;
    req.buffer = out;
    req.size = 78;
    req.report_id = 0x31;
    os_ioctl(s_bt_fd, BT_IOCTL_SEND_REPORT, &req);
}

void os_bt_send_rumble(uint8_t large, uint8_t small, const uint8_t color[3])
{
    uint8_t out[78];
    if (s_bt_fd < 0 || !s_bt_connected || !s_bt_address)
        return;
    if (!s_output_ready)
    {
        memset(out, 0, sizeof(out));
        out[0] = 0x31;
        out[1] = (s_rumble_seq++ & 0x0F) << 4;
        out[2] = 0x10;
        out[41] = 0x02;
        out[44] = 0x02;
        bt_send_output(out);
        s_output_ready = true;
    }
    memset(out, 0, sizeof(out));
    out[0] = 0x31;
    // count raised each send so repeat frames never read as copies!
    out[1] = (s_rumble_seq++ & 0x0F) << 4;
    out[2] = 0x10; // dualshock output tag
    out[3] = 0x03; // haptics select and compatible vibration
    out[4] = 0x14; // lightbar and player indicator
    out[5] = small; // right motor
    out[6] = large; // left motor
    out[46] = 0x04; // player leds
    if (color)
    {
        out[47] = color[0] > 63 ? 255 : (uint8_t)(color[0] * 4);
        out[48] = color[1] > 63 ? 255 : (uint8_t)(color[1] * 4);
        out[49] = color[2] > 63 ? 255 : (uint8_t)(color[2] * 4);
    }
    else
    {
        out[47] = 0;
        out[48] = 112;
        out[49] = 209;
    }
    bt_send_output(out);
}

bool os_bt_connected(void)
{
    return s_bt_connected;
}

int main(void)
{
    static uint8_t last_large;
    static uint8_t last_small;
    static uint8_t last_color[3];
    static uint64_t last_rumble_us;
    static uint64_t last_rumble_check_us;
    uint64_t last_bt_attempt;
    bool bt_ok;

    os_kernel_init();
    os_instance_lock();

    if (os_vpad_init() != 0)
        os_notify("opensense: virtual pad init failed [!!!]");

    bt_ok = os_bt_init() == 0;
    if (bt_ok)
        os_notify("opensense: bluetooth ready!");
    else
        os_notify("opensense: turn on bluetooth");
    last_bt_attempt = os_time_us();

    for (;;)
    {
        uint64_t now = os_time_us();

        if (bt_ok)
            os_bt_poll();
        else
        {
            if (now - last_bt_attempt >= BT_RETRY_US)
            {
                last_bt_attempt = now;
                bt_ok = os_bt_init() == 0;
                if (bt_ok)
                    os_notify("opensense: bluetooth ready!");
            }
            os_usleep(BT_POLL_TIMEOUT_MS * 1000u);
        }

        if (now - last_rumble_check_us >= RUMBLE_POLL_US)
        {
            uint8_t large = 0;
            uint8_t small = 0;
            uint8_t color[3] = {0, 0, 0};

            last_rumble_check_us = now;

            if (os_vpad_get_rumble(&large, &small, color) == 0)
            {
                bool changed = s_output_force ||
                    (large != last_large) ||
                    (small != last_small) ||
                    (color[0] != last_color[0]) ||
                    (color[1] != last_color[1]) ||
                    (color[2] != last_color[2]);

                if (changed || ((large || small) && now - last_rumble_us >= 100000ull))
                {
                    last_large = large;
                    last_small = small;
                    last_color[0] = color[0];
                    last_color[1] = color[1];
                    last_color[2] = color[2];
                    last_rumble_us = now;

                    if (os_bt_connected())
                    {
                        os_bt_send_rumble(large, small, color);
                        s_output_force = false;
                    }
                }
            }
        }
    }
}
