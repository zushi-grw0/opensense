#include "opensense.h"
#include <orbis/_types/pad.h>
#include <stdio.h>
#include <string.h>
#define BT_RETRY_US 5000000ull
#define BT_GAP_SOFT_US 5000000ull
#define BT_GAP_HARD_US 20000000ull
#define BT_POLL_TIMEOUT_MS 4
#define RUMBLE_POLL_US 20000ull // 50hz rumble poll
#define PS_PULSE_US 120000ull
#define OUTPUT_REARM_US 500000ull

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
static uint8_t s_last_touch_fingers;
static uint8_t s_last_touch_id[ORBIS_PAD_MAX_TOUCH_NUM];
static uint16_t s_last_touch_x[ORBIS_PAD_MAX_TOUCH_NUM];
static uint16_t s_last_touch_y[ORBIS_PAD_MAX_TOUCH_NUM];
static bool s_ps_pulsed_once;
static bool s_ps_press_active;
static uint64_t s_ps_release_us;
#ifdef DEBUG
static bool s_dbg_vpad_add;
static bool s_dbg_insert;
static bool s_dbg_rumble;
static bool s_dbg_crc;
static bool s_dbg_get;
static bool s_dbg_envelope;
static bool s_dbg_output;
static bool s_dbg_retry;
static bool s_dbg_bt_open;
static bool s_dbg_bt_kqueue;
static bool s_dbg_bt_kevent;
static bool s_dbg_bt_mask;
static bool s_dbg_bt_patch;
static bool s_dbg_bt_register;
#endif

/*
 * loads a ps4 system module into the process,
 * then gives back a handle you can pull functions from later
 */
static int
load_prx(const char *name, int *out_handle)
{
    char path[256];
    int handle = 0;

    // try the full system path first, then the bare module name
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
    // -1 if both paths fail
    dbg("prx load failed %s", name);
    return -1;
}

static void *
resolve(int handle, const char *symbol)
{
    void *addr = NULL;

    os_dlsym(handle, symbol, &addr);
    if (!addr)
        dbg("dlsym missing %s", symbol);
    return addr;
}

static int
load_mbus(void)
{
    // already loaded once? skip it
    if (s_h_mbus)
        return 0;
    if (load_prx("libSceMbus.sprx", &s_h_mbus) != 0)
    {
        return -1;
    }
    s_mbus_init = (os_mbus_init_fn)resolve(s_h_mbus, "sceMbusInit");
    if (s_mbus_init)
        s_mbus_init();
    return 0;
}

int
os_vpad_init(void)
{
    if (s_h_pad)
        return (s_pad_add_device && s_pad_insert) ? 0 : -1; // 0 = good, -1 = export missing
    if (load_mbus() != 0)
    {
        return -1; // mbus needs to be initialized first
    }
    if (load_prx("libScePad.sprx", &s_h_pad) != 0)
    {
        return -1;
    }
    // these sce names are long as hell
    s_pad_init = (os_pad_init_fn)resolve(s_h_pad, "scePadInit");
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
    // this tells libScePad the process is allowed to use virtual devices,
    // without it, nothing works
    if (s_pad_privilege)
    {
        int priv_rc = s_pad_privilege(1);

        if (priv_rc != 0)
            dbg("vpad privilege rc=%d", priv_rc);
    }
    if (!s_pad_add_device || !s_pad_insert)
    {
        return -1;
    }
    return 0;
}

static int
insert(const OrbisPadData *data)
{
    int rc;

    if (s_vpad_handle < 0 || !s_pad_insert)
        return -1;
    rc = s_pad_insert(s_vpad_handle, data);
    if (rc != 0)
        DBG_ONCE(s_dbg_insert, "vpad insert rc=%d", rc);
    return rc;
}

static void
init_pad_frame(OrbisPadData *pulse)
{
    memset(pulse, 0, sizeof(*pulse));
    pulse->leftStick.x = 128;
    pulse->leftStick.y = 128;
    pulse->rightStick.x = 128;
    pulse->rightStick.y = 128;
    pulse->quat.w = 1.0f;
    pulse->acell.y = -1.0f;
    pulse->connected = 1;
    pulse->count = 1;
}

static void
pulse_ps_button(void)
{
    OrbisPadData pulse;

    init_pad_frame(&pulse);
    pulse.buttons = OS_BUTTON_PS;
    pulse.timestamp = os_time_us();
    insert(&pulse);
    s_ps_press_active = true;
    s_ps_release_us = pulse.timestamp + PS_PULSE_US;
    s_last_buttons = 0;
    s_last_send_us = pulse.timestamp;
}

void
os_vpad_pump(void)
{
    OrbisPadData pulse;
    uint64_t now;

    if (!s_ps_press_active)
        return;
    now = os_time_us();
    if (now < s_ps_release_us)
        return;
    init_pad_frame(&pulse);
    pulse.timestamp = now;
    insert(&pulse);
    s_ps_press_active = false;
    s_last_buttons = 0;
    s_last_send_us = now;
}

int
os_vpad_open(void)
{
    OsVpadParam param;
    int handle = -1;
    int rc;

    if (s_vpad_handle >= 0)
        return 0;
    if (os_vpad_init() != 0)
    {
        return -1;
    }
    memset(&param, 0, sizeof(param)); // zero everything
    param.size = sizeof(param); // size handshake, libScePad wants it
    param.type = 1; // 1 means dualshock 4
    rc = s_pad_add_device(&param, &handle);
    if (rc < 0 || handle < 0)
    {
        DBG_ONCE(s_dbg_vpad_add, "vpad add rc=%d handle=%d", rc, handle);
        return rc < 0 ? rc : -1;
    }
    s_vpad_handle = handle;
    // connection type 1 is bluetooth
    if (s_pad_set_connection)
        s_pad_set_connection(handle, 1);
    if (!s_ps_pulsed_once)
    {
        s_ps_pulsed_once = true;
        pulse_ps_button();
    }
    return 0;
}

void
os_vpad_close(void)
{
    if (s_vpad_handle < 0) // nothing open, nothing to do
        return;
    if (s_pad_set_connection)
        s_pad_set_connection(s_vpad_handle, 0);
    // let the pad bus see it disconnect before delete
    os_usleep(30000); // 30 ms
    if (s_pad_delete)
        s_pad_delete(s_vpad_handle);
    s_vpad_handle = -1; // reset
    s_ps_pulsed_once = false;
    s_ps_press_active = false;
}

static bool
os_touch_unchanged(const OrbisPadData *data)
{
    if (data->touch.fingers != s_last_touch_fingers)
        return false;
    for (unsigned i = 0; i < ORBIS_PAD_MAX_TOUCH_NUM; i++)
    {
        if (data->touch.touch[i].finger != s_last_touch_id[i] ||
            data->touch.touch[i].x != s_last_touch_x[i] ||
            data->touch.touch[i].y != s_last_touch_y[i])
            return false;
    }
    return true;
}

static int
os_vpad_send_at(const void *pad_data, uint64_t now)
{
    const OrbisPadData *data = pad_data;
    OrbisPadData copy;

    if (!data)
        return -1;
    if (s_vpad_handle < 0 || !s_pad_insert)
        return -1;
    // caller timestamp avoids a second clock syscall per report
    // buttons must match byte for byte, sticks can drift by 1 tick,
    // triggers by 2, and touch has to be exactly unchanged
    if (data->buttons == s_last_buttons &&
        os_abs_diff_u8(data->leftStick.x, s_last_lx) <= 1 &&
        os_abs_diff_u8(data->leftStick.y, s_last_ly) <= 1 &&
        os_abs_diff_u8(data->rightStick.x, s_last_rx) <= 1 &&
        os_abs_diff_u8(data->rightStick.y, s_last_ry) <= 1 &&
        os_abs_diff_u8(data->analogButtons.l2, s_last_l2) <= 2 &&
        os_abs_diff_u8(data->analogButtons.r2, s_last_r2) <= 2 &&
        os_touch_unchanged(data))
    {
        // keep a 20 ms heartbeat even when nothing moved
        if (now - s_last_send_us < 20000ull)
            return 0;
    }

    copy = *data;
    copy.connected = 1;
    copy.timestamp = now;
    // count is the sample count for this packet.
    // OneFamily sets it to 1 every frame [vpad.c:393], so keep it at 1,
    // otherwise it just grows until it wraps
    copy.count = 1;
    copy.quat.w = 1.0f;
    copy.acell.y = -1.0f;
    if ((copy.buttons & ORBIS_PAD_BUTTON_TOUCH_PAD) && copy.touch.fingers == 0)
    {
        copy.touch.fingers = 1;
        copy.touch.touch[0].finger = 0;
        copy.touch.touch[0].x = 960;
        copy.touch.touch[0].y = 470;
    }
    s_last_buttons = copy.buttons;
    s_last_lx = copy.leftStick.x;
    s_last_ly = copy.leftStick.y;
    s_last_rx = copy.rightStick.x;
    s_last_ry = copy.rightStick.y;
    s_last_l2 = copy.analogButtons.l2;
    s_last_r2 = copy.analogButtons.r2;
    s_last_touch_fingers = data->touch.fingers;
    for (unsigned i = 0; i < ORBIS_PAD_MAX_TOUCH_NUM; i++)
    {
        s_last_touch_id[i] = data->touch.touch[i].finger;
        s_last_touch_x[i] = data->touch.touch[i].x;
        s_last_touch_y[i] = data->touch.touch[i].y;
    }
    s_last_send_us = now;
    return insert(&copy);
}

int
os_vpad_get_rumble(uint8_t *large, uint8_t *small, uint8_t color[3])
{
    uint8_t setting[128];
    int rc;
    if (!large || !small || !color)
        return -1;
    if (s_vpad_handle < 0 || !s_pad_get_setting)
        return -1;
    memset(setting, 0, sizeof(setting));
    rc = s_pad_get_setting(s_vpad_handle, setting);
    if (rc != 0)
    {
        DBG_ONCE(s_dbg_rumble, "rumble get rc=%d", rc);
        return -1;
    }
    *large = setting[3];
    *small = setting[4];
    color[0] = setting[5];
    color[1] = setting[6];
    color[2] = setting[7];
    return 0;
}

#define BT_IOCTL_REGISTER 0x8004622Bul // 0x2B: Put this on the bluetooth event listener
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
static bool s_bt_connected;
static uint64_t s_bt_address;
static uint64_t s_last_input_us;
static bool s_gap_neutral;
static uint8_t s_rumble_seq;
static bool s_output_ready;
static bool s_output_force;

static void
ds_decode_touch(OrbisPadData *pad, const uint8_t *body)
{
    // body is 76 bytes long, the touch block starts at body[32].
    const uint8_t *t = body + 32;
    // fingers stores the number of active touches, active touches are packed together.
    uint8_t fingers = 0;
    uint16_t raw_y;

    // t[0] is contact and id, t[1] is x low, t[2] is x high and y low, t[3] is y high.
    // bit 7 of the contact byte marks the touch as inactive, the other 7 bits are the finger id.
    if (!(t[0] & 0x80u))
    {
        pad->touch.touch[fingers].finger = t[0] & 0x7Fu;

        // x is 12 bits, the lower 8 bits are in t[1], the upper 4 bits are in the lower nibble of t[2].
        pad->touch.touch[fingers].x =
            (uint16_t)(((uint16_t)(t[2] & 0x0Fu) << 8) | t[1]);

        // y is 12 bits, the upper 8 bits are in t[3], the lower 4 bits are in the upper nibble of t[2].
        raw_y = (uint16_t)(((uint16_t)t[3] << 4) | (t[2] >> 4));

        // dualshock 4 touch is 942 rows [0..941], dualsense is 1080 rows [0..1079].
        // scale by 157/180, which equals 942/1080, multiply first then divide last to avoid errors.
        pad->touch.touch[fingers].y = (uint16_t)(((uint32_t)raw_y * 157u) / 180u);
        fingers++;
    }

    // point 1 uses the same 4 byte layout, just shifted by 4 bytes.
    if (!(t[4] & 0x80u))
    {
        pad->touch.touch[fingers].finger = t[4] & 0x7Fu;

        // x, the lower 8 bits are in t[5], the upper 4 bits are in the lower nibble of t[6].
        pad->touch.touch[fingers].x =
            (uint16_t)(((uint16_t)(t[6] & 0x0Fu) << 8) | t[5]);

        // y, the upper 8 bits are in t[7], the lower 4 bits are in the upper nibble of t[6].
        raw_y = (uint16_t)(((uint16_t)t[7] << 4) | (t[6] >> 4));

        // same dualshock 4 range conversion as point 0.
        pad->touch.touch[fingers].y = (uint16_t)(((uint32_t)raw_y * 157u) / 180u);
        fingers++;
    }

    // the count is the value read by the ps4 virtual pad, unused slots stay zero because the caller uses memset.
    pad->touch.fingers = fingers;
}

static void
ds_decode_common(const uint8_t *data, size_t len, uint64_t now)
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
            0};
    unsigned direction;
    OrbisPadData pad;
    if (!data || len < 10)
        return;
    direction = data[7] & 0x0F;
    memset(&pad, 0, sizeof(pad));
    pad.leftStick.x = data[0];
    pad.leftStick.y = data[1];
    pad.rightStick.x = data[2];
    pad.rightStick.y = data[3];
    pad.analogButtons.l2 = data[4];
    pad.analogButtons.r2 = data[5];
    pad.buttons = dpad_map[direction];
    if (data[7] & 0x10)
        pad.buttons |= ORBIS_PAD_BUTTON_SQUARE;
    if (data[7] & 0x20)
        pad.buttons |= ORBIS_PAD_BUTTON_CROSS;
    if (data[7] & 0x40)
        pad.buttons |= ORBIS_PAD_BUTTON_CIRCLE;
    if (data[7] & 0x80)
        pad.buttons |= ORBIS_PAD_BUTTON_TRIANGLE;
    if (data[8] & 0x01)
        pad.buttons |= ORBIS_PAD_BUTTON_L1;
    if (data[8] & 0x02)
        pad.buttons |= ORBIS_PAD_BUTTON_R1;
    if (data[8] & 0x04)
        pad.buttons |= ORBIS_PAD_BUTTON_L2;
    if (data[8] & 0x08)
        pad.buttons |= ORBIS_PAD_BUTTON_R2;
    if (data[8] & 0x10)
        pad.buttons |= OS_BUTTON_SHARE;
    if (data[8] & 0x20)
        pad.buttons |= ORBIS_PAD_BUTTON_OPTIONS;
    if (data[8] & 0x40)
        pad.buttons |= ORBIS_PAD_BUTTON_L3;
    if (data[8] & 0x80)
        pad.buttons |= ORBIS_PAD_BUTTON_R3;
    if (data[9] & 0x01)
        pad.buttons |= OS_BUTTON_PS;
    if (data[9] & 0x02)
        pad.buttons |= ORBIS_PAD_BUTTON_TOUCH_PAD;
    if ((pad.buttons & (OS_BUTTON_SHARE | ORBIS_PAD_BUTTON_OPTIONS)) ==
        (OS_BUTTON_SHARE | ORBIS_PAD_BUTTON_OPTIONS))
    {
        pad.buttons &= ~(OS_BUTTON_SHARE | ORBIS_PAD_BUTTON_OPTIONS);
        pad.buttons |= ORBIS_PAD_BUTTON_TOUCH_PAD;
    }
    if ((pad.buttons & (OS_BUTTON_SHARE | ORBIS_PAD_BUTTON_DOWN)) ==
        (OS_BUTTON_SHARE | ORBIS_PAD_BUTTON_DOWN))
    {
        pad.buttons &= ~(OS_BUTTON_SHARE | ORBIS_PAD_BUTTON_DOWN);
        pad.buttons |= OS_BUTTON_PS;
    }
    if (len == 76)
        ds_decode_touch(&pad, data);
    if (s_vpad_handle < 0)
        os_vpad_open();

    os_vpad_send_at(&pad, now);
}

static const uint32_t s_crc_table[256] =
    {
        0x00000000u, 0x77073096u, 0xee0e612cu, 0x990951bau, 0x076dc419u, 0x706af48fu, 0xe963a535u, 0x9e6495a3u,
        0x0edb8832u, 0x79dcb8a4u, 0xe0d5e91eu, 0x97d2d988u, 0x09b64c2bu, 0x7eb17cbdu, 0xe7b82d07u, 0x90bf1d91u,
        0x1db71064u, 0x6ab020f2u, 0xf3b97148u, 0x84be41deu, 0x1adad47du, 0x6ddde4ebu, 0xf4d4b551u, 0x83d385c7u,
        0x136c9856u, 0x646ba8c0u, 0xfd62f97au, 0x8a65c9ecu, 0x14015c4fu, 0x63066cd9u, 0xfa0f3d63u, 0x8d080df5u,
        0x3b6e20c8u, 0x4c69105eu, 0xd56041e4u, 0xa2677172u, 0x3c03e4d1u, 0x4b04d447u, 0xd20d85fdu, 0xa50ab56bu,
        0x35b5a8fau, 0x42b2986cu, 0xdbbbc9d6u, 0xacbcf940u, 0x32d86ce3u, 0x45df5c75u, 0xdcd60dcfu, 0xabd13d59u,
        0x26d930acu, 0x51de003au, 0xc8d75180u, 0xbfd06116u, 0x21b4f4b5u, 0x56b3c423u, 0xcfba9599u, 0xb8bda50fu,
        0x2802b89eu, 0x5f058808u, 0xc60cd9b2u, 0xb10be924u, 0x2f6f7c87u, 0x58684c11u, 0xc1611dabu, 0xb6662d3du,
        0x76dc4190u, 0x01db7106u, 0x98d220bcu, 0xefd5102au, 0x71b18589u, 0x06b6b51fu, 0x9fbfe4a5u, 0xe8b8d433u,
        0x7807c9a2u, 0x0f00f934u, 0x9609a88eu, 0xe10e9818u, 0x7f6a0dbbu, 0x086d3d2du, 0x91646c97u, 0xe6635c01u,
        0x6b6b51f4u, 0x1c6c6162u, 0x856530d8u, 0xf262004eu, 0x6c0695edu, 0x1b01a57bu, 0x8208f4c1u, 0xf50fc457u,
        0x65b0d9c6u, 0x12b7e950u, 0x8bbeb8eau, 0xfcb9887cu, 0x62dd1ddfu, 0x15da2d49u, 0x8cd37cf3u, 0xfbd44c65u,
        0x4db26158u, 0x3ab551ceu, 0xa3bc0074u, 0xd4bb30e2u, 0x4adfa541u, 0x3dd895d7u, 0xa4d1c46du, 0xd3d6f4fbu,
        0x4369e96au, 0x346ed9fcu, 0xad678846u, 0xda60b8d0u, 0x44042d73u, 0x33031de5u, 0xaa0a4c5fu, 0xdd0d7cc9u,
        0x5005713cu, 0x270241aau, 0xbe0b1010u, 0xc90c2086u, 0x5768b525u, 0x206f85b3u, 0xb966d409u, 0xce61e49fu,
        0x5edef90eu, 0x29d9c998u, 0xb0d09822u, 0xc7d7a8b4u, 0x59b33d17u, 0x2eb40d81u, 0xb7bd5c3bu, 0xc0ba6cadu,
        0xedb88320u, 0x9abfb3b6u, 0x03b6e20cu, 0x74b1d29au, 0xead54739u, 0x9dd277afu, 0x04db2615u, 0x73dc1683u,
        0xe3630b12u, 0x94643b84u, 0x0d6d6a3eu, 0x7a6a5aa8u, 0xe40ecf0bu, 0x9309ff9du, 0x0a00ae27u, 0x7d079eb1u,
        0xf00f9344u, 0x8708a3d2u, 0x1e01f268u, 0x6906c2feu, 0xf762575du, 0x806567cbu, 0x196c3671u, 0x6e6b06e7u,
        0xfed41b76u, 0x89d32be0u, 0x10da7a5au, 0x67dd4accu, 0xf9b9df6fu, 0x8ebeeff9u, 0x17b7be43u, 0x60b08ed5u,
        0xd6d6a3e8u, 0xa1d1937eu, 0x38d8c2c4u, 0x4fdff252u, 0xd1bb67f1u, 0xa6bc5767u, 0x3fb506ddu, 0x48b2364bu,
        0xd80d2bdau, 0xaf0a1b4cu, 0x36034af6u, 0x41047a60u, 0xdf60efc3u, 0xa867df55u, 0x316e8eefu, 0x4669be79u,
        0xcb61b38cu, 0xbc66831au, 0x256fd2a0u, 0x5268e236u, 0xcc0c7795u, 0xbb0b4703u, 0x220216b9u, 0x5505262fu,
        0xc5ba3bbeu, 0xb2bd0b28u, 0x2bb45a92u, 0x5cb36a04u, 0xc2d7ffa7u, 0xb5d0cf31u, 0x2cd99e8bu, 0x5bdeae1du,
        0x9b64c2b0u, 0xec63f226u, 0x756aa39cu, 0x026d930au, 0x9c0906a9u, 0xeb0e363fu, 0x72076785u, 0x05005713u,
        0x95bf4a82u, 0xe2b87a14u, 0x7bb12baeu, 0x0cb61b38u, 0x92d28e9bu, 0xe5d5be0du, 0x7cdcefb7u, 0x0bdbdf21u,
        0x86d3d2d4u, 0xf1d4e242u, 0x68ddb3f8u, 0x1fda836eu, 0x81be16cdu, 0xf6b9265bu, 0x6fb077e1u, 0x18b74777u,
        0x88085ae6u, 0xff0f6a70u, 0x66063bcau, 0x11010b5cu, 0x8f659effu, 0xf862ae69u, 0x616bffd3u, 0x166ccf45u,
        0xa00ae278u, 0xd70dd2eeu, 0x4e048354u, 0x3903b3c2u, 0xa7672661u, 0xd06016f7u, 0x4969474du, 0x3e6e77dbu,
        0xaed16a4au, 0xd9d65adcu, 0x40df0b66u, 0x37d83bf0u, 0xa9bcae53u, 0xdebb9ec5u, 0x47b2cf7fu, 0x30b5ffe9u,
        0xbdbdf21cu, 0xcabac28au, 0x53b39330u, 0x24b4a3a6u, 0xbad03605u, 0xcdd70693u, 0x54de5729u, 0x23d967bfu,
        0xb3667a2eu, 0xc4614ab8u, 0x5d681b02u, 0x2a6f2b94u, 0xb40bbe37u, 0xc30c8ea1u, 0x5a05df1bu, 0x2d02ef8du};

static uint32_t
crc32_prefix(uint8_t prefix, const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFu;

    crc = (crc >> 8) ^ s_crc_table[(crc ^ prefix) & 0xFFu];
    for (size_t i = 0; i < len; i++)
        crc = (crc >> 8) ^ s_crc_table[(crc ^ data[i]) & 0xFFu];

    crc = ~crc; // final
    return crc;
}

static void
handle_report(const uint8_t *report, size_t length)
{
    uint8_t simple[10];
    const uint8_t *data;
    size_t data_len;
    if (length == 78 && report[0] == 0x31)
    {
        // The crc travels little endian in the last four bytes
        uint32_t expected = (uint32_t)report[74] |
            ((uint32_t)report[75] << 8) |
            ((uint32_t)report[76] << 16) |
            ((uint32_t)report[77] << 24);
        uint32_t computed = crc32_prefix(0xA1, report, 74);

        if (expected != computed)
        {
            DBG_ONCE(s_dbg_crc,
                "bt crc fail expected=0x%08x computed=0x%08x",
                expected, computed);
            return;
        }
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

    uint64_t now = os_time_us();

    if (!s_bt_connected || now - s_last_input_us > OUTPUT_REARM_US)
    {
        s_output_ready = false;
        s_output_force = true;
    }
    s_bt_connected = true;
    s_last_input_us = now;
    s_gap_neutral = false;

    ds_decode_common(data, data_len, now);
}

static void
close_transport(void)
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

int
os_bt_init(void)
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
    {
        DBG_ONCE(s_dbg_bt_open, "bt open rc=%d", s_bt_fd);
        return -1; // no file means no pad [give up for now.....]
    }
    // 362 is kqueue syscall
    s_bt_kq = (int)os_syscall(362, 0, 0, 0, 0, 0, 0);
    if (s_bt_kq < 0)
    {
        DBG_ONCE(s_dbg_bt_kqueue, "bt kqueue rc=%d", s_bt_kq);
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
        DBG_ONCE(s_dbg_bt_kevent, "bt kevent add rc=%ld", rc);
        close_transport();
        return -1;
    }

    rc = os_write(s_bt_fd, &mask, sizeof(mask));
    if (rc != (long)sizeof(mask))
    {
        DBG_ONCE(s_dbg_bt_mask, "bt mask rc=%ld", rc);
        close_transport();
        return -1;
    }

    // let the DualSense vid/pid through the kernel bthid allowlist
    rc = os_patch_apply();
    if (rc != 0)
    {
        DBG_ONCE(s_dbg_bt_patch, "bt patch rc=%ld", rc);
        close_transport();
        return -1;
    }

    device.vendor = SONY_VID;
    device.product = DUALSENSE_PID;
    rc = os_ioctl(s_bt_fd, BT_IOCTL_REGISTER, &device);
    if (rc != 0)
    {
        DBG_ONCE(s_dbg_bt_register, "bt register rc=%ld", rc);
        close_transport();
        return -1;
    }

    return 0;
}

int
os_bt_poll(void)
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
                uint64_t now = os_time_us();
                uint64_t gap = now - s_last_input_us;

                if (gap > BT_GAP_SOFT_US && !s_gap_neutral)
                {
                    OrbisPadData blank;

                    memset(&blank, 0, sizeof(blank));
                    blank.leftStick.x = 128;
                    blank.leftStick.y = 128;
                    blank.rightStick.x = 128;
                    blank.rightStick.y = 128;

                    s_gap_neutral = true;
                    os_vpad_send_at(&blank, now);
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
        if (count <= 0)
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
            {
                continue;
            }

            for (unsigned i = 0; i < 8; i++)
                address |= ((uint64_t)buffer[pos + 8 + i]) << (8 * i);

            memset(&req, 0, sizeof(req));
            req.address = address;
            req.buffer = report;
            req.capacity = sizeof(report);

            result = os_ioctl(s_bt_fd, BT_IOCTL_GET_REPORT, &req);
            if (result <= 0)
                DBG_ONCE(s_dbg_get,
                    "bt get rc=%ld ev=0x%02x addr=0x%llx", result, ev_type,
                    (unsigned long long)address);

            // The kernel returns [len][0x1f] followed by the report body
            // Since len include these 2 bytes... must equal to body length + 2
            if (result >= 2 && result <= (long)sizeof(report) &&
                (long)report[0] + 2 == result && report[1] == 0x1F)
            {
                s_bt_address = address;
                handle_report(report + 2, (size_t)(result - 2));
            }
            else if (result >= 1)
                DBG_ONCE(s_dbg_envelope,
                    "bt bad envelope rc=%ld id=0x%02x tag=0x%02x", result,
                    report[0], report[1]);
        }

        processed++;
    }

    return processed != 0;
}

static void
bt_send_output(uint8_t *out)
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
    {
        long out_rc = os_ioctl(s_bt_fd, BT_IOCTL_SEND_REPORT, &req);

        if (out_rc < 0)
            DBG_ONCE(s_dbg_output, "bt output rc=%ld", out_rc);
    }
}

void
os_bt_send_rumble(uint8_t large, uint8_t small, const uint8_t color[3])
{
    uint8_t out[78];

    if (s_bt_fd < 0 || !s_bt_connected || !s_bt_address)
    {
        return;
    }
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
    // count goes up each send so repeat frames don't read as copies
    out[1] = (s_rumble_seq++ & 0x0F) << 4;
    out[2] = 0x10; // dualshock output tag
    out[3] = 0x03; // rumble and compatible vibration flags
    out[4] = 0x14; // lightbar and player indicator
    out[5] = small; // right motor
    out[6] = large; // left motor
    out[46] = 0x04; // player leds
    out[47] = color[0] > 63 ? 255 : (uint8_t)(color[0] * 4);
    out[48] = color[1] > 63 ? 255 : (uint8_t)(color[1] * 4);
    out[49] = color[2] > 63 ? 255 : (uint8_t)(color[2] * 4);
    bt_send_output(out);
}

bool
os_bt_connected(void)
{
    return s_bt_connected;
}

int
main(void)
{
    static uint8_t last_large;
    static uint8_t last_small;
    static uint8_t last_color[3];
    static uint64_t last_rumble_us;
    static uint64_t last_rumble_check_us;
    uint64_t last_bt_attempt;
    bool bt_ok;

    os_kernel_init();

    if (os_vpad_init() != 0)
    {
        os_notify("OpenSense, Virtual pad init failed, reboot your console");
    }

    {
        int bt_rc = os_bt_init();

        if (bt_rc != 0)
            dbg("bt init rc=%d", bt_rc);
        bt_ok = bt_rc == 0;
    }
    if (bt_ok)
        os_notify("OpenSense daemon is ready, connect your Dualsense Controller.");
    else
        os_notify("OpenSense daemon is not on? please turn on bluetooth");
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
                {
                    int bt_rc = os_bt_init();

                    if (bt_rc != 0)
                        DBG_ONCE(s_dbg_retry, "bt retry rc=%d", bt_rc);
                    bt_ok = bt_rc == 0;
                }
                if (bt_ok)
                    os_notify("OpenSense daemon is ready, connect your Dualsense Controller.");
            }
            os_usleep(BT_POLL_TIMEOUT_MS * 1000u);
        }

        os_vpad_pump();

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
