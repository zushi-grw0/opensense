#include "opensense.h"
#include <string.h>
extern uint64_t o_rdmsr32(uint32_t msr);

typedef struct
{
    uint64_t cr0;                           // cr0 before the WP clear
    uint64_t flags;                         // rflags before cli
} o_priv_state_t;
extern o_priv_state_t o_priv_enter(void);
extern void o_priv_exit(uint64_t cr0, uint64_t flags);
extern void o_serialize(void);
#define LSTAR_MSR 0xC0000082ull
#define LSTAR_XFAST_OFFSET 0x1C0ull
#define AOB_SCAN_START 0x004E0000u
#define AOB_SCAN_END 0x00660000u
#define MAX_SCAN_VIDS 8
#define MAX_SCAN_PIDS 8
#define MAX_PAIRS 6

static inline bool is_cmp_imm32(const uint8_t *p)
{
    uint8_t b1 = p[-1];
    uint8_t b2 = p[-2];
    uint8_t b3 = p[-3];

    // 3d opcode = cmp eax, imm32. the old pad id sits right after it
    if (b1 == 0x3D)
        return true;

    // 81 /7 = cmp r/m32, imm32. same deal
    if (b2 == 0x81 && ((b1 >> 3) & 7) == 7)
        return true;
    if (b3 == 0x81 && ((b2 >> 3) & 7) == 7)
        return true;
    return false;
}

static uint64_t kernel_base_from_lstar(void)
{
    uint64_t lstar = o_rdmsr32(LSTAR_MSR);
    if ((lstar >> 48) != 0xFFFF)
        return 0;
    return lstar - LSTAR_XFAST_OFFSET;
}

static int scan_cmp_imm(uint64_t base, uint64_t start, uint64_t end, uint32_t value, uint32_t *out, int max)
{
    int count = 0;
    uint64_t addr;

    for (addr = base + start; addr + 4 <= base + end; addr++)
    {
        if (*(const volatile uint32_t *)addr == value)
        {
            if (is_cmp_imm32((const uint8_t *)addr))
            {
                if (count < max)
                    out[count] = (uint32_t)(addr - base);
                count++;
            }
        }
    }

    return count > max ? max : count;
}

static int pair_offsets(const uint32_t *vid, int n_vid, const uint32_t *pid, int n_pid, uint32_t out[2 * MAX_PAIRS])
{
    bool used[MAX_SCAN_PIDS];
    int pairs = 0;

    for (int i = 0; i < n_pid; i++)
        used[i] = false;

    for (int i = 0; i < n_vid && pairs < MAX_PAIRS; i++)
    {
        uint32_t v = vid[i];
        int best = -1;
        uint32_t best_dist = 0xFFFFFFFFu;

        for (int j = 0; j < n_pid; j++)
        {
            uint32_t p, dist;

            if (used[j])
                continue;

            p = pid[j];
            if (p > v && (p - v) < 4096)
            {
                dist = p - v;
                if (dist < best_dist)
                {
                    best_dist = dist;
                    best = j;
                }
            }
        }

        if (best < 0)
        {
            for (int j = 0; j < n_pid; j++)
            {
                uint32_t p, dist;

                if (used[j])
                    continue;

                p = pid[j];
                dist = p > v ? (p - v) : (v - p);
                if (dist < best_dist)
                {
                    best_dist = dist;
                    best = j;
                }
            }
        }

        if (best >= 0)
        {
            used[best] = true;
            out[2 * pairs] = vid[i];
            out[2 * pairs + 1] = pid[best];
            pairs++;
        }
    }

    return pairs;
}

static int find_sony_before(uint64_t base, uint32_t pid_off, uint32_t *out_vid)
{
    uint32_t vids[MAX_SCAN_VIDS];
    uint32_t start = pid_off > 0x1000 ? (pid_off - 0x1000) : AOB_SCAN_START;
    int n;

    n = scan_cmp_imm(base, start, pid_off, SONY_VID, vids, MAX_SCAN_VIDS);
    if (n <= 0)
        return -1;

    *out_vid = vids[n - 1];
    return 0;
}

static int scan_already_patched(uint64_t base, OsPatchRequest *req)
{
    uint32_t pids[MAX_SCAN_PIDS];
    uint32_t pairs[2 * MAX_PAIRS];
    int n_pid, n_pairs = 0;

    n_pid = scan_cmp_imm(base, AOB_SCAN_START, AOB_SCAN_END, DUALSENSE_PID, pids, MAX_SCAN_PIDS);

    if (n_pid < 5 || n_pid > 6)
        return -1;

    for (int i = 0; i < n_pid && n_pairs < MAX_PAIRS; i++)
    {
        uint32_t vid;

        if (find_sony_before(base, pids[i], &vid) != 0)
            continue;

        pairs[2 * n_pairs] = vid;
        pairs[2 * n_pairs + 1] = pids[i];
        n_pairs++;
    }

    if (n_pairs < 5)
        return -1;

    req->pair_count = (uint32_t)n_pairs;
    for (int i = 0; i < n_pairs * 2; i++)
        req->offsets[i] = pairs[i];

    req->used_dynamic = 1;
    req->already_patched = 1;
    req->detail_code = 0;
    return 0;
}

static int dynamic_scan(uint64_t base, OsPatchRequest *req)
{
    uint32_t vids[MAX_SCAN_VIDS];
    uint32_t pids[MAX_SCAN_PIDS];
    uint32_t pairs[2 * MAX_PAIRS];
    int n_vid, n_pid, n_pairs;

    req->already_patched = 0;

    n_vid = scan_cmp_imm(base, AOB_SCAN_START, AOB_SCAN_END, TM_VID, vids, MAX_SCAN_VIDS);

    if (n_vid < 5 || n_vid > 6)
    {
        // Okay... Maybe just maybe a previous run might have left the table patched
        // so recover that shit!!!!
        if (scan_already_patched(base, req) == 0)
            return 0;

        req->detail_code = 0x310 + n_vid;
        return -1;
    }

    {
        uint64_t win_start = base + vids[0];
        uint64_t win_end = base + vids[n_vid - 1] + 0x8000;

        if (win_start > 0x800)
            win_start -= 0x800;
        if (win_end > base + AOB_SCAN_END)
            win_end = base + AOB_SCAN_END;

        n_pid = scan_cmp_imm(base, win_start - base, win_end - base, TM_PID, pids, MAX_SCAN_PIDS);
    }

    if (n_pid < 5)
    {
        req->detail_code = 0x320 + n_pid;
        return -1;
    }

    n_pairs = pair_offsets(vids, n_vid, pids, n_pid, pairs);
    if (n_pairs < 5)
    {
        req->detail_code = 0x330 + n_pairs;
        return -1;
    }

    req->pair_count = (uint32_t)n_pairs;
    for (int i = 0; i < n_pairs * 2; i++)
        req->offsets[i] = pairs[i];

    req->used_dynamic = 1;
    req->detail_code = 0;
    return 0;
}

// the callback actually gets from syscall 11... which is sys_kexec:
// kernel invokes fn(td, uap)... param one is the kernel thread
// pointer, never ours!!! param 2 = the kernel copy of the args...
// function = arg0 = the fn we passed in. request = arg1 = whatever
// os_patch_apply sent as the 2nd syscall arg...
typedef struct
{
    void *function;
    OsPatchRequest *request;
} OsPatchArgs;

static int patch_cb(void *thread, OsPatchArgs *args)
{
    OsPatchRequest *req;
    uint64_t base;
    uint32_t offsets[12];
    uint32_t total = 0;
    int rc;

    (void)thread; // the kernel's td. trust it as the request and the scan writes
                  // results into the thread struct... instant panic
    if (!args || args->function != (void *)patch_cb)
        return 22;

    req = args->request;
    if (!req)
        return 22;

    base = kernel_base_from_lstar();
    if (!base || (base & 0x3FFF) != 0)
    {
        req->detail_code = 0x101;
        return 22;
    }

    rc = dynamic_scan(base, req);
    if (rc != 0)
        return 45;

    total = req->pair_count * 2;
    for (uint32_t i = 0; i < total && i < 12; i++)
        offsets[i] = req->offsets[i];

    if (total == 0 || total > 12)
    {
        req->detail_code = 0x102;
        return 22;
    }

    // every target gets validated before we touch anything at all
    {
        uint32_t original = 0, patched = 0;

        for (uint32_t i = 0; i < total; i++)
        {
            uint32_t expect_old = (i & 1) ? TM_PID : TM_VID;
            uint32_t expect_new = (i & 1) ? DUALSENSE_PID : SONY_VID;
            uint32_t cur = *(const volatile uint32_t *)(base + offsets[i]);

            if (cur == expect_old)
                original++;
            else if (cur == expect_new)
                patched++;
            else
            {
                req->detail_code = 0x100 + (int)i;
                return 45;
            }
        }

        if (original && patched)
        {
            req->detail_code = 0x200 + (int)original;
            return 45;
        }

        if ((!req->restore && patched == total)
            || (req->restore && original == total))
        {
            req->detail_code = 0;
            return 0;
        }
    }

    o_priv_state_t st = o_priv_enter();

    for (uint32_t i = 0; i < total; i++)
    {
        uint32_t value = (i & 1)
            ? (req->restore ? TM_PID : DUALSENSE_PID)
            : (req->restore ? TM_VID : SONY_VID);
        *(volatile uint32_t *)(base + offsets[i]) = value;
    }

    o_priv_exit(st.cr0, st.flags);
    o_serialize();

    req->detail_code = 0;
    return 0;
}

int os_patch_apply(int restore, OsPatchRequest *out)
{
    OsPatchRequest req;
    long rc;

    memset(&req, 0, sizeof(req));
    req.restore = restore;

    rc = os_kexec((void *)patch_cb, &req, 0);

    if (out)
        *out = req;

    return (int)rc;
}
