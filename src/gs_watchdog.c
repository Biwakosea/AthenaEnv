/* DIAGNOSTIC ONLY - DO NOT SHIP.
 *
 * GS watchdog sampler for investigating the post-setVideoMode
 * double-buffer flip freeze. A high-priority thread samples
 * read-only state (GS_CSR/GS_IMR, owl queue counters, key
 * gsGlobal fields, DMAC channel registers, VIF1_MARK) into a
 * static ring buffer. If the sampled tuple stays unchanged for
 * 500ms (the main thread is presumably spinning), it dumps the
 * last 256 samples once.
 *
 * This thread performs NO writes to any register or shared state
 * and NEVER touches vsync_sema_id (no PollSema/WaitSema use), so
 * it cannot perturb the render/sync paths it observes, beyond
 * the reference reads themselves and its periodic scheduling.
 * The DelayThread() sleep is an explicit block, not polling on
 * any semaphore. */

#include <stdio.h>
#include <time.h>
#include <kernel.h>

#include <graphics.h>
#include <owl_packet.h>
#include <taskman.h>

#include "ps2regs.h"
#include "gs_watchdog.h"

extern void sio_printf(const char *fmt, ...);
extern int DelayThread(unsigned int usec);

/* Mirror every line to stdout as well as SIO: sio_putsn() goes to
 * the hardware serial port, which the host listen log does not
 * capture, while printf() is forwarded by ps2link (proven by the
 * previous [DIAG] builds). */
#define GSWD_PRINT(...) do { \
    printf(__VA_ARGS__); \
    fflush(stdout); \
    sio_printf(__VA_ARGS__); \
} while (0)

/* Control variant: set to 0 to skip the GS_CSR reads only
 * (same period, same other fields) as a perturbation control. */
#define GSWD_READ_CSR 1

#define GSWD_RING_SIZE 4096
#define GSWD_DUMP_COUNT 256
#define GSWD_STABLE_MS 500.0

typedef struct {
    unsigned long long csr;
    unsigned int imr;
    unsigned int owl_channel;
    unsigned int owl_alloc;
    unsigned int owl_context;
    unsigned int owl_base;
    unsigned int first_frame;
    unsigned int active_buffer;
    unsigned int double_buffering;
    unsigned int mode;
    unsigned int width;
    unsigned int height;
    unsigned int psm;
    unsigned int d1_chcr;
    unsigned int d2_chcr;
    unsigned int d_stat;
    unsigned int vif1_mark;
} gs_sample_t;

static GSCONTEXT *gswd_gs = NULL;
static gs_sample_t gswd_ring[GSWD_RING_SIZE];

static unsigned int gswd_hash(const gs_sample_t *s)
{
    unsigned long long h = 1469598103934665603ULL;
    const unsigned long long prime = 1099511628211ULL;
    const unsigned int fields[] = {
        (unsigned int)(s->csr & 0xffffffffULL),
        (unsigned int)(s->csr >> 32),
        s->imr, s->owl_channel, s->owl_alloc, s->owl_context, s->owl_base,
        s->first_frame, s->active_buffer, s->double_buffering,
        s->mode, s->width, s->height, s->psm,
        s->d1_chcr, s->d2_chcr, s->d_stat, s->vif1_mark
    };
    unsigned int i;
    for (i = 0; i < sizeof(fields) / sizeof(fields[0]); i++) {
        h ^= (unsigned long long)(fields[i] & 0xffu);
        h *= prime;
        h ^= (unsigned long long)((fields[i] >> 8) & 0xffu);
        h *= prime;
        h ^= (unsigned long long)((fields[i] >> 16) & 0xffu);
        h *= prime;
        h ^= (unsigned long long)((fields[i] >> 24) & 0xffu);
        h *= prime;
    }
    return (unsigned int)(h ^ (h >> 32));
}

static void gswd_take_sample(gs_sample_t *s)
{
    owl_controller *oc;
    GSCONTEXT *gs = gswd_gs;

    s->csr = GSWD_READ_CSR ? (unsigned long long)GS_CSR : 0;
    s->imr = (unsigned int)GS_IMR;

    oc = owl_get_controller();
    if (oc) {
        s->owl_channel = (unsigned int)oc->channel;
        s->owl_alloc = (unsigned int)oc->alloc;
        s->owl_context = oc->context ? 1u : 0u;
        s->owl_base = (unsigned int)(unsigned long)oc->base;
    } else {
        s->owl_channel = 0;
        s->owl_alloc = 0;
        s->owl_context = 0;
        s->owl_base = 0;
    }

    if (gs) {
        s->first_frame = (unsigned int)gs->FirstFrame;
        s->active_buffer = (unsigned int)gs->ActiveBuffer;
        s->double_buffering = (unsigned int)gs->DoubleBuffering;
        s->mode = (unsigned int)gs->Mode;
        s->width = (unsigned int)gs->Width;
        s->height = (unsigned int)gs->Height;
        s->psm = (unsigned int)gs->PSM;
    } else {
        s->first_frame = 0;
        s->active_buffer = 0;
        s->double_buffering = 0;
        s->mode = 0;
        s->width = 0;
        s->height = 0;
        s->psm = 0;
    }

    s->d1_chcr = (unsigned int)D1_CHCR;
    s->d2_chcr = (unsigned int)D2_CHCR;
    s->d_stat = (unsigned int)D_STAT;
    s->vif1_mark = (unsigned int)VIF1_MARK;
}

static int gswd_tuple_changed(const gs_sample_t *a, const gs_sample_t *b)
{
    return a->mode != b->mode || a->width != b->width ||
           a->height != b->height || a->double_buffering != b->double_buffering ||
           a->psm != b->psm;
}

static void gswd_print_sample(const char *tag, unsigned long long seqno, const gs_sample_t *s)
{
    GSWD_PRINT("[GSWD] %s #%llu csr=%016llx fin=%d vsf=%d imr=%04x vsmsk=%d ch=%u alloc=%u ctx=%u base=%08x FF=%u AB=%u DB=%u D1=%08x D2=%08x STAT=%08x MARK=%08x mode=%u %ux%u psm=%u\n",
               tag, seqno, s->csr,
               (int)((s->csr >> 1) & 1ULL), (int)((s->csr >> 3) & 1ULL),
               s->imr, (s->imr & 0x0800u) ? 1 : 0,
               s->owl_channel, s->owl_alloc, s->owl_context, s->owl_base,
               s->first_frame, s->active_buffer, s->double_buffering,
               s->d1_chcr, s->d2_chcr, s->d_stat, s->vif1_mark,
               s->mode, s->width, s->height, s->psm);
}

static void gswd_dump(unsigned int head, unsigned long long total,
                      const gs_sample_t *last, double stable_ms)
{
    unsigned int count = total >= GSWD_DUMP_COUNT ? GSWD_DUMP_COUNT : (unsigned int)total;
    unsigned int i;

    GSWD_PRINT("[GSWD] DUMP begin total=%llu head=%u entries=%u stable_ms=%d\n",
               total, head, count, (int)stable_ms);
    for (i = 0; i < count; i++) {
        unsigned int idx = (head + GSWD_RING_SIZE - count + i) % GSWD_RING_SIZE;
        gswd_print_sample("SAMPLE", total - count + i, &gswd_ring[idx]);
    }
    gswd_print_sample("FINAL", total ? total - 1 : 0, last);
    GSWD_PRINT("[GSWD] HINT FINISH(bit1)=%d VSF(bit3)=%d GIFbusy(D2.STR)=%d D1STR=%d IMR=%04x VSmsk=%d FF=%u AB=%u DB=%u oc.alloc=%u D_STAT=%08x VIF1_MARK=%08x\n",
               (int)((last->csr >> 1) & 1ULL), (int)((last->csr >> 3) & 1ULL),
               (int)(last->d2_chcr & 1u), (int)(last->d1_chcr & 1u),
               last->imr, (last->imr & 0x0800u) ? 1 : 0,
               last->first_frame, last->active_buffer, last->double_buffering,
               last->owl_alloc, last->d_stat, last->vif1_mark);
    GSWD_PRINT("[GSWD] DUMP end\n");
}

static void gs_watchdog_thread(void *arg)
{
    (void)arg;

    /* Measure the actual DelayThread period once at startup. */
    {
        clock_t t0 = clock();
        clock_t dt;
        int i;
        for (i = 0; i < 20; i++)
            DelayThread(1000);
        dt = clock() - t0;
        GSWD_PRINT("[GSWD] delay-measure 20xDelayThread(1000us) clock_delta=%ld CLOCKS_PER_SEC=%ld per_call_us=%ld\n",
                   (long)dt, (long)CLOCKS_PER_SEC,
                   (long)((dt * 1000000L) / (long)CLOCKS_PER_SEC / 20));
    }

    {
        unsigned long long total = 0;
        unsigned int head = 0;
        unsigned int last_hash = 0;
        clock_t stable_since = clock();
        int have_prev = 0;
        int armed = 0;
        int dumped = 0;
        gs_sample_t prev;
        gs_sample_t cur;

        memset(&prev, 0, sizeof(prev));

        while (1) {
            unsigned int h;

            gswd_take_sample(&cur);
            gswd_ring[head] = cur;
            head = (head + 1) % GSWD_RING_SIZE;
            total++;

            h = gswd_hash(&cur);
            if (!have_prev) {
                have_prev = 1;
                stable_since = clock();
            } else if (gswd_tuple_changed(&prev, &cur)) {
                /* First observed mode change arms the one-shot dump,
                 * so idle boot state cannot waste it. */
                armed = 1;
                stable_since = clock();
            } else if (h != last_hash) {
                stable_since = clock();
            }
            last_hash = h;
            prev = cur;

            if (armed && !dumped && total >= 100) {
                double stable_ms = (double)(clock() - stable_since) * 1000.0 / (double)CLOCKS_PER_SEC;
                if (stable_ms >= GSWD_STABLE_MS) {
                    gswd_dump(head, total, &cur, stable_ms);
                    dumped = 1;
                }
            }

            DelayThread(1000);
        }
    }
}

void gs_watchdog_start(void *gs_global)
{
    ee_thread_status_t st;
    int main_tid = GetThreadId();
    int main_prio = 16;
    int wd_prio;
    int tid;

    gswd_gs = (GSCONTEXT *)gs_global;

    memset(&st, 0, sizeof(st));
    ReferThreadStatus(main_tid, &st);
    if (st.stack_size != 0) {
        main_prio = (int)st.current_priority;
        if (main_prio == 0)
            main_prio = (int)st.initial_priority;
        if (main_prio == 0)
            main_prio = 16;
    }

    wd_prio = main_prio - 1;
    if (wd_prio < 1)
        wd_prio = 1;

    GSWD_PRINT("[GSWD] start main_tid=%d main_prio=%d init_prio=%d cur_prio=%d watchdog_prio=%d read_csr=%d\n",
               main_tid, main_prio, (int)st.initial_priority,
               (int)st.current_priority, wd_prio, GSWD_READ_CSR);

    tid = create_task("gs_watchdog", (void *)gs_watchdog_thread, 8192, wd_prio);
    if (tid < 0) {
        GSWD_PRINT("[GSWD] create_task failed tid=%d\n", tid);
        return;
    }
    init_task(tid, NULL);
}
