/* DIAGNOSTIC ONLY - DO NOT SHIP.
 *
 * GS watchdog sampler (enhanced) for investigating the
 * post-setVideoMode double-buffer flip freeze. A high-priority
 * thread samples read-only state (GS_CSR/GS_IMR, owl queue
 * counters and head packet contents, key gsGlobal fields, DMAC
 * channel registers, VIF1_MARK, texture upload queue state) into
 * a static ring buffer. If the sampled tuple stays unchanged for
 * 500ms (the main thread is presumably spinning), it dumps the
 * last 256 samples once, plus the current packet segment words
 * and texture queue heads.
 *
 * This thread performs NO writes to any register or shared state
 * and NEVER touches vsync_sema_id (no PollSema/WaitSema use), so
 * it cannot perturb the render/sync paths it observes, beyond
 * the reference reads themselves and its periodic scheduling.
 * Reading packet memory while the main thread builds packets can
 * observe torn contents; that is accepted for this diagnostic.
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

extern int DelayThread(unsigned int usec);

/* Shared state owned by other files, read-only here (watchdog2). */
extern owl_packet internal_packet;
extern int texture_upload_queue_top;
extern unsigned int texture_upload_count;
extern GSSURFACE *texture_upload_queue[];

/* Output via printf()+fflush(stdout): on this build config
 * (EE_SIO=0) sio_printf()/sioprintf.o is not linked, and direct
 * SIO output would not reach the host listen log anyway, while
 * printf() is forwarded by ps2link (proven by the previous
 * [DIAG] builds). dbgprintf is not used. */
#define GSWD_PRINT(...) do { \
    printf(__VA_ARGS__); \
    fflush(stdout); \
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
    unsigned int owl_size;
    unsigned int owl_ptr_off;
    unsigned long long pkt[4];
    unsigned int first_frame;
    unsigned int active_buffer;
    unsigned int double_buffering;
    unsigned int mode;
    unsigned int width;
    unsigned int height;
    unsigned int psm;
    unsigned int d1_chcr;
    unsigned int d1_madr;
    unsigned int d1_tadr;
    unsigned int d1_asr0;
    unsigned int d1_asr1;
    unsigned int d2_chcr;
    unsigned int d2_madr;
    unsigned int d2_tadr;
    unsigned int d2_asr0;
    unsigned int d2_asr1;
    unsigned int d_stat;
    unsigned int vif1_mark;
    unsigned int tex_qtop;
    unsigned int tex_upcount;
    unsigned int tex_q0;
} gs_sample_t;

static GSCONTEXT *gswd_gs = NULL;
static gs_sample_t gswd_ring[GSWD_RING_SIZE];

static unsigned int gswd_hash(const gs_sample_t *s)
{
    unsigned long long h = 1469598103934665603ULL;
    const unsigned long long prime = 1099511628211ULL;
    unsigned int fields[48];
    unsigned int n = 0;
    unsigned int i;

    fields[n++] = (unsigned int)(s->csr & 0xffffffffULL);
    fields[n++] = (unsigned int)(s->csr >> 32);
    fields[n++] = s->imr;
    fields[n++] = s->owl_channel;
    fields[n++] = s->owl_alloc;
    fields[n++] = s->owl_context;
    fields[n++] = s->owl_base;
    fields[n++] = s->owl_size;
    fields[n++] = s->owl_ptr_off;
    for (i = 0; i < 4; i++) {
        fields[n++] = (unsigned int)(s->pkt[i] & 0xffffffffULL);
        fields[n++] = (unsigned int)(s->pkt[i] >> 32);
    }
    fields[n++] = s->first_frame;
    fields[n++] = s->active_buffer;
    fields[n++] = s->double_buffering;
    fields[n++] = s->mode;
    fields[n++] = s->width;
    fields[n++] = s->height;
    fields[n++] = s->psm;
    fields[n++] = s->d1_chcr;
    fields[n++] = s->d1_madr;
    fields[n++] = s->d1_tadr;
    fields[n++] = s->d1_asr0;
    fields[n++] = s->d1_asr1;
    fields[n++] = s->d2_chcr;
    fields[n++] = s->d2_madr;
    fields[n++] = s->d2_tadr;
    fields[n++] = s->d2_asr0;
    fields[n++] = s->d2_asr1;
    fields[n++] = s->d_stat;
    fields[n++] = s->vif1_mark;
    fields[n++] = s->tex_qtop;
    fields[n++] = s->tex_upcount;
    fields[n++] = s->tex_q0;

    for (i = 0; i < n; i++) {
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
    unsigned int i;

    memset(s, 0, sizeof(*s));

    s->csr = GSWD_READ_CSR ? (unsigned long long)GS_CSR : 0;
    /* IMR via GsGetIMR() (proven sane in the [DIAG] builds); the
     * previous watchdog read the register directly into the same
     * field slot that ended up mirroring GS_CSR in the dump, so
     * watchdog2 uses the gsKit accessor and self-checks at start. */
    s->imr = (unsigned int)GsGetIMR();

    oc = owl_get_controller();
    if (oc) {
        owl_qword *seg;
        s->owl_channel = (unsigned int)oc->channel;
        s->owl_alloc = (unsigned int)oc->alloc;
        s->owl_context = oc->context ? 1u : 0u;
        s->owl_base = (unsigned int)(unsigned long)oc->base;
        s->owl_size = (unsigned int)oc->size;
        seg = oc->base + (oc->context ? oc->size : 0);
        if (seg) {
            s->owl_ptr_off = (unsigned int)((char *)internal_packet.ptr - (char *)seg);
            for (i = 0; i < 4; i++)
                s->pkt[i] = (unsigned long long)seg[i].qword;
        }
    }

    if (gs) {
        s->first_frame = (unsigned int)gs->FirstFrame;
        s->active_buffer = (unsigned int)gs->ActiveBuffer;
        s->double_buffering = (unsigned int)gs->DoubleBuffering;
        s->mode = (unsigned int)gs->Mode;
        s->width = (unsigned int)gs->Width;
        s->height = (unsigned int)gs->Height;
        s->psm = (unsigned int)gs->PSM;
    }

    s->d1_chcr = (unsigned int)D1_CHCR;
    s->d1_madr = (unsigned int)D1_MADR;
    s->d1_tadr = (unsigned int)D1_TADR;
    s->d1_asr0 = (unsigned int)D1_ASR0;
    s->d1_asr1 = (unsigned int)D1_ASR1;
    s->d2_chcr = (unsigned int)D2_CHCR;
    s->d2_madr = (unsigned int)D2_MADR;
    s->d2_tadr = (unsigned int)D2_TADR;
    s->d2_asr0 = (unsigned int)D2_ASR0;
    s->d2_asr1 = (unsigned int)D2_ASR1;
    s->d_stat = (unsigned int)D_STAT;
    s->vif1_mark = (unsigned int)VIF1_MARK;

    s->tex_qtop = (unsigned int)texture_upload_queue_top;
    s->tex_upcount = (unsigned int)texture_upload_count;
    s->tex_q0 = (unsigned int)(unsigned long)texture_upload_queue[0];
}

static int gswd_tuple_changed(const gs_sample_t *a, const gs_sample_t *b)
{
    return a->mode != b->mode || a->width != b->width ||
           a->height != b->height || a->double_buffering != b->double_buffering ||
           a->psm != b->psm;
}

static void gswd_print_sample(const char *tag, unsigned long long seqno, const gs_sample_t *s)
{
    GSWD_PRINT("[GSWD] %s #%llu csr=%08x%08x fin=%d vsf=%d imr=%04x vsmsk=%d ch=%u alloc=%u ctx=%u base=%08x sz=%u poff=%u FF=%u AB=%u DB=%u D1=%08x D1M=%08x D1T=%08x D1A0=%08x D1A1=%08x D2=%08x D2M=%08x D2T=%08x D2A0=%08x D2A1=%08x STAT=%08x MARK=%08x QTOP=%u UPH=%u mode=%u %ux%u psm=%u\n",
               tag, seqno,
               (unsigned int)(s->csr >> 32), (unsigned int)(s->csr & 0xffffffffULL),
               (int)((s->csr >> 1) & 1ULL), (int)((s->csr >> 3) & 1ULL),
               s->imr, (s->imr & 0x0800u) ? 1 : 0,
               s->owl_channel, s->owl_alloc, s->owl_context, s->owl_base,
               s->owl_size, s->owl_ptr_off,
               s->first_frame, s->active_buffer, s->double_buffering,
               s->d1_chcr, s->d1_madr, s->d1_tadr, s->d1_asr0, s->d1_asr1,
               s->d2_chcr, s->d2_madr, s->d2_tadr, s->d2_asr0, s->d2_asr1,
               s->d_stat, s->vif1_mark, s->tex_qtop, s->tex_upcount,
               s->mode, s->width, s->height, s->psm);
}

static void gswd_dump(unsigned int head, unsigned long long total,
                      const gs_sample_t *last, double stable_ms)
{
    unsigned int count = total >= GSWD_DUMP_COUNT ? GSWD_DUMP_COUNT : (unsigned int)total;
    unsigned int i;
    owl_controller *oc = owl_get_controller();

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
    if (oc) {
        owl_qword *seg = oc->base + (oc->context ? oc->size : 0);
        GSWD_PRINT("[GSWD] OWLSEG seg=%08x base=%08x size=%u ch=%u alloc=%u ctx=%u ptr=%08x poff=%u\n",
                   (unsigned int)(unsigned long)seg, last->owl_base,
                   (unsigned int)oc->size, (unsigned int)oc->channel,
                   (unsigned int)oc->alloc, oc->context ? 1u : 0u,
                   (unsigned int)(unsigned long)internal_packet.ptr,
                   last->owl_ptr_off);
        if (seg) {
            for (i = 0; i < 16; i++) {
                unsigned long long qw = (unsigned long long)seg[i].qword;
                GSWD_PRINT("[GSWD] PKT %u %08x%08x\n", i,
                           (unsigned int)(qw >> 32), (unsigned int)(qw & 0xffffffffULL));
            }
        }
    }
    GSWD_PRINT("[GSWD] TEXQ top=%d upcount=%u q0=%08x q1=%08x q2=%08x q3=%08x q4=%08x q5=%08x q6=%08x q7=%08x\n",
               texture_upload_queue_top, texture_upload_count,
               (unsigned int)(unsigned long)texture_upload_queue[0],
               (unsigned int)(unsigned long)texture_upload_queue[1],
               (unsigned int)(unsigned long)texture_upload_queue[2],
               (unsigned int)(unsigned long)texture_upload_queue[3],
               (unsigned int)(unsigned long)texture_upload_queue[4],
               (unsigned int)(unsigned long)texture_upload_queue[5],
               (unsigned int)(unsigned long)texture_upload_queue[6],
               (unsigned int)(unsigned long)texture_upload_queue[7]);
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
        GSWD_PRINT("[GSWD] delay-measure 20xDelayThread(1000us) clock_delta=%ld CLOCKS_PER_SEC=%ld per_call_us=%d\n",
                   (long)dt, (long)CLOCKS_PER_SEC,
                   (int)((double)dt * 1000000.0 / (double)CLOCKS_PER_SEC / 20.0));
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
    unsigned int csr_lo_direct = *(volatile unsigned int *)0x12001000;
    unsigned int imr_direct = *(volatile unsigned int *)0x12001010;
    unsigned int imr_api = (unsigned int)GsGetIMR();

    gswd_gs = (GSCONTEXT *)gs_global;

    GSWD_PRINT("[GSWD] imr-check csr_lo_direct=%08x imr_direct=%08x imr_api=%04x %s\n",
               csr_lo_direct, imr_direct, imr_api,
               (imr_direct == csr_lo_direct) ? "WARN imr_direct==csr_lo" : "ok");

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
