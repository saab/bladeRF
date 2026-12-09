/*
 * bladerf_scan.c - wideband RX scanner for the bladeRF 2.0 micro "scan" FPGA
 * revision (rx_hop.vhd).
 *
 * The FPGA hops the RX LO through a table of AD9361 fast lock profiles at
 * exact sample timestamps while RX streams without interruption. This tool
 * builds the table, cuts the stream into dwells by timestamp, drops the
 * settling time after each hop and writes "freq_hz mean_dbfs max_dbfs" lines.
 *
 * Receive only. Build: cc -O3 -o bladeRF-scan bladerf_scan.c -lbladeRF -lm -lpthread
 *
 * Usage: bladeRF-scan [options]
 *   -f a:b:step  scan range and hop spacing in Hz (default 2e9:6e9:50e6)
 *   -s rate      sample rate (default 61.44e6)
 *   -B bw        analog bandwidth (default 56e6)
 *   -t us        dwell per hop (default 100)
 *   -S us        settling time dropped after each hop (default 30; the LO
 *                needs 12 us typically, 25 us at worst, see the rx_hop README)
 *   -g dB        manual gain (default 40)
 *   -n sweeps    sweeps to average (default 20)
 *   -N log2n     FFT size, 5..12 (default 10)
 *   -P polls     reads of PLL status 0x247 per hop, 0.75 us each (default 1)
 *   -o file      spectrum output (default stdout)
 *   -R file      also write every received sample (SC16_Q11), starting at the
 *                first hop; a lost block is filled with zeros
 *   -l           print the last PLL status per hop frequency (diagnostic only:
 *                the lock bit stays 1 in fast lock mode, even while settling)
 *
 * The gain table of the first hop frequency is used for the whole scan (the
 * AD9361 switches tables at 1.3 and 4 GHz), so absolute levels in the other
 * table's range are offset.
 */
#include <libbladeRF.h>
#include <getopt.h>
#include <inttypes.h>
#include <math.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#define GPIO_WB_PRESENT (1u << 6)
#define HOP_ID          0x484F5031u
#define HOP_MAX         256
#define R_ID            0x000
#define R_CTRL          0x002
#define R_LAST          0x003
#define R_DWELL         0x004
#define R_START_LO      0x005
#define R_START_HI      0x006
#define R_POLLS         0x007
#define R_HOPS          0x008
#define R_MISSED        0x009
#define R_BUSYMAX       0x00B
#define R_LOG           0x400
#define R_TABLE         0x800

#define BLOCK           32768
#define NBLOCKS         4096            /* 512 MiB */

#define CHECK(x) do { int s_ = (x); if (s_ < 0) { \
    fprintf(stderr, "%s: %s\n", #x, bladerf_strerror(s_)); goto out; } } while (0)

static struct bladerf *dev;
static volatile sig_atomic_t stop;
static void on_signal(int s) { (void)s; stop = 1; }

static int wr(uint32_t word, uint32_t v) { return bladerf_wishbone_master_write(dev, 4 * word, v); }
static int rd(uint32_t word, uint32_t *v) { return bladerf_wishbone_master_read(dev, 4 * word, v); }

/* ---- sample ring between the RX thread and the processing ---- */
struct block { uint64_t ts; unsigned n; int16_t *iq; };
static struct block ring[NBLOCKS];
static unsigned head, tail;             /* head: next to fill, tail: next to process */
static int rx_status, rx_done;
static unsigned long ring_full;
static pthread_mutex_t mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t cond = PTHREAD_COND_INITIALIZER;

static void *rx_thread(void *arg)
{
    static int16_t dump[2 * BLOCK];
    (void)arg;
    while (!stop && !rx_done) {
        struct bladerf_metadata m;
        memset(&m, 0, sizeof m);
        m.flags = BLADERF_META_FLAG_RX_NOW;
        int full = head - tail >= NBLOCKS;
        struct block *b = &ring[head % NBLOCKS];
        int s = bladerf_sync_rx(dev, full ? dump : b->iq, BLOCK, &m, 2000);
        pthread_mutex_lock(&mtx);
        if (s < 0) rx_status = s;
        if (full) ring_full++;
        else if (s == 0) { b->ts = m.timestamp; b->n = m.actual_count; head++; }
        pthread_cond_signal(&cond);
        pthread_mutex_unlock(&mtx);
        if (s < 0) break;
    }
    return NULL;
}

/* ---- radix-2 FFT ---- */
static int nfft = 1024, lg = 10;
static float twr[2048], twi[2048], win[4096];
static int rev[4096];

static void fft_init(void)
{
    for (int i = 0; i < nfft / 2; i++) {
        twr[i] = cos(2 * M_PI * i / nfft);
        twi[i] = -sin(2 * M_PI * i / nfft);
    }
    for (int i = 0; i < nfft; i++) {
        double x = 2 * M_PI * i / nfft;
        win[i] = 0.35875 - 0.48829 * cos(x) + 0.14128 * cos(2 * x) - 0.01168 * cos(3 * x);
        for (int b = rev[i] = 0; b < lg; b++) rev[i] |= ((i >> b) & 1) << (lg - 1 - b);
    }
}

static void fft(const int16_t *in, float *re, float *im)
{
    for (int i = 0; i < nfft; i++) {
        re[rev[i]] = in[2 * i] * win[i];
        im[rev[i]] = in[2 * i + 1] * win[i];
    }
    for (int h = 1; h < nfft; h *= 2) {
        int st = nfft / (2 * h);
        float wr_[2048], wi_[2048];
        for (int j = 0; j < h; j++) { wr_[j] = twr[j * st]; wi_[j] = twi[j * st]; }
        for (int k = 0; k < nfft; k += 2 * h) {
            float *ar = re + k, *ai = im + k, *br = ar + h, *bi = ai + h;
            for (int j = 0; j < h; j++) {
                float xr = br[j] * wr_[j] - bi[j] * wi_[j];
                float xi = br[j] * wi_[j] + bi[j] * wr_[j];
                br[j] = ar[j] - xr; bi[j] = ai[j] - xi;
                ar[j] += xr;        ai[j] += xi;
            }
        }
    }
}

/* ---- AD9361 ---- */
static int rr(uint16_t a, uint8_t *v) { return bladerf_get_rfic_register(dev, a, v); }
static int rw(uint16_t a, uint8_t v)  { return bladerf_set_rfic_register(dev, a, v); }

/* Fast lock profile of the current RX tuning, as ad9361_fastlock_store() */
static int read_profile(uint8_t *p)
{
    static const uint16_t regs[] = { 0x231, 0x232, 0x233, 0x234, 0x235, 0x236, 0x237, 0x238,
                                     0x239, 0x23B, 0x23E, 0x23F, 0x240, 0x242, 0x250, 0x251, 0x005 };
    enum { I0, I1, F0, F1, F2, ALC, VT0, VT1, AVAR, CP, LF1, LF2, LF3, BIAS, VAR0, VAR1, DIV, NR };
    uint8_t r[NR];
    for (int i = 0; i < NR; i++) {
        int s = rr(regs[i], &r[i]);
        if (s < 0) return s;
    }
    uint8_t cp = r[CP] & 0x3F, r3 = r[LF3] & 0xF, c3 = r[LF2] & 0xF, r1 = r[LF2] >> 4;
    p[0] = r[I0]; p[1] = r[I1]; p[2] = r[F0]; p[3] = r[F1]; p[4] = r[F2];
    p[5]  = (r[BIAS] & 7) << 4 | (r[AVAR] & 0xF);
    p[6]  = ((r[BIAS] >> 3) & 3) << 3 | cp;
    p[7]  = cp;
    p[8]  = r3 << 4 | r3;
    p[9]  = c3 << 4 | c3;
    p[10] = (r[LF1] & 0xF) << 4 | r[LF1] >> 4;
    p[11] = r1 << 4 | r1;
    p[12] = ((r[VAR0] >> 4) & 7) << 4 | (r[DIV] & 0xF);
    p[13] = ((r[VT1] >> 3) & 0xF) << 4 | (r[VAR1] & 0xF);
    p[14] = r[VT0];
    p[15] = (r[ALC] & 0x7F) << 1 | (r[VT1] & 1);
    return 0;
}

int main(int argc, char **argv)
{
    double fa = 2e9, fb = 6e9, step = 50e6, rate_d = 61.44e6, bw = 56e6, dwell_us = 100, settle_us = 30;
    int gain = 40, sweeps = 20, polls = 1, showlog = 0, c, status = 1, n = 0;
    int prepared = 0, running = 0, thread = 0;
    const char *outname = NULL, *rawname = NULL;
    const bladerf_channel ch = BLADERF_CHANNEL_RX(0);
    FILE *raw = NULL;
    double *acc = NULL, *mx = NULL;
    long *cnt = NULL;
    float *re = NULL, *im = NULL;
    int16_t *fill = NULL;
    uint8_t r004 = 0, r015 = 0, r230 = 0;
    pthread_t th;
    bladerf_frequency freq[HOP_MAX];
    static uint8_t prof[HOP_MAX][16], port[HOP_MAX];

    while ((c = getopt(argc, argv, "f:s:B:t:S:g:n:N:P:o:R:l")) != -1) {
        switch (c) {
        case 'f':
            if (sscanf(optarg, "%lf:%lf:%lf", &fa, &fb, &step) != 3) {
                fprintf(stderr, "-f expects start:stop:step\n");
                return 1;
            }
            break;
        case 's': rate_d = atof(optarg); break;
        case 'B': bw = atof(optarg); break;
        case 't': dwell_us = atof(optarg); break;
        case 'S': settle_us = atof(optarg); break;
        case 'g': gain = atoi(optarg); break;
        case 'n': sweeps = atoi(optarg); break;
        case 'N': lg = atoi(optarg); break;
        case 'P': polls = atoi(optarg); break;
        case 'o': outname = optarg; break;
        case 'R': rawname = optarg; break;
        case 'l': showlog = 1; break;
        default: return 1;
        }
    }
    if (lg < 5 || lg > 12 || sweeps < 1 || polls < 1 || polls > 255 || step <= 0 || fb <= fa) {
        fprintf(stderr, "invalid option value\n");
        return 1;
    }
    if (rate_d > 61.44e6 || step > rate_d) {
        fprintf(stderr, "sample rate must be <= 61.44e6 and >= the hop spacing\n");
        return 1;
    }
    nfft = 1 << lg;
    double nd = ceil((fb - fa) / step - 1e-9);
    if (nd < 2 || nd > HOP_MAX) {
        fprintf(stderr, "%.0f hop frequencies, must be 2..%d\n", nd, HOP_MAX);
        return 1;
    }
    n = nd;
    for (int i = 0; i < n; i++) freq[i] = fa + (i + 0.5) * step;

    uint32_t dwell = dwell_us * 1e-6 * rate_d, settle = settle_us * 1e-6 * rate_d;
    double busy_us = 22 + 0.75 * polls;         /* hop sequence in the FPGA */
    if (dwell_us < busy_us + 1 || settle + nfft > dwell) {
        fprintf(stderr, "dwell too short: needs > %.0f us for the hop and settling + one FFT\n", busy_us + 1);
        return 1;
    }

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    CHECK(bladerf_open(&dev, NULL));
    uint32_t v;
    CHECK(bladerf_config_gpio_read(dev, &v));
    /* never touch the wishbone bus without the flag: no slave = Nios stall */
    if (v & GPIO_WB_PRESENT) CHECK(rd(R_ID, &v)); else v = 0;
    if (v != HOP_ID) {
        fprintf(stderr, "FPGA is not the \"scan\" revision; load scanxA9.rbf with bladeRF-cli -l\n");
        goto out;
    }

    bladerf_sample_rate rate;
    CHECK(bladerf_set_sample_rate(dev, ch, rate_d, &rate));
    CHECK(bladerf_set_bandwidth(dev, ch, bw, NULL));
    /* the default RX FIR lifts the band edges (tone +4.4 dB, floor +6.3 dB at
     * +-24 MHz, 61.44 MSPS): bypassed, hops are flat within 1.5 dB */
    CHECK(bladerf_set_rfic_rx_fir(dev, BLADERF_RFIC_RXFIR_BYPASS));
    CHECK(bladerf_set_gain_mode(dev, ch, BLADERF_GAIN_MGC));
    CHECK(bladerf_sync_config(dev, BLADERF_RX_X1, BLADERF_FORMAT_SC16_Q11_META, 128, 32768, 32, 3000));
    /* Enabling RX resets the hopper, so it comes before the table */
    CHECK(bladerf_enable_module(dev, ch, true));

    for (int i = 0; i < n && !stop; i++) {
        CHECK(bladerf_set_frequency(dev, ch, freq[i]));
        CHECK(read_profile(prof[i]));
        CHECK(rr(0x004, &port[i]));
    }
    CHECK(bladerf_set_frequency(dev, ch, freq[0]));
    CHECK(bladerf_set_gain(dev, ch, gain));

    /* The PLL may not lock when two consecutive profiles have the same ALC
     * word (workaround in ad9361_fastlock_recall()): make neighbours differ,
     * including the wrap from the last entry to the first. */
    for (int i = 1; i <= n; i++) {
        uint8_t prev = prof[i - 1][15] >> 1, next = prof[(i + 1) % n][15] >> 1;
        uint8_t *p = &prof[i % n][15], w = *p >> 1;
        if (w == prev) {
            uint8_t up = w < 0x7F ? w + 1 : w - 2;
            if (i == n && up == next) up = w > 0 ? w - 1 : w + 2;
            *p = up << 1 | (*p & 1);
        }
    }
    for (int i = 0; i < n; i++) {
        for (int w = 0; w < 4; w++) {
            uint8_t *p = &prof[i][4 * w];
            CHECK(wr(R_TABLE + 8 * i + w, p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24));
        }
        /* RX1 only; low band (< 3 GHz) = 2, high band = 1, RX2 switch off */
        CHECK(wr(R_TABLE + 8 * i + 4, port[i] | (freq[i] < 3000000000ull ? 2 : 1) << 8));
    }
    CHECK(wr(R_LAST, n - 1));
    CHECK(wr(R_DWELL, dwell));
    CHECK(wr(R_POLLS, polls));

    /* Fast lock mode, as ad9361_fastlock_prepare(): no VCO calibration */
    CHECK(rr(0x004, &r004));
    CHECK(rr(0x015, &r015));
    CHECK(rr(0x230, &r230));
    prepared = 1;
    CHECK(rw(0x25B, 0));
    CHECK(rw(0x25F, 0));
    CHECK(rw(0x015, r015 | 0x02));
    CHECK(rw(0x230, r230 | 0x01));

    fft_init();
    acc = calloc((size_t)n * nfft, sizeof *acc);
    mx = calloc((size_t)n * nfft, sizeof *mx);
    cnt = calloc(n, sizeof *cnt);
    re = malloc(nfft * sizeof *re);
    im = malloc(nfft * sizeof *im);
    fill = malloc(nfft * 4);
    int16_t *mem = malloc((size_t)NBLOCKS * BLOCK * 4);
    if (!acc || !mx || !cnt || !re || !im || !fill || !mem) { fprintf(stderr, "out of memory\n"); goto out; }
    for (int i = 0; i < NBLOCKS; i++) ring[i].iq = mem + (size_t)i * 2 * BLOCK;
    if (rawname && !(raw = fopen(rawname, "wb"))) { perror(rawname); goto out; }
    if (pthread_create(&th, NULL, rx_thread, NULL)) { fprintf(stderr, "no RX thread\n"); goto out; }
    thread = 1;

    uint64_t start;
    CHECK(bladerf_get_timestamp(dev, BLADERF_RX, &start));
    start += rate / 10;
    CHECK(wr(R_START_LO, (uint32_t)start));
    CHECK(wr(R_START_HI, start >> 32));
    running = 1;
    CHECK(wr(R_CTRL, 1));

    /* The first sweep only primes the tracking loops and is not used */
    uint64_t total = (uint64_t)(sweeps + 1) * n * dwell, expect = start, lost = 0, polled = 0;
    unsigned nfill = 0;
    uint64_t fill_hop = 0;
    while (!stop) {
        pthread_mutex_lock(&mtx);
        while (head == tail && !rx_status) pthread_cond_wait(&cond, &mtx);
        int have = head != tail;
        pthread_mutex_unlock(&mtx);
        if (!have) { CHECK(rx_status); break; }
        struct block *b = &ring[tail % NBLOCKS];
        uint64_t ts = b->ts;
        const int16_t *iq = b->iq;
        unsigned left = b->n;

        if (ts < start) {
            uint64_t skip = start - ts < left ? start - ts : left;
            ts += skip; iq += 2 * skip; left -= skip;
        }
        if (left && ts != expect) {             /* samples lost on the way */
            lost += ts - expect;
            nfill = 0;
            if (raw) fseeko(raw, (off_t)(ts - start) * 4, SEEK_SET);
        }
        if (raw && left) fwrite(iq, 4, left, raw);
        while (left) {
            uint64_t rel = ts - start, hop = rel / dwell;
            uint32_t pos = rel % dwell, k = dwell - pos;
            if (k > left) k = left;
            if (hop != fill_hop) { nfill = 0; fill_hop = hop; }
            if (pos < settle) {
                if (k > settle - pos) k = settle - pos;
            } else {
                if (k > nfft - nfill) k = nfft - nfill;
                memcpy(fill + 2 * nfill, iq, 4 * (size_t)k);
                nfill += k;
                if (nfill == (unsigned)nfft) {
                    nfill = 0;
                    if (hop >= (uint64_t)n && rel < total) {
                        int e = hop % n;
                        double *a = acc + (size_t)e * nfft, *m = mx + (size_t)e * nfft;
                        fft(fill, re, im);
                        for (int i = 0; i < nfft; i++) {
                            double p = re[i] * re[i] + im[i] * im[i];
                            a[i] += p;
                            if (p > m[i]) m[i] = p;
                        }
                        cnt[e]++;
                    }
                }
            }
            ts += k; iq += 2 * (size_t)k; left -= k;
            expect = ts;
        }
        pthread_mutex_lock(&mtx);
        tail++;
        pthread_mutex_unlock(&mtx);

        /* Any register access also feeds the FPGA watchdog (3.4 s) */
        if (expect - start > polled + rate / 4) {
            polled = expect - start;
            CHECK(rd(R_CTRL, &v));
            if (!(v & 1)) { fprintf(stderr, "hopper stopped (watchdog or reset)\n"); goto out; }
            if (!(v & 4)) { fprintf(stderr, "hopper did not start\n"); goto out; }
        }
        if (expect >= start + total) break;
    }

    uint32_t hops, missed, busymax;
    CHECK(rd(R_HOPS, &hops));
    CHECK(rd(R_MISSED, &missed));
    CHECK(rd(R_BUSYMAX, &busymax));
    fprintf(stderr, "%d frequencies, dwell %.1f us (%.1f us used), sweep %.2f ms, %" PRIu32 " hops\n", n,
            dwell * 1e6 / rate, (dwell - settle) * 1e6 / rate, n * 1e3 * dwell / rate, hops);
    fprintf(stderr, "missed hops %" PRIu32 ", lost samples %" PRIu64 ", hop sequence max %.1f us\n",
            missed, lost, busymax / 80.0);
    if (ring_full) fprintf(stderr, "processing too slow: %lu blocks dropped\n", ring_full);
    if (showlog)
        for (int i = 0; i < n; i++) {
            CHECK(rd(R_LOG + i, &v));
            fprintf(stderr, "%.1f MHz: 0x247=%02x, ALC %02x\n", freq[i] / 1e6, v & 0xFF, prof[i][15] >> 1);
        }

    /* Mean and max power per bin, dB relative to a full-scale sinusoid */
    FILE *o = outname ? fopen(outname, "w") : stdout;
    if (!o) { perror(outname); goto out; }
    double ref = 2048.0 * nfft * 0.35875;
    for (int e = 0; e < n; e++)
        for (int i = 0; i < nfft; i++) {
            int bin = (i + nfft / 2) % nfft;
            double off = (i - nfft / 2) * (double)rate / nfft;
            if (off < -step / 2 || off >= step / 2 || !cnt[e]) continue;
            size_t j = (size_t)e * nfft + bin;
            fprintf(o, "%.0f %.2f %.2f\n", freq[e] + off, 10 * log10(acc[j] / cnt[e] / ref / ref + 1e-20),
                    10 * log10(mx[j] / ref / ref + 1e-20));
        }
    if (outname) fclose(o);
    status = missed || lost ? 2 : 0;

out:
    if (thread) { rx_done = 1; pthread_join(th, NULL); }
    if (running) {
        wr(R_CTRL, 0);
        for (int i = 0; i < 100 && rd(R_CTRL, &v) == 0 && (v & 2); i++) usleep(1000);
    }
    if (prepared) {
        /* leave fast lock mode, as ad9361_fastlock_prepare(false) */
        uint8_t a = 0, t = 0;
        rw(0x25A, 0);
        rr(0x236, &a); rr(0x238, &t);
        rw(0x236, a | 0x80); rw(0x238, t | 0x01);
        rw(0x236, a & 0x7F); rw(0x238, t & 0xFE);
        rw(0x230, r230); rw(0x015, r015); rw(0x004, r004);
    }
    if (raw) fclose(raw);
    if (dev) {
        bladerf_enable_module(dev, ch, false);
        bladerf_set_rfic_rx_fir(dev, BLADERF_RFIC_RXFIR_DEFAULT);
        bladerf_close(dev);
    }
    return status;
}
