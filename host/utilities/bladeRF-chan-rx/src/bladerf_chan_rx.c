/*
 * bladerf_chan_rx.c - host side for the bladeRF 2.0 micro "channelizer" FPGA
 * revision (RX mux mode 5, 2x oversampled polyphase channelizer).
 *
 * See hdl/fpga/ip/nuand/synthesis/channelizer/DESIGN.md. The tool designs and
 * loads the prototype filter, picks the output packing (one or two samples
 * per USB word) and the frame decimation from the bandwidth rules, streams
 * the channel frames, validates every header and writes the channels to
 * files.
 *
 * Build:  cc -O2 -o bladerf_chan_rx bladerf_chan_rx.c -lbladeRF -lm
 *
 * Usage:  bladerf_chan_rx [options]
 *   -f Hz      centre frequency (default 2.44e9)
 *   -s Hz      sample rate (default 30.72e6)
 *   -g dB      RX gain (default 30)
 *   -M n       channels, power of two 8..1024 (default 64)
 *   -c list    selected channels, comma separated (up to 8); negative
 *              indices count from the top (-1 = M-1, below DC). Without -c
 *              all channels are streamed.
 *   -d n       all-channel mode: keep 1 of 2^n frames (default: smallest
 *              that fits; with -d the FPGA drops frames that do not fit)
 *   -e x       prototype -6 dB edge in channel spacings (default 0.5)
 *   -G dB      output gain in 6 dB steps above unity (default 0)
 *   -S n       output shift 0..15 (overrides -G)
 *   -o         OVERSAMPLE feature (122.88 MSPS), implies -8
 *   -8         8-bit samples (SC8_Q7)
 *   -2         channelize RX2 instead of RX1
 *   -t         built-in test source (xorshift32) instead of the ADC
 *   -n frames  frames to capture (default 1000)
 *   -O prefix  write channels: <prefix>_k<k>.sc16 (selected mode, one file
 *              per channel, int16 I/Q) or <prefix>_all.sc16 (all-channel
 *              mode, M samples per frame in natural order, header slot = 0)
 *   -R file    write the raw received sample stream (int16 or int8 I/Q)
 *   -T file    write the loaded taps (one per line) and the CTRL word
 */
#include <libbladeRF.h>
#include <getopt.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define RX_MUX_CHAN       5
#define GPIO_RX_MUX_SHIFT 8
#define GPIO_RX_MUX_MASK  (0x7u << GPIO_RX_MUX_SHIFT)
#define GPIO_WB_PRESENT   (1u << 6)       /* config_gpio readback */

#define REG_ID     0x000
#define REG_INFO   0x004
#define REG_CTRL   0x008
#define REG_STATUS 0x00C
#define REG_DROP   0x010
#define REG_SAT    0x014
#define REG_OUT    0x018
#define REG_LIST(i) (0x020 + 4 * (i))
#define REG_TAPS   0x8000
#define CHAN_ID    0x50464231u            /* "PFB1" */

#define T_TAPS     8
#define KMAX       8
#define MAGIC      0xC5
#define KAISER_BETA 8.0
#define USB_BUDGET 300e6                  /* bytes/s */
#define CORE_CLOCK 124.8e6

/* A frame of `words` FIFO words every `in_per_frame` input samples: the
 * output FIFO drains one word per input sample, and the reader writes one
 * word per core clock (plus a few clocks per frame). */
static int fits(int words, double in_per_frame, double rate)
{
    return words <= in_per_frame && words + 8 <= in_per_frame * CORE_CLOCK / rate;
}

#define CHECK(x) do { int s_ = (x); if (s_ < 0) { \
    fprintf(stderr, "%s: %s\n", #x, bladerf_strerror(s_)); goto out; } } while (0)

/* ------------------------------------------------------------------------ */
static double bessel_i0(double x)
{
    double s = 1.0, t = 1.0;
    for (int k = 1; k < 60; k++) {
        t *= (x / (2.0 * k)) * (x / (2.0 * k));
        s += t;
        if (t < 1e-14 * s) break;
    }
    return s;
}

static long branch_max(const long *h, int M)
{
    long mx = 0;
    for (int r = 0; r < M; r++) {
        long s = 0;
        for (int t = 0; t < T_TAPS; t++) s += labs(h[r + t * M]);
        if (s > mx) mx = s;
    }
    return mx;
}

/* Prototype: Kaiser windowed sinc of length 8M, -6 dB edge at +-edge channel
 * spacings, Q15, largest branch sum|h| <= 32768. Same as pfb_model.design(). */
static void design(int M, double edge, long *h)
{
    int L = T_TAPS * M;
    double *p = malloc(L * sizeof(double)), fc = edge / M, mx = 0.0;
    for (int l = 0; l < L; l++) {
        double n = l - (L - 1) / 2.0, x = 2 * fc * n;
        double sinc = x == 0.0 ? 1.0 : sin(M_PI * x) / (M_PI * x);
        double r = 2.0 * l / (L - 1) - 1.0, a = 1 - r * r;
        p[l] = 2 * fc * sinc * bessel_i0(KAISER_BETA * sqrt(a > 0 ? a : 0)) / bessel_i0(KAISER_BETA);
    }
    for (int r = 0; r < M; r++) {
        double s = 0.0;
        for (int t = 0; t < T_TAPS; t++) s += fabs(p[r + t * M]);
        if (s > mx) mx = s;
    }
    double sc = 1.0 / mx;
    for (;;) {
        for (int l = 0; l < L; l++) {
            long v = (long)floor(p[l] * sc * 32768.0 + 0.5);
            h[l] = v > 32767 ? 32767 : v < -32768 ? -32768 : v;
        }
        if (branch_max(h, M) <= 32768) break;
        sc *= 0.9999;
    }
    free(p);
}

static int unity_shift(const long *h, int M)
{
    double sum = 0.0;
    for (int l = 0; l < T_TAPS * M; l++) sum += h[l];
    int s = (int)lround(log2(4.0 * sum / 32768.0));
    return s < 0 ? 0 : s > 15 ? 15 : s;
}

/* ------------------------------------------------------------------------ */
struct parser {
    int eight, log2m, flen, step;
    long pos;                 /* sample index inside the frame, -1 = hunting */
    long m_prev;              /* absolute frame counter of the last frame */
    int16_t *fi, *fq;         /* current frame */
    long frames, bad, lost, dropflags;
    FILE **files;             /* selected: one per channel; all: one */
    int all, K, M;
};

static int is_header(struct parser *p, int i)
{
    if (p->eight) return (i & 0xFF) == MAGIC;
    return ((i >> 8) & 0xFF) == MAGIC && (i & 7) == p->log2m - 3;
}

static void frame_done(struct parser *p)
{
    int i0 = p->fi[0], q0 = p->fq[0];
    long cnt, m;
    if (p->eight) { cnt = q0 & 0xFF;   m = p->m_prev < 0 ? cnt : p->m_prev + ((cnt - p->m_prev) & 0xFF); }
    else          { cnt = q0 & 0xFFFF; m = p->m_prev < 0 ? cnt : p->m_prev + ((cnt - p->m_prev) & 0xFFFF); }
    if (p->m_prev >= 0) {
        long gap = m - p->m_prev;
        if (gap <= 0 || gap % p->step) { p->bad++; p->pos = -1; p->m_prev = -1; return; }
        p->lost += gap / p->step - 1;
    }
    if (!p->eight && (i0 & 0x80)) p->dropflags++;
    p->m_prev = m;
    p->frames++;
    if (!p->files) return;
    if (p->all) {
        int16_t *w = malloc(4 * p->M);
        for (int s = 0; s < p->M; s++) {
            w[2 * s] = s ? p->fi[s] : 0;
            w[2 * s + 1] = s ? p->fq[s] : 0;
        }
        fwrite(w, 4, p->M, p->files[0]);
        free(w);
    } else {
        for (int k = 0; k < p->K; k++) {
            int16_t w[2] = { p->fi[1 + k], p->fq[1 + k] };
            fwrite(w, 4, 1, p->files[k]);
        }
    }
}

static void feed(struct parser *p, int i, int q)
{
    if (p->pos < 0) {
        if (!is_header(p, i)) return;
        p->pos = 0;
    } else if (p->pos == 0 && !is_header(p, i)) {
        p->bad++;
        p->pos = -1;
        p->m_prev = -1;
        return;
    }
    p->fi[p->pos] = (int16_t)i;
    p->fq[p->pos] = (int16_t)q;
    if (++p->pos == p->flen) {
        frame_done(p);
        if (p->pos != -1) p->pos = 0;
    }
}

/* ------------------------------------------------------------------------ */
static int wb_write(struct bladerf *dev, uint32_t a, uint32_t v)
{
    return bladerf_wishbone_master_write(dev, a, v);
}

int main(int argc, char **argv)
{
    uint64_t freq = 2440000000ull;
    double rate = 30.72e6, edge = 0.5;
    int gain = 30, log2m = 6, M = 64, decim = -1, gdb = 0, shift = -1, over = 0, eight = 0;
    int rx2 = 0, test = 0, K = 0, sel[KMAX], c, status = 1, rxch = 0;
    long nframes = 1000;
    const char *prefix = NULL, *rawf = NULL, *tapf = NULL;
    struct bladerf *dev = NULL;
    FILE *raw = NULL, **files = NULL;
    char *list = NULL;
    long *h = NULL;

    while ((c = getopt(argc, argv, "f:s:g:M:c:d:e:G:S:o82tn:O:R:T:")) != -1) {
        switch (c) {
        case 'f': freq = (uint64_t)strtod(optarg, NULL); break;
        case 's': rate = strtod(optarg, NULL); break;
        case 'g': gain = atoi(optarg); break;
        case 'M': M = atoi(optarg); break;
        case 'c': list = optarg; break;
        case 'd': decim = atoi(optarg); break;
        case 'e': edge = strtod(optarg, NULL); break;
        case 'G': gdb = atoi(optarg); break;
        case 'S': shift = atoi(optarg); break;
        case 'o': over = 1; eight = 1; break;
        case '8': eight = 1; break;
        case '2': rx2 = 1; break;
        case 't': test = 1; break;
        case 'n': nframes = atol(optarg); break;
        case 'O': prefix = optarg; break;
        case 'R': rawf = optarg; break;
        case 'T': tapf = optarg; break;
        default: return 1;
        }
    }
    for (log2m = 3; log2m <= 10 && (1 << log2m) != M; log2m++) ;
    if (log2m > 10) { fprintf(stderr, "-M must be a power of two, 8..1024\n"); return 1; }
    int all = list == NULL;
    if (!all) {
        for (char *tok = strtok(list, ","); tok; tok = strtok(NULL, ",")) {
            int k = atoi(tok);
            if (k < 0) k += M;
            if (K == KMAX || k < 0 || k >= M) { fprintf(stderr, "-c: up to 8 channels in -M..M-1\n"); return 1; }
            sel[K++] = k;
        }
    }
    if (decim > 15 || shift > 15 || (decim >= 0 && !all)) {
        fprintf(stderr, "-d 0..15 (all-channel mode only), -S 0..15\n");
        return 1;
    }

    /* --- bandwidth rules (DESIGN.md §5) --- */
    int D = M / 2, pair = 0;
    double bps = eight ? 2.0 : 4.0;
    int spf = all ? M : K + 1;                        /* samples per frame */
    double frate = rate / D;
    int d = decim < 0 ? 0 : decim;
    for (;;) {
        double kept = frate / (all ? (1 << d) : 1);
        double in_per_frame = rate / kept;            /* input samples per kept frame */
        int words1 = spf, words2 = (spf + 1) / 2;
        int fit1 = fits(words1, in_per_frame, rate);
        int fit2 = !over && rate <= 61.44e6 && fits(words2, in_per_frame, rate);
        double usb = kept * (spf + (spf & 1)) * bps;
        int fit_usb = usb <= USB_BUDGET;
        if (fit1 && fit_usb) { pair = 0; break; }
        if (fit2 && fit_usb) { pair = 1; break; }
        if (!all) {
            fprintf(stderr, "selected mode: %d channels at M=%d, %.2f MSPS do not fit: %d samples "
                    "per %.0f input samples, %.1f MB/s (USB budget %.0f); use a larger M, fewer "
                    "channels or -8\n", K, M, rate / 1e6, spf, in_per_frame, usb / 1e6, USB_BUDGET / 1e6);
            return 1;
        }
        if (decim >= 0) {
            fprintf(stderr, "warning: -d %d does not fit the output bandwidth; the FPGA will drop frames\n", decim);
            pair = !over && rate <= 61.44e6;
            break;
        }
        if (++d > 15) { fprintf(stderr, "no decimation fits\n"); return 1; }
    }
    if (!all) d = 0;
    if (pair) spf += spf & 1;

    h = malloc(sizeof(long) * T_TAPS * M);
    design(M, edge, h);
    if (shift < 0) {
        shift = unity_shift(h, M) - gdb / 6 + (eight ? 4 : 0);
        shift = shift < 0 ? 0 : shift > 15 ? 15 : shift;
    }
    uint32_t ctrl = 1 | ((log2m - 3) << 1) | ((!all) << 4) | (pair << 5) | (rx2 << 6) | (test << 7)
                    | (shift << 8) | (d << 12) | ((all ? 0 : K - 1) << 16);
    fprintf(stderr, "M=%d %s, %s words, %s, shift %d, keep 1 of %d frames, %.0f frames/s, "
            "channel spacing %.1f kHz, channel rate %.1f kSPS\n",
            M, all ? "all channels" : "selected", pair ? "2-sample" : "1-sample",
            eight ? "SC8" : "SC16", shift, 1 << d, frate / (1 << d), rate / M / 1e3, 2 * rate / M / 1e3);

    if (tapf) {
        FILE *f = fopen(tapf, "w");
        if (!f) { perror(tapf); return 1; }
        fprintf(f, "# ctrl 0x%08x log2m %d eight %d list", ctrl, log2m, eight);
        for (int k = 0; k < K; k++) fprintf(f, " %d", sel[k]);
        fprintf(f, "\n");
        for (int l = 0; l < T_TAPS * M; l++) fprintf(f, "%ld\n", h[l]);
        fclose(f);
    }

    /* --- device --- */
    CHECK(bladerf_open(&dev, NULL));
    if (over)
        CHECK(bladerf_enable_feature(dev, BLADERF_FEATURE_OVERSAMPLE, true));
    /* one-sample words: stream only the channelized input's channel (the
     * FPGA puts each sample in both slots); two-sample words: both */
    rxch = (rx2 && !pair) ? 1 : 0;
    for (int ch = 0; ch < 2; ch++) {
        bladerf_channel bch = BLADERF_CHANNEL_RX(ch);
        if (!pair && ch != rxch) continue;
        CHECK(bladerf_set_frequency(dev, bch, freq));
        CHECK(bladerf_set_sample_rate(dev, bch, (unsigned)rate, NULL));
        CHECK(bladerf_set_gain(dev, bch, gain));
    }
    bladerf_format fmt = eight ? BLADERF_FORMAT_SC8_Q7 : BLADERF_FORMAT_SC16_Q11;
    CHECK(bladerf_sync_config(dev, pair ? BLADERF_RX_X2 : BLADERF_RX_X1, fmt, 64, 65536, 32, 3500));

    uint32_t v;
    CHECK(bladerf_config_gpio_read(dev, &v));
    /* never touch the wishbone bus without the flag: no slave = Nios stall */
    if (!(v & GPIO_WB_PRESENT)) { fprintf(stderr, "this bitstream has no channelizer\n"); goto out; }
    uint32_t id;
    CHECK(bladerf_wishbone_master_read(dev, REG_ID, &id));
    if (id != CHAN_ID) { fprintf(stderr, "wishbone ID 0x%08x is not the channelizer\n", id); goto out; }

    CHECK(wb_write(dev, REG_CTRL, 0));                    /* hold */
    for (int i = 0; i < KMAX; i++)
        CHECK(wb_write(dev, REG_LIST(i), i < K ? (uint32_t)sel[i] : 0));
    for (int j = 0; j < 2 * T_TAPS; j++)
        for (int r = 0; r < D; r += 2) {
            uint32_t lo = (uint32_t)h[r + j * D] & 0xFFFF;
            uint32_t hi = r + 1 < D ? (uint32_t)h[r + 1 + j * D] & 0xFFFF : 0;
            CHECK(wb_write(dev, REG_TAPS + 4 * (256 * j + r / 2), (hi << 16) | lo));
        }
    for (uint32_t a = REG_DROP; a <= REG_OUT; a += 4) CHECK(wb_write(dev, a, 0));

    CHECK(bladerf_config_gpio_read(dev, &v));
    v = (v & ~GPIO_RX_MUX_MASK) | ((uint32_t)RX_MUX_CHAN << GPIO_RX_MUX_SHIFT);
    CHECK(bladerf_config_gpio_write(dev, v));
    CHECK(bladerf_enable_module(dev, BLADERF_CHANNEL_RX(rxch), true));
    /* start the core last: frame 0 is then the first frame in the stream */
    CHECK(wb_write(dev, REG_CTRL, ctrl));

    /* --- files --- */
    if (rawf && !(raw = fopen(rawf, "wb"))) { perror(rawf); goto out; }
    if (prefix) {
        int nf = all ? 1 : K;
        files = calloc(nf, sizeof(FILE *));
        for (int k = 0; k < nf; k++) {
            char name[512];
            if (all) snprintf(name, sizeof name, "%s_all.sc16", prefix);
            else snprintf(name, sizeof name, "%s_k%d.sc16", prefix, sel[k]);
            if (!(files[k] = fopen(name, "wb"))) { perror(name); goto out; }
        }
    }

    struct parser ps = { .eight = eight, .log2m = log2m, .flen = spf, .step = all ? 1 << d : 1,
                         .pos = -1, .m_prev = -1, .files = files, .all = all, .K = K, .M = M };
    ps.fi = malloc(2 * spf);
    ps.fq = malloc(2 * spf);
    const unsigned BUF = 65536;
    void *buf = malloc(BUF * 4);
    while (ps.frames < nframes) {
        CHECK(bladerf_sync_rx(dev, buf, BUF, NULL, 5000));
        if (raw) fwrite(buf, eight ? 2 : 4, BUF, raw);
        for (unsigned s = 0; s < BUF; s++) {
            int i, q;
            if (eight) { i = ((int8_t *)buf)[2 * s]; q = ((int8_t *)buf)[2 * s + 1]; }
            else       { i = ((int16_t *)buf)[2 * s]; q = ((int16_t *)buf)[2 * s + 1]; }
            feed(&ps, i, q);
        }
    }

    uint32_t r_drop = 0, r_sat = 0, r_out = 0, r_st = 0;
    CHECK(bladerf_wishbone_master_read(dev, REG_DROP, &r_drop));
    CHECK(bladerf_wishbone_master_read(dev, REG_SAT, &r_sat));
    CHECK(bladerf_wishbone_master_read(dev, REG_OUT, &r_out));
    CHECK(bladerf_wishbone_master_read(dev, REG_STATUS, &r_st));
    fprintf(stderr, "%ld frames, %ld bad headers, %ld frames lost (%ld drop flags); "
            "FPGA: %u sent, %u dropped, %u saturations\n",
            ps.frames, ps.bad, ps.lost, ps.dropflags, r_out, r_drop, r_sat);
    status = (ps.bad || (!all && ps.lost)) ? 2 : 0;
out:
    if (dev) {
        bladerf_wishbone_master_write(dev, REG_CTRL, 0);
        uint32_t g;
        if (bladerf_config_gpio_read(dev, &g) == 0)
            bladerf_config_gpio_write(dev, g & ~GPIO_RX_MUX_MASK);
        bladerf_enable_module(dev, BLADERF_CHANNEL_RX(rx2 && !pair ? 1 : 0), false);
        bladerf_close(dev);
    }
    if (raw) fclose(raw);
    if (files) for (int k = 0; k < (all ? 1 : K); k++) if (files[k]) fclose(files[k]);
    free(h);
    return status;
}
