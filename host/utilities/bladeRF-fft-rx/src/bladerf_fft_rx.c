/*
 * bladerf_fft_rx.c - host side for the RX_MUX_FFT gateware.
 *
 * Configures the FFT through config_gpio, streams FFT frames with the normal
 * libbladeRF sync interface, validates headers and writes an averaged power
 * spectrum (dBFS per bin) to stdout as "freq_hz power_db" lines.
 *
 * Build:  cc -O2 -o bladerf_fft_rx bladerf_fft_rx.c -lbladeRF -lm
 *
 * Usage:  bladerf_fft_rx [-f Hz] [-s Hz] [-g dB] [-n log2N] [-w] [-d 0..3]
 *                        [-a frames] [-m] [-o] [-p] [-b offset:bw]
 *   -n  FFT size, 6..12 (default 12 = 4096)
 *   -w  Blackman-Harris window (default: rectangular)
 *   -d  frame decimation code: keep 1 of 4^d frames
 *   -a  number of frames to average (default 64)
 *   -m  2x2 MIMO (two RX channels, lockstep)
 *   -o  oversample feature: up to 122.88 MSPS, SC8_Q7 (8-bit) format
 *   -p  pair mode (config_gpio[29]): slot 0/1 carry one channel; up to
 *       61.44 MSPS per slot, not combinable with -o
 *   -b  band-pass in front of the FFT: pass band centred at <offset> Hz from
 *       -f, <bw> Hz wide (-6 dB edges), e.g. -b 5e6:2e6. Needs a bitstream
 *       with the band-pass (config_gpio readback bit 6); without -b the
 *       filter is bypassed.
 */
#include <libbladeRF.h>
#include <getopt.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define RX_MUX_FFT        5
#define GPIO_RX_MUX_SHIFT 8
#define GPIO_RX_MUX_MASK  (0x7u << GPIO_RX_MUX_SHIFT)
#define GPIO_FFT_SHIFT    22
#define GPIO_FFT_MASK     (0x3Fu << GPIO_FFT_SHIFT)
#define GPIO_FFT_WB       (1u << 29)
#define FFT_LOG2N_MAX     12
#define FRAC_BITS         2       /* datapath LSB = 2^-2 ADC LSB */

/* FFT band-pass (fft_bpf_regs.vhd), wishbone byte addresses */
#define GPIO_BPF_PRESENT  (1u << 6)       /* config_gpio readback */
#define BPF_REG_ID        0x000
#define BPF_REG_INFO      0x004
#define BPF_REG_CTRL      0x008
#define BPF_REG_COMMIT    0x00C
#define BPF_REG_COEF(m)   (0x400 + 4 * (m))
#define BPF_ID            0x42504631u     /* "BPF1" */
#define BPF_KAISER_BETA   7.0             /* ~70 dB stop band */

#define CHECK(x) do { int s_ = (x); if (s_ < 0) { \
    fprintf(stderr, "%s: %s\n", #x, bladerf_strerror(s_)); goto out; } } while (0)

struct parser {
    int n, eight, hdr_words;
    long pos;            /* word index inside the current frame, -1 = hunting */
    int prev[2][2];      /* last two words while hunting */
    int exp;
    uint16_t seq;
    double *acc;         /* accumulated power per output position */
    long frames, bad;
    int midstream;       /* started mid-frame: ignore bad headers before the first frame */
};

/* Feed one complex word; returns 1 when a frame was completed */
static int parse_word(struct parser *p, int i, int q, int *w, int nw)
{
    (void)nw;
    if (p->pos < 0) {
        /* Hunt: header word 0 */
        int is_magic = p->eight ? ((i & 0xFF) == 0xF0 && (q & 0xFF) == 0x0F)
                                : ((i & 0xFFFF) == 0xF00F);
        if (is_magic) { p->pos = 1; w[0] = i; w[1] = q; }
        return 0;
    }
    if (p->pos < p->hdr_words) {
        w[2 * p->pos] = i; w[2 * p->pos + 1] = q;
        p->pos++;
        if (p->pos == p->hdr_words) {
            int ok, log2n;
            if (!p->eight) {
                uint16_t seq = w[1] & 0xFFFF, h1 = w[2] & 0xFFFF;
                ok = ((uint16_t)~(seq ^ h1) == (uint16_t)(w[3] & 0xFFFF)) && (h1 >> 12) == 0xA;
                log2n = (h1 >> 8) & 0xF; p->exp = h1 & 0x1F; p->seq = seq;
            } else {
                uint8_t s0 = w[2], s1 = w[3], i2 = w[4], q2 = w[5];
                ok = ((uint8_t)~(s0 ^ i2) == (uint8_t)w[6]) && ((uint8_t)~(s1 ^ q2) == (uint8_t)w[7])
                     && (q2 >> 5) == 0x5;
                log2n = i2 >> 4; p->exp = q2 & 0x1F; p->seq = s0 | (s1 << 8);
            }
            if (!ok || (1 << log2n) != p->n) {
                if (p->frames > 0 || !p->midstream) p->bad++;
                p->pos = -1;
            }
        }
        return 0;
    }
    /* Payload: value = word * 2^exp * 2^-FRAC_BITS (in ADC LSB units) */
    double sc = ldexp(1.0, p->exp - FRAC_BITS);
    double re = i * sc, im = q * sc;
    p->acc[p->pos] += re * re + im * im;
    if (++p->pos == p->n) { p->frames++; p->pos = -1; return 1; }
    return 0;
}

/* Modified Bessel function I0 (power series) for the Kaiser window */
static double bessel_i0(double x)
{
    double sum = 1.0, term = 1.0;
    for (int k = 1; k < 50; k++) {
        term *= (x / (2.0 * k)) * (x / (2.0 * k));
        sum += term;
        if (term < 1e-12 * sum) break;
    }
    return sum;
}

/* Kaiser-windowed sinc low-pass of width bw shifted to f0 (both cycles/sample).
 * Writes g[m], m = 0..half, as Q15 (gi << 16 | gr). Same algorithm as
 * hdl/fpga/ip/nuand/synthesis/fft/sim/bpf_model.py. */
static void bpf_design(double f0, double bw, int half, uint32_t *word)
{
    double lp[256], sum = 0.0, fc = bw / 2.0 > 0.5 ? 0.5 : bw / 2.0;
    for (int m = 0; m <= half; m++) {
        double r = (double)m / (half + 1);
        double sinc = m == 0 ? 1.0 : sin(2 * M_PI * fc * m) / (2 * M_PI * fc * m);
        lp[m] = 2 * fc * sinc * bessel_i0(BPF_KAISER_BETA * sqrt(1 - r * r))
                / bessel_i0(BPF_KAISER_BETA);
        sum += m == 0 ? lp[m] : 2 * lp[m];
    }
    for (int m = 0; m <= half; m++) {
        double a = lp[m] / sum, ph = 2 * M_PI * f0 * m;
        long gr = lround(a * cos(ph) * 32768.0), gi = m == 0 ? 0 : lround(a * sin(ph) * 32768.0);
        gr = gr > 32767 ? 32767 : gr < -32768 ? -32768 : gr;
        gi = gi > 32767 ? 32767 : gi < -32768 ? -32768 : gi;
        word[m] = ((uint32_t)(gi & 0xFFFF) << 16) | (uint32_t)(gr & 0xFFFF);
    }
}

/* Load and enable (bw > 0) or bypass (bw == 0) the band-pass. Returns 0 if
 * done, 1 if the bitstream has no band-pass, < 0 on error. */
static int bpf_setup(struct bladerf *dev, double f0, double bw)
{
    uint32_t gpio, id, info, word[256];
    int s = bladerf_config_gpio_read(dev, &gpio);
    if (s < 0) return s;
    /* never touch the wishbone bus without the flag: no slave = Nios stall */
    if (!(gpio & GPIO_BPF_PRESENT)) return 1;
    if ((s = bladerf_wishbone_master_read(dev, BPF_REG_ID, &id)) < 0) return s;
    if (id != BPF_ID) {
        fprintf(stderr, "band-pass: unexpected ID 0x%08x\n", id);
        return 1;
    }
    if ((s = bladerf_wishbone_master_read(dev, BPF_REG_INFO, &info)) < 0) return s;
    int half = info & 0xFF;
    if (bw > 0) {
        bpf_design(f0, bw, half, word);
        for (int m = 0; m <= half; m++)
            if ((s = bladerf_wishbone_master_write(dev, BPF_REG_COEF(m), word[m])) < 0) return s;
        if ((s = bladerf_wishbone_master_write(dev, BPF_REG_COMMIT, 1)) < 0) return s;
    }
    return bladerf_wishbone_master_write(dev, BPF_REG_CTRL, bw > 0 ? 1 : 0);
}

int main(int argc, char **argv)
{
    uint64_t freq = 2440000000ull;
    unsigned rate = 30720000, log2n = 12, decim = 0, avg = 64;
    int gain = 30, win = 0, mimo = 0, over = 0, pair = 0, c, nch, status = 1;
    double bp_off = 0.0, bp_bw = 0.0;
    struct bladerf *dev = NULL;
    while ((c = getopt(argc, argv, "f:s:g:n:wd:a:mopb:")) != -1) {
        switch (c) {
        case 'f': freq = strtoull(optarg, NULL, 0); break;
        case 's': rate = strtoul(optarg, NULL, 0); break;
        case 'g': gain = atoi(optarg); break;
        case 'n': log2n = atoi(optarg); break;
        case 'w': win = 1; break;
        case 'd': decim = atoi(optarg) & 3; break;
        case 'a': avg = atoi(optarg); break;
        case 'm': mimo = 1; break;
        case 'o': over = 1; break;
        case 'p': pair = 1; break;
        case 'b':
            if (sscanf(optarg, "%lf:%lf", &bp_off, &bp_bw) != 2 || bp_bw <= 0) {
                fprintf(stderr, "-b expects <offset_hz>:<bw_hz>, bw > 0\n");
                return 1;
            }
            break;
        default: return 1;
        }
    }
    if (log2n < 6 || log2n > FFT_LOG2N_MAX) { fprintf(stderr, "-n must be 6..12\n"); return 1; }
    if (over && pair) {
        /* pair mode feeds the FFT core two samples per slot-0 sample; with
         * OVERSAMPLE that exceeds the 124.8 MHz FFT core clock */
        fprintf(stderr, "-p cannot be combined with -o (use -o alone for 122.88 MSPS)\n");
        return 1;
    }
    if (bp_bw > 0 && (fabs(bp_off) > rate / 2.0 || bp_bw > rate)) {
        fprintf(stderr, "-b: offset must be within +/- rate/2 and bw <= rate\n");
        return 1;
    }
    nch = (mimo || pair) ? 2 : 1;
    unsigned n = 1u << log2n;

    CHECK(bladerf_open(&dev, NULL));
    if (over)
        CHECK(bladerf_enable_feature(dev, BLADERF_FEATURE_OVERSAMPLE, true));
    for (int ch = 0; ch < (mimo ? 2 : 1); ch++) {
        bladerf_channel bch = BLADERF_CHANNEL_RX(ch);
        CHECK(bladerf_set_frequency(dev, bch, freq));
        CHECK(bladerf_set_sample_rate(dev, bch, rate, NULL));
        CHECK(bladerf_set_gain(dev, bch, gain));
    }

    bladerf_format fmt = over ? BLADERF_FORMAT_SC8_Q7 : BLADERF_FORMAT_SC16_Q11;
    CHECK(bladerf_sync_config(dev, nch == 2 ? BLADERF_RX_X2 : BLADERF_RX_X1, fmt,
                              32, 32768, 16, 3500));

    /* RX mux = FFT, FFT config bits. Done after sync_config (which sets the
     * 8-bit mode bit); the gateware keeps bits 29 and 27:22 across readback. */
    uint32_t gpio;
    CHECK(bladerf_config_gpio_read(dev, &gpio));
    gpio &= ~(GPIO_RX_MUX_MASK | GPIO_FFT_MASK | GPIO_FFT_WB);
    gpio |= (uint32_t)RX_MUX_FFT << GPIO_RX_MUX_SHIFT;
    gpio |= ((FFT_LOG2N_MAX - log2n) | (win << 3) | (decim << 4)) << GPIO_FFT_SHIFT;
    if (pair) gpio |= GPIO_FFT_WB;
    CHECK(bladerf_config_gpio_write(dev, gpio));

    CHECK(bladerf_enable_module(dev, BLADERF_RX, true));

    /* Band-pass, after the RX enable: that pulses the FPGA reset, which clears
     * the band-pass enable. Offset/bw normalised to the FFT input rate (as the bin
     * frequencies below). Without -b, bypass it if present. */
    int bs = bpf_setup(dev, bp_off / rate, bp_bw / rate);
    CHECK(bs);
    if (bs == 1 && bp_bw > 0) {
        fprintf(stderr, "-b: this bitstream has no FFT band-pass\n");
        goto out;
    }
    if (bp_bw > 0)
        fprintf(stderr, "band-pass: %.0f Hz +/- %.0f Hz\n", (double)freq + bp_off, bp_bw / 2);

    struct parser ps[2];
    int hw[2][8];
    int nstreams = pair ? 1 : nch;
    for (int k = 0; k < nstreams; k++) {
        memset(&ps[k], 0, sizeof ps[k]);
        ps[k].n = n; ps[k].eight = over; ps[k].hdr_words = over ? 4 : 2; ps[k].pos = -1;
        ps[k].acc = calloc(n, sizeof(double));
        ps[k].midstream = bp_bw > 0;
    }

    const unsigned BUF = 32768;
    void *buf = malloc(BUF * 4);
    /* Drop what was queued before the band-pass was switched on; the parser
     * then starts mid-frame, so the hunt for the first header is not counted
     * as bad headers (below). */
    if (bp_bw > 0)
        for (int b = 0; b < 64; b++)
            CHECK(bladerf_sync_rx(dev, buf, BUF, NULL, 5000));
    while (ps[0].frames < (long)avg) {
        CHECK(bladerf_sync_rx(dev, buf, BUF, NULL, 5000));
        for (unsigned s = 0; s < BUF; s++) {
            int i, q;
            if (over) { i = ((int8_t *)buf)[2 * s]; q = ((int8_t *)buf)[2 * s + 1]; }
            else      { i = ((int16_t *)buf)[2 * s]; q = ((int16_t *)buf)[2 * s + 1]; }
            /* MIMO: samples alternate ch0, ch1. Pair mode: they are
             * consecutive words of one stream. */
            int k = (nstreams == 2) ? (int)(s & 1) : 0;
            parse_word(&ps[k], i, q, hw[k], 8);
        }
    }

    /* Output: averaged power in dB relative to a full-scale ADC sinusoid
     * (2048 LSB) with the coherent gain of the window removed. */
    double cg = win ? 0.35875 : 1.0;
    double ref = 2048.0 * n * cg;
    for (int k = 0; k < nstreams; k++) {
        fprintf(stderr, "stream %d: %ld frames, %ld bad headers, last seq %u, last exp %d\n",
                k, ps[k].frames, ps[k].bad, ps[k].seq, ps[k].exp);
        printf("# stream %d\n", k);
        for (unsigned j = ps[k].hdr_words; j < n; j++) {
            double f = (double)freq + ((double)j - n / 2.0) * rate / n;
            double p = ps[k].acc[j] / ps[k].frames;
            printf("%.0f %.2f\n", f, 10.0 * log10(p / (ref * ref) + 1e-30));
        }
    }
    status = 0;
out:
    if (dev) {
        uint32_t g;
        if (bladerf_config_gpio_read(dev, &g) == 0) {       /* back to baseband */
            g &= ~(GPIO_RX_MUX_MASK | GPIO_FFT_MASK | GPIO_FFT_WB);
            bladerf_config_gpio_write(dev, g);
        }
        bpf_setup(dev, 0, 0);                                /* bypass */
        bladerf_enable_module(dev, BLADERF_RX, false);
        bladerf_close(dev);
    }
    return status;
}
