#include "common.h"

#include <sys/resource.h>
#include <unistd.h>

#include <cstdarg>
#include <cstdio>
#include <vector>

namespace bv {

std::string strerror(int status) { return bladerf_strerror(status); }

void check(int status, const std::string &what) {
    if (status < 0) throw BladeError(what + ": " + strerror(status));
}

std::string fmt(const char *f, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, f);
    vsnprintf(buf, sizeof buf, f, ap);
    va_end(ap);
    return buf;
}

uint32_t gpio_read(bladerf *dev) {
    uint32_t v = 0;
    check(bladerf_config_gpio_read(dev, &v), "config_gpio_read");
    return v;
}

void gpio_write(bladerf *dev, uint32_t v) { check(bladerf_config_gpio_write(dev, v), "config_gpio_write"); }

uint32_t wb_read(bladerf *dev, uint32_t adr) {
    uint32_t v = 0;
    check(bladerf_wishbone_master_read(dev, adr, &v), fmt("wishbone read %#x", adr));
    return v;
}

void wb_write(bladerf *dev, uint32_t adr, uint32_t v) {
    check(bladerf_wishbone_master_write(dev, adr, v), fmt("wishbone write %#x", adr));
}

std::string revision(bladerf *dev) {
    uint32_t g = 0;
    if (bladerf_config_gpio_read(dev, &g) < 0 || !(g & GPIO_WB_PRESENT)) return "";
    uint32_t id = 0;
    if (bladerf_wishbone_master_read(dev, 0, &id) < 0) return "";
    if (id == ID_FFT_BPF) return "fft";
    if (id == ID_CHANNELIZER) return "channelizer";
    if (id == ID_HOP) return "scan/scanfft";
    return "";
}

static bool matches(const std::string &got, const std::string &rev) {
    return got == rev || (got == "scan/scanfft" && (rev == "scan" || rev == "scanfft"));
}

static std::string basename(const std::string &p) {
    auto k = p.find_last_of('/');
    return k == std::string::npos ? p : p.substr(k + 1);
}

bladerf *open_device(int fd, const std::string &rev, const std::string &fpga, bool force,
                     const std::function<void(const std::string &)> &phase, std::string &note) {
    bladerf *dev = nullptr;
    note.clear();
    bladerf_set_android_usb_fd(fd);
    phase("opening device");
    check(bladerf_open(&dev, nullptr), "open");
    try {
        if (!force && matches(revision(dev), rev)) return dev;
        if (fpga.empty()) throw BladeError("the FPGA is not the \"" + rev + "\" revision and no bitstream is bundled");
        phase("loading FPGA image " + basename(fpga));
        check(bladerf_load_fpga(dev, fpga.c_str()), "load_fpga " + basename(fpga));
        bladerf_close(dev);
        dev = nullptr;
        check(bladerf_open(&dev, nullptr), "reopen");
        std::string got = revision(dev);
        if (!matches(got, rev))
            throw BladeError(basename(fpga) + " is not the " + rev + " revision" + (got.empty() ? "" : " (" + got + ")"));
        note = "loaded " + basename(fpga) + " (RAM only)";
        return dev;
    } catch (...) {
        if (dev) bladerf_close(dev);
        throw;
    }
}

bool boost_thread() {
    // -19 = Android's THREAD_PRIORITY_URGENT_AUDIO, allowed for app threads
    return setpriority(PRIO_PROCESS, (id_t)gettid(), -19) == 0;
}

double usb_budget(bladerf *dev) {
    // SuperSpeed: measured on the desktop, 2 x 40 MSPS 16-bit streams cleanly.
    // High speed (USB 2 port or cable): the FX3 sustains about 35-40 MB/s.
    return bladerf_device_speed(dev) == BLADERF_DEVICE_SPEED_SUPER ? 330e6 : 32e6;
}

const char *usb_speed_name(bladerf *dev) {
    switch (bladerf_device_speed(dev)) {
        case BLADERF_DEVICE_SPEED_SUPER: return "USB 3";
        case BLADERF_DEVICE_SPEED_HIGH: return "USB 2";
        default: return "USB ?";
    }
}

// RX FIR: libbladeRF's default (DEC1) lifts the band edges by 4-6 dB;
// bypassed, the band is flat within 1.5 dB. Below 2.08 MSPS the FIR must
// decimate (DEC4) and stays; in oversample mode it is left alone.
constexpr double RXFIR_MIN_RATE = 2083334;

bool set_rx_fir(bladerf *dev, bool bypass, double rate, bool oversample, std::string &note) {
    if (oversample) {
        note = "RX FIR unchanged (oversample)";
        return false;
    }
    if (rate < RXFIR_MIN_RATE) {
        note = "RX FIR DEC4 (rate < 2.08 MSPS)";
        return false;
    }
    int st = bladerf_set_rfic_rx_fir(dev, bypass ? BLADERF_RFIC_RXFIR_BYPASS : BLADERF_RFIC_RXFIR_DEC1);
    if (st < 0) {
        note = "RX FIR n/a (" + strerror(st) + ")";
        return false;
    }
    note = bypass ? "RX FIR bypassed" : "RX FIR DEC1";
    return bypass;
}

void restore_rx_fir(bladerf *dev) { bladerf_set_rfic_rx_fir(dev, BLADERF_RFIC_RXFIR_DEC1); }

std::string json_escape(const std::string &s) {
    std::string o;
    for (char c : s) {
        if (c == '"' || c == '\\') o += '\\', o += c;
        else if (c == '\n') o += "\\n";
        else if ((unsigned char)c < 0x20) o += ' ';
        else o += c;
    }
    return o;
}

}  // namespace bv
