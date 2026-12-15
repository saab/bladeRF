// Shared by the fft and scanfft acquisitions: port of the device part of
// host/utilities/viewer-common/bladerf_common.py (libbladeRF access, FPGA
// revision detection and loading, AD9361 RX FIR).
#pragma once

#include <libbladeRF.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <functional>
#include <stdexcept>
#include <string>

extern "C" void bladerf_set_android_usb_fd(intptr_t fd);

namespace bv {

struct BladeError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

void check(int status, const std::string &what);
std::string strerror(int status);
std::string fmt(const char *f, ...) __attribute__((format(printf, 1, 2)));

inline double now_s() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

constexpr bladerf_channel RX(int ch) { return (ch << 1) | 0; }

// config_gpio readback bit 6: a wishbone slave sits behind the Nios bridge.
// Never touch the bus without it (no slave = Nios stall).
constexpr uint32_t GPIO_WB_PRESENT = 1u << 6;
constexpr int GPIO_RX_MUX_SHIFT = 8;
constexpr uint32_t GPIO_RX_MUX_MASK = 0x7u << 8;
constexpr uint32_t RX_MUX_CUSTOM = 5;
// on-FPGA FFT config_gpio fields (hdl/fpga/ip/nuand/synthesis/fft/README.md)
constexpr int GPIO_FFT_SHIFT = 22;
constexpr uint32_t GPIO_FFT_MASK = 0x3Fu << 22;
constexpr uint32_t GPIO_FFT_WB = 1u << 29;
constexpr int LOG2N_MAX = 12;
constexpr int FRAC_BITS = 2;
constexpr double BH_GAIN = 0.35875;      // coherent gain of the Blackman-Harris window

constexpr uint32_t ID_FFT_BPF = 0x42504631;      // "BPF1"
constexpr uint32_t ID_CHANNELIZER = 0x50464231;  // "PFB1"
constexpr uint32_t ID_HOP = 0x484F5031;          // "HOP1": scan and scanfft

uint32_t gpio_read(bladerf *dev);
void gpio_write(bladerf *dev, uint32_t v);
uint32_t wb_read(bladerf *dev, uint32_t adr);
void wb_write(bladerf *dev, uint32_t adr, uint32_t v);

// "fft", "channelizer", "scan/scanfft" or "" (another image or none)
std::string revision(bladerf *dev);

// Open the bladeRF (the USB fd the app holds) running revision `rev`. The
// bundled bitstream `fpga` is loaded (RAM only) when the FPGA runs another
// revision, or always with `force`; the device is then reopened so
// libbladeRF initializes the RFIC for the new image.
bladerf *open_device(int fd, const std::string &rev, const std::string &fpga, bool force,
                     const std::function<void(const std::string &)> &phase, std::string &note);

// USB budget for the RX stream, by bus speed (bytes/s)
double usb_budget(bladerf *dev);
// Raises the calling thread's priority (Android otherwise tends to run
// background threads on the slow cores). Threads it creates afterwards, such
// as libusb's and libbladeRF's stream workers, inherit it. -> success
bool boost_thread();
const char *usb_speed_name(bladerf *dev);

// AD9361 RX FIR after the sample rate is set -> changed (restore due)
bool set_rx_fir(bladerf *dev, bool bypass, double rate, bool oversample, std::string &note);
void restore_rx_fir(bladerf *dev);

std::string json_escape(const std::string &s);

}  // namespace bv
