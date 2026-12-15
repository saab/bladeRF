# bladeRF FFT and bladeRF Scan for Android

Two phone apps, built from one project as Gradle flavors. They do what the
`bladeRF-fft-rx` and `bladeRF-scanfft` desktop viewers do, with a layout for
a phone. Both target the bladeRF 2.0 micro xA9 connected to the phone's
USB-C port (OTG; the phone powers the board).

| App | Package | FPGA revision | Covers |
|---|---|---|---|
| **bladeRF FFT** | `bladerf.fft` | `fft` | presets, normal / oversample modes, MIMO, bins aligned to the clock spurs, frame decimation, FPGA band-pass |
| **bladeRF Scan** | `bladerf.scanfft` | `scanfft` | presets, hop grid aligned to the clock spurs, fast lock profiles (preload with up to 8 hops), per-hop timing, recalibration |

Both share the display features: smoothing, peak hold, max per update, LO and
clock-spur hiding, spur maps, and a mean or peak waterfall with Auto / Manual
(and, in FFT, Full-span) colours. The pulse processor (PDW) of the desktop
FFT viewer is not part of the phone apps.

The shared code (plots, display, USB, settings widgets, native libbladeRF
build) is in `app/src/main`. Each app's model, settings and native bridge
are in `app/src/fft` and `app/src/scanfft`. CMake gets `-DVIEWER=fft|scanfft`.

## Using it

* Plug in the bladeRF. Android offers to open the app: allow USB access.
  Then press **Start** (bottom right).
* Two tabs above the bottom bar: **Spectrum** (traces against the dB scale
  on the left) and **Waterfall** (newest line at the top). They share the
  frequency axis, so zoom and cursor carry over. The app runs full screen;
  swipe from an edge to bring back the system bars.
* **Bottom bar:**
  * ☰ opens all settings;
  * quick chips open small sheets for the main settings:
    * FFT app: frequency (with step buttons), span, gain, FFT size, band-pass;
    * Scan app: preset, range, gain, FFT size;
  * Start / Stop.
* **Status line**, over the top of the plot: tap it for the full status, the
  timing and a gesture summary.
* **Gestures on the plot:**

  | Gesture | Action |
  |---|---|
  | drag sideways | pan the frequency (fling to coast) |
  | drag up / down | shift the dB scale (spectrum) |
  | pinch sideways | zoom the frequency |
  | pinch up / down | stretch the dB scale (spectrum) |
  | double tap | whole span (spectrum: dB scale fitted to the signal) |
  | tap | cursor with frequency, level, and Δ to the strongest signal; tap it again to clear |
  | long press + drag | move the band-pass (FFT app, band-pass on) |

* With a cursor set, **Center here** (FFT app) retunes to it.
* The dB scale fits itself when the span changes. Settings are kept between
  runs (desktop viewers start from defaults). Spur maps are stored in the
  app's private storage and are kept for each app.
* If an app crashes, the next start shows the crash report (Java stack trace,
  or native signal and backtrace) with a *Copy* button. adb is usually out of
  reach while the bladeRF holds the phone's USB port.

### USB 2 links

Many phones connect the bladeRF at High Speed (USB 2) only, about 32 MB/s
usable instead of about 330 MB/s. The app applies the same limits as the
desktop viewers:

* **FFT**: the frame decimation is raised automatically until the stream
  fits the link. The status line says so.
* **Scan**: every dwell is lengthened so each hop's frames fit the link. The
  timing text notes this. Sweeps are slower, but no hop is lost.

A phone may not keep up even at USB 3 speed. When the scan loses data
(dropped buffers, sequence gaps or bad headers within a second), it lowers its
USB limit by 30 % and re-times the dwells, down to 16 MB/s at most. The
timing text then says "lowered N x". The acquisition threads also run at a
raised priority, so Android keeps them on its fast cores.

## Building

The toolchain lives in `~/Android`:

| Part | Location / version |
|---|---|
| JDK | `~/Android/jdk` (Temurin 21; set as `org.gradle.java.home` in `~/.gradle/gradle.properties`) |
| SDK | `~/Android/Sdk`: platform 37.2, build-tools 37.0.0, NDK 28.2.13676358, CMake 3.31.6 |
| Gradle | wrapper (9.9.4), AGP 9.5.3, Kotlin / Compose |

```sh
cd host/utilities/bladeRF-android
echo "sdk.dir=$HOME/Android/Sdk" > local.properties   # once
./gradlew assembleDebug        # both apps; or assembleFftDebug / assembleScanfftDebug
~/Android/Sdk/platform-tools/adb install -r app/build/outputs/apk/fft/debug/app-fft-debug.apk
~/Android/Sdk/platform-tools/adb install -r app/build/outputs/apk/scanfft/debug/app-scanfft-debug.apk
```

The native library (`app/src/main/cpp`) builds the following, for arm64-v8a
only:

* libusb 1.0.30, downloaded once by CMake and checked by SHA-256;
* libbladeRF and the patched ad936x driver, from this repository;
* the acquisition and processing code, ported from the Python viewers.

### Bundled FPGA images

Each app bundles the newest `hdl/quartus/<rev>xA9-*/<rev>xA9.rbf` of its
revision. The source folder is listed in `assets/fpga/sources.txt`, and the
Settings → Info section shows it. To pick other images:

```sh
./gradlew assembleDebug -PfftRbf=/path/fftxA9.rbf -PscanfftRbf=/path/scanfftxA9.rbf
```

As on the desktop, the image is loaded into the FPGA's RAM when the running
revision differs. If the `scan` image is found instead of `scanfft` (no FFT
frames), the app reloads `scanfft` once.

### libbladeRF on Android

Android apps cannot scan the USB bus. They get a file descriptor from
`UsbManager`. `host/libraries/libbladeRF/src/backend/usb/libusb.c` has an
Android-only addition (`#ifdef __ANDROID__`) for this:

* `bladerf_set_android_usb_fd(fd)` makes the next `bladerf_open` wrap that
  descriptor with `libusb_wrap_sys_device`, without device discovery.
* The descriptor stays owned by the app, so the same one serves every reopen
  (for example after an FPGA load).

Other platforms are unchanged. A second fix in `helpers/file.c` applies to
all platforms: the home-directory lookup no longer dereferences a NULL
`getpwuid()` result. Android apps have no `$HOME`, and the app also sets
`HOME` to its own files folder.

## Testing

`test/` runs the app's native processing on the PC, side by side with the
Python viewers' code on the same synthetic input:

* the FFT frame parser, 16-bit and 8-bit;
* the scan frame accumulator, on `test_scanfft_proc.py`'s stream plus a late
  buffer.

```sh
cd test
g++ -O2 -std=c++17 -shared -fPIC -o libbvtest.so native_test.cpp \
    ../app/src/main/cpp/{fft_acq,scan_acq,common}.cpp \
    -I../../../libraries/libbladeRF/include -lbladeRF
python3 compare.py ./libbvtest.so
```

`./gradlew testScanfftDebugUnitTest` checks the Kotlin hop grid and frequency
alignment against values from `rx_hop_host.hop_grid` and `align_freq`.
