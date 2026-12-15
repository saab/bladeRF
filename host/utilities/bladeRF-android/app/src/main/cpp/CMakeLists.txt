# Native part of the bladeRF viewer app: libusb, libad936x and libbladeRF built
# from this tree for Android (static), and the processing ported from the
# Python viewers (fft frames, PDW processor, scanfft hop sorting), in one JNI
# library.
cmake_minimum_required(VERSION 3.22)
project(bladerfviewer C CXX)

set(REPO ${CMAKE_CURRENT_LIST_DIR}/../../../../../../..)
get_filename_component(REPO ${REPO} ABSOLUTE)
set(HOST ${REPO}/host)
set(LIBBLADERF ${HOST}/libraries/libbladeRF)
set(GEN ${CMAKE_CURRENT_BINARY_DIR}/gen)
add_compile_definitions(NUAND_MODIFICATIONS=1)   # as host/CMakeLists.txt

# ---------------------------------------------------------------------------
# libusb (release tarball, pinned)
# ---------------------------------------------------------------------------
include(FetchContent)
FetchContent_Declare(libusb
    URL https://github.com/libusb/libusb/releases/download/v1.0.30/libusb-1.0.30.tar.bz2
    URL_HASH SHA256=fea36f34f9156400209595e300840767ab1a385ede1dc7ee893015aea9c6dbaf
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
FetchContent_MakeAvailable(libusb)
set(LU ${libusb_SOURCE_DIR})
add_library(usb1 STATIC
    ${LU}/libusb/core.c ${LU}/libusb/descriptor.c ${LU}/libusb/hotplug.c ${LU}/libusb/io.c
    ${LU}/libusb/strerror.c ${LU}/libusb/sync.c ${LU}/libusb/os/linux_usbfs.c
    ${LU}/libusb/os/linux_netlink.c ${LU}/libusb/os/events_posix.c ${LU}/libusb/os/threads_posix.c)
target_include_directories(usb1 PRIVATE ${LU}/android PUBLIC ${LU}/libusb)
target_compile_options(usb1 PRIVATE -w)
target_link_libraries(usb1 PUBLIC log)

# ---------------------------------------------------------------------------
# generated headers of the host build
# ---------------------------------------------------------------------------
set(BLADERF_OS_LINUX 1)
set(BLADERF_OS_FREEBSD 0)
set(BLADERF_OS_OSX 0)
set(BLADERF_OS_WINDOWS 0)
set(BLADERF_BIG_ENDIAN 0)
set(HAVE_CLOCK_GETTIME 1)
configure_file(${HOST}/common/include/host_config.h.in ${GEN}/host_config.h @ONLY)
set(VERSION "2.6.1-android")
set(VERSION_INFO_MAJOR 2)
set(VERSION_INFO_MINOR 6)
set(VERSION_INFO_PATCH 1)
configure_file(${LIBBLADERF}/src/version.h.in ${GEN}/version.h @ONLY)
set(ENABLE_BACKEND_USB ON)
set(ENABLE_BACKEND_LIBUSB ON)
configure_file(${LIBBLADERF}/src/backend/backend_config.h.in ${GEN}/backend/backend_config.h @ONLY)

# ---------------------------------------------------------------------------
# libad936x: the no-OS sources with the patches the host build applies
# ---------------------------------------------------------------------------
set(NOOS_LOCAL ${REPO}/thirdparty/analogdevicesinc/no-OS_local)
set(NOOS_UP ${REPO}/thirdparty/analogdevicesinc/no-OS/ad9361/sw)
set(AD_GEN ${CMAKE_CURRENT_BINARY_DIR}/ad936x)
if(NOT EXISTS ${NOOS_UP}/ad9361.c)
    message(FATAL_ERROR "${NOOS_UP} missing: run 'git submodule update --init' in the repository")
endif()
if(NOT EXISTS ${AD_GEN}/.patched)
    file(MAKE_DIRECTORY ${AD_GEN})
    foreach(f ad9361.c ad9361.h ad9361_api.c ad9361_api.h ad9361_conv.c common.h util.c util.h)
        configure_file(${NOOS_UP}/${f} ${AD_GEN}/${f} COPYONLY)
    endforeach()
    find_program(PATCH_EXE patch REQUIRED)
    foreach(p 0001-0bba46e-nuand-modifications.patch 0002-0bba46e-pr-561.patch
              0003-0bba46e-pr-573.patch 0004-0bba46e-pr-598.patch
              0005-0bba46e-rm-ad9361_parse_fir.patch 0006-0bba46e-compilefix.patch)
        execute_process(COMMAND ${PATCH_EXE} -p3 INPUT_FILE ${NOOS_LOCAL}/patches/${p}
                        WORKING_DIRECTORY ${AD_GEN} OUTPUT_QUIET RESULT_VARIABLE rc ERROR_VARIABLE err)
        if(rc)
            message(FATAL_ERROR "ad936x: ${p} failed: ${err}")
        endif()
    endforeach()
    file(WRITE ${AD_GEN}/.patched "")
endif()

set(BLADERF_INCLUDES
    ${LIBBLADERF}/include ${LIBBLADERF}/src ${GEN}
    ${HOST}/common/include ${REPO}/firmware_common ${REPO}/fpga_common/include
    ${REPO}/thirdparty/lzma)

add_library(ad936x STATIC
    ${AD_GEN}/ad9361.c ${AD_GEN}/ad9361_api.c ${AD_GEN}/ad9361_conv.c ${AD_GEN}/util.c
    ${NOOS_LOCAL}/platform_bladerf2/platform.c ${NOOS_LOCAL}/platform_bladerf2/adc_core.c
    ${NOOS_LOCAL}/platform_bladerf2/dac_core.c ${REPO}/fpga_common/src/ad936x_params.c)
target_include_directories(ad936x PUBLIC ${NOOS_LOCAL}/platform_bladerf2 ${AD_GEN} ${BLADERF_INCLUDES})
target_compile_options(ad936x PRIVATE -DNUAND_MODIFICATIONS -Os -std=gnu11 -w)

# ---------------------------------------------------------------------------
# libbladeRF (libusb backend; Android open path in src/backend/usb/libusb.c)
# ---------------------------------------------------------------------------
set(FC ${REPO}/fpga_common/src)
set(HC ${HOST}/common/src)
set(LS ${LIBBLADERF}/src)
add_library(bladeRF STATIC
    ${FC}/ad936x_helpers.c ${FC}/bladerf2_common.c ${FC}/lms.c ${FC}/band_select.c
    ${LS}/board/bladerf2/bladerf2.c ${LS}/board/bladerf2/capabilities.c ${LS}/board/bladerf2/common.c
    ${LS}/board/bladerf2/compatibility.c ${LS}/board/bladerf2/rfic_fpga.c ${LS}/board/bladerf2/rfic_host.c
    ${LS}/backend/backend.c ${LS}/backend/usb/usb.c ${LS}/backend/usb/libusb.c
    ${LS}/backend/usb/nios_access.c ${LS}/backend/usb/nios_legacy_access.c
    ${LS}/driver/spi_flash.c ${LS}/driver/fx3_fw.c ${LS}/driver/fpga_trigger.c ${LS}/driver/si5338.c
    ${LS}/driver/ina219.c ${LS}/driver/dac161s055.c ${LS}/driver/smb_clock.c
    ${LS}/board/bladerf1/bladerf1.c ${LS}/board/bladerf1/capabilities.c ${LS}/board/bladerf1/compatibility.c
    ${LS}/board/bladerf1/calibration.c ${LS}/board/bladerf1/flash.c ${LS}/board/bladerf1/image.c
    ${LS}/board/board.c ${LS}/expansion/xb100.c ${LS}/expansion/xb200.c ${LS}/expansion/xb300.c
    ${LS}/streaming/async.c ${LS}/streaming/sync.c ${LS}/streaming/sync_worker.c ${LS}/init_fini.c
    ${LS}/helpers/timeout.c ${LS}/helpers/file.c ${LS}/helpers/version.c ${LS}/helpers/wallclock.c
    ${LS}/helpers/interleave.c ${LS}/helpers/configfile.c ${LS}/devinfo.c ${LS}/device_calibration.c
    ${LS}/bladerf.c
    ${REPO}/thirdparty/lzma/CpuArch.c ${REPO}/thirdparty/lzma/LzFind.c
    ${REPO}/thirdparty/lzma/LzFindOpt.c ${REPO}/thirdparty/lzma/LzmaEnc.c
    ${HC}/sha256.c ${HC}/conversions.c ${HC}/log.c ${HC}/parse.c ${HC}/range.c)
target_include_directories(bladeRF PUBLIC ${BLADERF_INCLUDES})
target_compile_definitions(bladeRF PRIVATE LOGGING_ENABLED HAVE_LIBUSB_GET_VERSION
    LIBBLADERF_SEARCH_PREFIX="/data/local/tmp" _GNU_SOURCE Z7_ST)
target_compile_options(bladeRF PRIVATE -std=gnu11 -w -include ${CMAKE_CURRENT_LIST_DIR}/android_compat.h)
target_link_libraries(bladeRF PUBLIC ad936x usb1 log)

# ---------------------------------------------------------------------------
# the app's JNI library
# ---------------------------------------------------------------------------
# VIEWER (from the Gradle flavor): fft or scanfft
if(VIEWER STREQUAL "fft")
    set(VIEWER_SRC fft_acq.cpp jni_fft.cpp)
elseif(VIEWER STREQUAL "scanfft")
    set(VIEWER_SRC scan_acq.cpp jni_scan.cpp)
else()
    message(FATAL_ERROR "VIEWER must be fft or scanfft")
endif()
add_library(bladerfviewer SHARED common.cpp crash.cpp ${VIEWER_SRC})
target_compile_features(bladerfviewer PRIVATE cxx_std_17)
target_compile_options(bladerfviewer PRIVATE -O3 -Wall -Wno-unused-function)
target_link_libraries(bladerfviewer PRIVATE bladeRF log)
