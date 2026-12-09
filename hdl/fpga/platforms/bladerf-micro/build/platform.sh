#!/usr/bin/env bash

# FX3 PLL
echo "Build FX3 PLL"
ip-generate \
    --output-directory="fx3_pll" \
    --output-name="fx3_pll" \
    --remove-qsys-generate-warning \
    --file-set=QUARTUS_SYNTH \
    --language=VHDL \
    --component-name="altera_pll" \
    --part=${DEVICE} \
    --component-param=gui_pll_mode="Integer-N PLL" \
    --component-param=gui_operation_mode="source synchronous" \
    --component-param=gui_pll_auto_reset="On" \
    --component-param=gui_use_locked="True" \
    --component-param=gui_number_of_clocks="1" \
    --component-param=gui_reference_clock_frequency="100.0 MHz" \
    --component-param=gui_output_clock_frequency0="100.0 MHz" \
    --component-param=gui_phase_shift0="-3420 ps" \
    --component-param=gui_duty_cycle0="50%" \

# System PLL
echo "Build System PLL"
ip-generate \
    --output-directory="system_pll" \
    --output-name="system_pll" \
    --remove-qsys-generate-warning \
    --file-set=QUARTUS_SYNTH \
    --language=VHDL \
    --component-name="altera_pll" \
    --part=${DEVICE} \
    --component-param=gui_pll_mode="Integer-N PLL" \
    --component-param=gui_operation_mode="normal" \
    --component-param=gui_pll_auto_reset="On" \
    --component-param=gui_use_locked="True" \
    --component-param=gui_number_of_clocks="1" \
    --component-param=gui_reference_clock_frequency="38.4 MHz" \
    --component-param=gui_output_clock_frequency0="80.0 MHz" \
    --component-param=gui_phase_shift0="0.0 ps" \
    --component-param=gui_duty_cycle0="50%" \


# FFT core PLL (fft and scanfft revisions): 38.4 MHz * 26 / 8 = 124.8 MHz,
# above the 122.88 MSPS peak FFT input rate. See fft_rx_cdc.vhd.
if [ "${rev}" == "scanfft" ] && [ "${size}" != "A9" ]; then
    echo "Error: the scanfft revision targets the xA9 only (got ${size})" >&2
    exit 1
fi
if [ "${rev}" == "fft" ] || [ "${rev}" == "scanfft" ]; then
echo "Build FFT PLL"
ip-generate \
    --output-directory="fft_pll" \
    --output-name="fft_pll" \
    --remove-qsys-generate-warning \
    --file-set=QUARTUS_SYNTH \
    --language=VHDL \
    --component-name="altera_pll" \
    --part=${DEVICE} \
    --component-param=gui_pll_mode="Integer-N PLL" \
    --component-param=gui_operation_mode="normal" \
    --component-param=gui_pll_auto_reset="On" \
    --component-param=gui_use_locked="True" \
    --component-param=gui_number_of_clocks="1" \
    --component-param=gui_reference_clock_frequency="38.4 MHz" \
    --component-param=gui_output_clock_frequency0="124.8 MHz" \
    --component-param=gui_phase_shift0="0.0 ps" \
    --component-param=gui_duty_cycle0="50%"
fi

# Channelizer core PLL (channelizer revision, xA9 only): 124.8 MHz, as for
# the FFT. See chan_rx_cdc.vhd.
if [ "${rev}" == "channelizer" ]; then
if [ "${size}" != "A9" ]; then
    echo "Error: the channelizer revision targets the xA9 only (got ${size})" >&2
    exit 1
fi
echo "Build channelizer PLL"
ip-generate \
    --output-directory="chan_pll" \
    --output-name="chan_pll" \
    --remove-qsys-generate-warning \
    --file-set=QUARTUS_SYNTH \
    --language=VHDL \
    --component-name="altera_pll" \
    --part=${DEVICE} \
    --component-param=gui_pll_mode="Integer-N PLL" \
    --component-param=gui_operation_mode="normal" \
    --component-param=gui_pll_auto_reset="On" \
    --component-param=gui_use_locked="True" \
    --component-param=gui_number_of_clocks="1" \
    --component-param=gui_reference_clock_frequency="38.4 MHz" \
    --component-param=gui_output_clock_frequency0="124.8 MHz" \
    --component-param=gui_phase_shift0="0.0 ps" \
    --component-param=gui_duty_cycle0="50%"
fi
