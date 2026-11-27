-- fft_pkg.vhd
-- Shared types, constants and elaboration-time ROM generators for the
-- bladeRF 2.0 micro streaming FFT (radix-2 single-path delay feedback, DIF).
--
-- Numeric conventions
--   * Input samples are 12-bit two's complement (AD9361 ADC) carried in the
--     16-bit sample_stream_t fields.
--   * After the window multiply the datapath carries FRAC_BITS fractional bits,
--     i.e. one datapath LSB = 2^-FRAC_BITS input LSB.
--   * No scaling is applied inside the FFT; each stage grows by one bit.
--     The reorder stage applies block floating point (one exponent per frame).
--   * Twiddles and window coefficients are 18-bit signed, scaled by 2^17.

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;
    use ieee.math_real.all;

package fft_pkg is

    constant COEF_W     : natural := 18;   -- twiddle / window coefficient width
    constant COEF_FRAC  : natural := 17;   -- coefficient fractional bits
    constant IN_W       : natural := 12;   -- ADC sample width
    constant FRAC_BITS  : natural := 2;    -- extra fractional bits after window
    constant DW0        : natural := IN_W + FRAC_BITS;  -- windowed sample width
    constant MIN_LOG2N  : natural := 6;    -- smallest supported FFT (64 points)

    -- Header constants (two words replace bins -N/2 and -N/2+1)
    constant HDR_MAGIC  : std_logic_vector(15 downto 0) := x"F00F";
    constant HDR_NIBBLE : std_logic_vector(3 downto 0)  := x"A";

    -- Width of the data entering stage s (stage 0 = first, longest delay)
    function stage_in_w(s : natural) return natural;

    -- Bit reversal of the low 'bits' bits of x
    function bitrev(x : unsigned; bits : natural) return unsigned;

    -- Round-half-up arithmetic right shift
    function round_shift(x : signed; sh : natural; w : natural) return signed;

    -- Saturate a signed value to w bits
    function saturate(x : signed; w : natural) return signed;

    -- Coefficient ROM type and generators
    type coef_rom_t is array(natural range <>) of signed(COEF_W-1 downto 0);
    function gen_cos(depth : natural) return coef_rom_t;   -- cos(2*pi*n/(2*depth))
    function gen_msin(depth : natural) return coef_rom_t;  -- -sin(2*pi*n/(2*depth))
    function gen_window(n : natural) return coef_rom_t;    -- 4-term Blackman-Harris

    function clog2(x : natural) return natural;

    -- Quartus does not support the VHDL-2008 predefined maximum()
    function imax(a, b : integer) return integer;

end package;

package body fft_pkg is

    function stage_in_w(s : natural) return natural is
    begin
        -- One guard bit at the input covers the sqrt(2) growth of the complex
        -- multiply; each butterfly adds one bit.
        return DW0 + 1 + s;
    end function;

    function bitrev(x : unsigned; bits : natural) return unsigned is
        variable rv : unsigned(x'length-1 downto 0) := (others => '0');
        variable xv : unsigned(x'length-1 downto 0) := x;
    begin
        for i in 0 to bits-1 loop
            rv(i) := xv(bits-1-i);
        end loop;
        return rv;
    end function;

    function saturate(x : signed; w : natural) return signed is
        constant MAXV : signed(x'length-1 downto 0) := resize(to_signed(2**(w-1)-1, w+1), x'length);
        constant MINV : signed(x'length-1 downto 0) := resize(to_signed(-(2**(w-1)), w+1), x'length);
    begin
        if x > MAXV then
            return MAXV(w-1 downto 0);
        elsif x < MINV then
            return MINV(w-1 downto 0);
        else
            return resize(x, w);
        end if;
    end function;

    function round_shift(x : signed; sh : natural; w : natural) return signed is
        variable t : signed(x'length downto 0);
    begin
        if sh = 0 then
            return resize(x, w);
        end if;
        t := resize(x, x'length+1) + shift_left(to_signed(1, x'length+1), sh-1);
        return resize(shift_right(t, sh), w);
    end function;

    function clog2(x : natural) return natural is
        variable r : natural := 0;
        variable v : natural := 1;
    begin
        while v < x loop
            v := v * 2;
            r := r + 1;
        end loop;
        return r;
    end function;

    function imax(a, b : integer) return integer is
    begin
        if a > b then
            return a;
        end if;
        return b;
    end function;

    function q17(v : real) return signed is
        variable i : integer;
    begin
        i := integer(round(v * real(2**COEF_FRAC)));
        if i > 2**COEF_FRAC - 1 then
            i := 2**COEF_FRAC - 1;          -- 1.0 is not representable
        elsif i < -(2**COEF_FRAC) then
            i := -(2**COEF_FRAC);
        end if;
        return to_signed(i, COEF_W);
    end function;

    function gen_cos(depth : natural) return coef_rom_t is
        variable rv : coef_rom_t(0 to depth-1);
    begin
        for n in 0 to depth-1 loop
            rv(n) := q17(cos(MATH_PI * real(n) / real(depth)));
        end loop;
        return rv;
    end function;

    function gen_msin(depth : natural) return coef_rom_t is
        variable rv : coef_rom_t(0 to depth-1);
    begin
        for n in 0 to depth-1 loop
            rv(n) := q17(-sin(MATH_PI * real(n) / real(depth)));
        end loop;
        return rv;
    end function;

    function gen_window(n : natural) return coef_rom_t is
        variable rv : coef_rom_t(0 to n-1);
        variable p  : real;
        constant A0 : real := 0.35875;
        constant A1 : real := 0.48829;
        constant A2 : real := 0.14128;
        constant A3 : real := 0.01168;
    begin
        for i in 0 to n-1 loop
            -- Periodic (DFT-even) Blackman-Harris, as used for spectral analysis
            p := 2.0 * MATH_PI * real(i) / real(n);
            rv(i) := q17(A0 - A1*cos(p) + A2*cos(2.0*p) - A3*cos(3.0*p));
        end loop;
        return rv;
    end function;

end package body;
