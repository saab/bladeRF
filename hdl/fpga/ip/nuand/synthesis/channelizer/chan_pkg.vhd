-- chan_pkg.vhd
-- Constants and helpers for the polyphase channelizer (see DESIGN.md).

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;

library work;
    use work.fft_pkg.all;

package chan_pkg is

    constant CH_T        : natural := 8;      -- taps per branch
    constant CH_NJ       : natural := 2*CH_T; -- coefficient RAMs / delay taps
    constant CH_LOG2M_MIN: natural := 3;
    constant CH_LOG2M_MAX: natural := 10;
    constant CH_LOG2D_MAX: natural := CH_LOG2M_MAX - 1;
    constant CH_DMAX     : natural := 2**CH_LOG2D_MAX;   -- 512
    constant CH_KMAX     : natural := 8;
    constant CH_HW       : natural := 16;     -- tap width (Q15)
    constant CH_ZW       : natural := 14;     -- fold output width
    constant CH_LW0      : natural := CH_ZW + 2;          -- lane FFT input width (16)
    constant CH_WOFF     : natural := CH_LW0 - stage_in_w(0);  -- fft_r2sdf_stage WOFF (1)
    constant CH_LWF      : natural := CH_LW0 + CH_LOG2D_MAX;   -- lane output width (25)
    constant CH_MAGIC    : std_logic_vector(7 downto 0) := x"C5";
    constant CH_SEED     : unsigned(31 downto 0) := x"2545F491";
    constant CH_ID       : std_logic_vector(31 downto 0) := x"50464231";  -- "PFB1"
    constant CH_VERSION  : natural := 1;

    -- configuration (from chan_regs, static while the core runs)
    type chan_cfg_t is record
        run    : std_logic;
        log2m  : unsigned(3 downto 0);              -- 3..10
        sel    : std_logic;                         -- selected-channel mode
        pair   : std_logic;                         -- two samples per output word
        rx2    : std_logic;                         -- input slot 1
        test   : std_logic;                         -- xorshift test source
        shift  : unsigned(3 downto 0);
        decim  : unsigned(3 downto 0);              -- keep 1 of 2^decim (all mode)
        nsel   : unsigned(3 downto 0);              -- K-1
    end record;

    constant CH_CFG_DEFAULT : chan_cfg_t := (
        run => '0', log2m => to_unsigned(CH_LOG2M_MIN, 4), sel => '0', pair => '0',
        rx2 => '0', test => '0', shift => (others => '0'), decim => (others => '0'),
        nsel => (others => '0'));

    type chan_list_t is array(0 to CH_KMAX-1) of unsigned(9 downto 0);

    function cfg_from_slv(v : std_logic_vector(31 downto 0)) return chan_cfg_t;

    function xorshift32(s : unsigned(31 downto 0)) return unsigned;

end package;

package body chan_pkg is

    function cfg_from_slv(v : std_logic_vector(31 downto 0)) return chan_cfg_t is
        variable c : chan_cfg_t;
        variable l : natural;
    begin
        c.run   := v(0);
        l       := to_integer(unsigned(v(3 downto 1))) + CH_LOG2M_MIN;
        c.log2m := to_unsigned(l, 4);
        c.sel   := v(4);
        c.pair  := v(5);
        c.rx2   := v(6);
        c.test  := v(7);
        c.shift := unsigned(v(11 downto 8));
        c.decim := unsigned(v(15 downto 12));
        c.nsel  := unsigned(v(19 downto 16));
        if c.nsel > CH_KMAX-1 then
            c.nsel := to_unsigned(CH_KMAX-1, 4);
        end if;
        return c;
    end function;

    function xorshift32(s : unsigned(31 downto 0)) return unsigned is
        variable v : unsigned(31 downto 0) := s;
    begin
        v := v xor shift_left(v, 13);
        v := v xor shift_right(v, 17);
        v := v xor shift_left(v, 5);
        return v;
    end function;

end package body;
