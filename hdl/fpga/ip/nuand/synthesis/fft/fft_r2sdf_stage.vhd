-- fft_r2sdf_stage.vhd
-- One radix-2 single-path delay-feedback (R2SDF) decimation-in-frequency
-- stage, shared control for NCH channels running in lockstep.
--
--   Stage S of a 2^LOG2N_MAX FFT has delay D = 2^(LOG2N_MAX-1-S).
--   Counter c (0 .. 2D-1) is re-aligned by sync_in (first sample of a frame).
--     c <  D : x goes into the delay; the delay emits last block's
--              differences, which are multiplied by W_{2D}^c and output.
--     c >= D : butterfly with a = delayed x[n], b = x[n+D]:
--              a+b is output now, a-b is written into the delay.
--   Output width = input width + 1 (no scaling). Input width is
--   stage_in_w(S) + WOFF.
--   bypass = '1' passes data through (used for runtime FFT size reduction:
--   the first m stages are bypassed to get a 2^(LOG2N_MAX-m) transform).
--   Latency: D + 5 enables (data), sync/vld aligned with data.
--
-- Data buses are flattened: channel ch occupies
--   din (ch*2*WI + 2*WI-1 downto ch*2*WI) = Q & I

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;

library work;
    use work.fft_pkg.all;

entity fft_r2sdf_stage is
    generic (
        NCH       : positive := 2;
        LOG2N_MAX : positive := 12;
        S         : natural  := 0;
        WOFF      : natural  := 0        -- extra datapath bits (channelizer lanes)
    );
    port (
        clock    : in  std_logic;
        reset    : in  std_logic;   -- synchronous
        ce       : in  std_logic;
        bypass   : in  std_logic;

        sync_in  : in  std_logic;
        vld_in   : in  std_logic;
        din      : in  std_logic_vector(NCH*2*(stage_in_w(S)+WOFF)-1 downto 0);

        sync_out : out std_logic;
        vld_out  : out std_logic;
        dout     : out std_logic_vector(NCH*2*(stage_in_w(S)+WOFF+1)-1 downto 0)
    );
end entity;

architecture arch of fft_r2sdf_stage is

    constant LD : natural := LOG2N_MAX - 1 - S;     -- log2(D)
    constant D  : natural := 2**LD;
    constant WI : natural := stage_in_w(S) + WOFF;
    constant WO : natural := WI + 1;
    constant PW : natural := WO + COEF_W;           -- product width

    type wo_arr_t is array(0 to NCH-1) of signed(WO-1 downto 0);
    type pr_arr_t is array(0 to NCH-1) of signed(PW-1 downto 0);

    -- control
    signal cnt      : unsigned(LD downto 0) := (others => '0');
    signal aligned  : std_logic := '0';
    signal acc0     : std_logic := '0';   -- first half of current block valid
    signal diff_ok  : std_logic := '0';   -- differences in the delay are valid
    signal sync_blk : std_logic := '0';

    -- delay line
    signal dl_in    : std_logic_vector(NCH*2*WO-1 downto 0);
    signal dl_out   : std_logic_vector(NCH*2*WO-1 downto 0);

    -- pipeline register 1
    signal p1_re, p1_im : wo_arr_t := (others => (others => '0'));
    signal p1_mode      : std_logic_vector(1 downto 0) := "00"; -- 00 pass, 01 mult, 10 -j
    signal p1_sync, p1_vld : std_logic := '0';

    -- pipeline register 1b: waits for the twiddle ROM (registered address
    -- aligned with p1, registered data aligned with p1b)
    signal p1b_re, p1b_im : wo_arr_t := (others => (others => '0'));
    signal p1b_tw_re      : signed(COEF_W-1 downto 0) := (others => '0');
    signal p1b_tw_im      : signed(COEF_W-1 downto 0) := (others => '0');
    signal p1b_mode       : std_logic_vector(1 downto 0) := "00";
    signal p1b_sync, p1b_vld : std_logic := '0';

    -- pipeline register 1c: ROM output register (p1b_tw lands in the M10K,
    -- p1c_tw feeds the DSP blocks)
    signal p1c_re, p1c_im : wo_arr_t := (others => (others => '0'));
    signal p1c_tw_re      : signed(COEF_W-1 downto 0) := (others => '0');
    signal p1c_tw_im      : signed(COEF_W-1 downto 0) := (others => '0');
    signal p1c_mode       : std_logic_vector(1 downto 0) := "00";
    signal p1c_sync, p1c_vld : std_logic := '0';

    -- pipeline register 2
    signal p2_rr, p2_ii, p2_ri, p2_ir : pr_arr_t := (others => (others => '0'));
    signal p2_re, p2_im : wo_arr_t := (others => (others => '0'));
    signal p2_mode      : std_logic_vector(1 downto 0) := "00";
    signal p2_sync, p2_vld : std_logic := '0';

    -- pipeline register 3 (outputs)
    signal p3_re, p3_im : wo_arr_t := (others => (others => '0'));
    signal p3_sync, p3_vld : std_logic := '0';

    -- twiddle ROM address register (only used for stages with D > 2)
    signal tw_addr : unsigned(imax(LD,1)-1 downto 0) := (others => '0');

    function get_i(v : std_logic_vector; ch, w : natural) return signed is
    begin
        return signed(v(ch*2*w + w - 1 downto ch*2*w));
    end function;

    function get_q(v : std_logic_vector; ch, w : natural) return signed is
    begin
        return signed(v(ch*2*w + 2*w - 1 downto ch*2*w + w));
    end function;

    -- low LD bits of c are all zero / all one (true for LD = 0)
    function low_zero(c : unsigned; nb : natural) return boolean is
    begin
        for i in 0 to nb-1 loop
            if c(i) = '1' then return false; end if;
        end loop;
        return true;
    end function;

    function low_max(c : unsigned; nb : natural) return boolean is
    begin
        for i in 0 to nb-1 loop
            if c(i) = '0' then return false; end if;
        end loop;
        return true;
    end function;

begin

    U_delay : entity work.fft_delay
        generic map ( DEPTH => D, WIDTH => NCH*2*WO )
        port map ( clock => clock, ce => ce, din => dl_in, dout => dl_out );

    -- ------------------------------------------------------------------
    -- Delay-line input (combinational: the delay itself provides the D
    -- enables of storage). phase 0: x ; phase 1: a - b
    -- ------------------------------------------------------------------
    process(all)
        variable phase1 : boolean;
        variable a_re, a_im, b_re, b_im : signed(WO-1 downto 0);
    begin
        if sync_in = '1' then
            phase1 := false;
        else
            phase1 := (cnt(LD) = '1');
        end if;
        for ch in 0 to NCH-1 loop
            a_re := signed(dl_out(ch*2*WO + WO - 1 downto ch*2*WO));
            a_im := signed(dl_out(ch*2*WO + 2*WO - 1 downto ch*2*WO + WO));
            b_re := resize(get_i(din, ch, WI), WO);
            b_im := resize(get_q(din, ch, WI), WO);
            if phase1 then
                dl_in(ch*2*WO + WO - 1 downto ch*2*WO)        <= std_logic_vector(a_re - b_re);
                dl_in(ch*2*WO + 2*WO - 1 downto ch*2*WO + WO) <= std_logic_vector(a_im - b_im);
            else
                dl_in(ch*2*WO + WO - 1 downto ch*2*WO)        <= std_logic_vector(b_re);
                dl_in(ch*2*WO + 2*WO - 1 downto ch*2*WO + WO) <= std_logic_vector(b_im);
            end if;
        end loop;
    end process;

    -- ------------------------------------------------------------------
    -- Butterfly sum / difference output (registered into p1)
    -- ------------------------------------------------------------------
    process(clock)
        variable c_eff  : unsigned(LD downto 0);
        variable phase1 : boolean;
        variable a_re, a_im, b_re, b_im : signed(WO-1 downto 0);
    begin
        if rising_edge(clock) then
            if reset = '1' then
                cnt      <= (others => '0');
                aligned  <= '0';
                acc0     <= '0';
                diff_ok  <= '0';
                sync_blk <= '0';
                p1_sync  <= '0';
                p1_vld   <= '0';
                p1_mode  <= "00";
            elsif ce = '1' then
                if sync_in = '1' then
                    c_eff := (others => '0');
                else
                    c_eff := cnt;
                end if;
                cnt    <= c_eff + 1;
                phase1 := (c_eff(LD) = '1');

                for ch in 0 to NCH-1 loop
                    a_re := signed(dl_out(ch*2*WO + WO - 1 downto ch*2*WO));
                    a_im := signed(dl_out(ch*2*WO + 2*WO - 1 downto ch*2*WO + WO));
                    b_re := resize(get_i(din, ch, WI), WO);
                    b_im := resize(get_q(din, ch, WI), WO);

                    if bypass = '1' then
                        p1_re(ch) <= b_re;
                        p1_im(ch) <= b_im;
                    elsif phase1 then
                        -- a+b out, a-b into the delay
                        p1_re(ch) <= a_re + b_re;
                        p1_im(ch) <= a_im + b_im;
                    else
                        -- previous block's differences out (to be twiddled), x in
                        p1_re(ch) <= a_re;
                        p1_im(ch) <= a_im;
                    end if;
                end loop;

                -- twiddle selection
                if bypass = '1' or phase1 then
                    p1_mode <= "00";
                elsif D = 1 then
                    p1_mode <= "00";                      -- W_2^0 = 1
                elsif D = 2 then
                    if c_eff(0) = '1' then p1_mode <= "10";  -- W_4^1 = -j
                    else p1_mode <= "00"; end if;
                elsif low_zero(c_eff, LD) then
                    p1_mode <= "00";                      -- W^0 = 1 exactly
                else
                    p1_mode <= "01";
                end if;

                -- validity / sync tracking
                if bypass = '1' then
                    p1_sync <= sync_in;
                    p1_vld  <= vld_in;
                else
                    if sync_in = '1' then
                        aligned <= '1';
                    end if;
                    if c_eff = 0 then
                        acc0     <= vld_in and (aligned or sync_in);
                        sync_blk <= sync_in;
                    elsif not phase1 then
                        acc0 <= acc0 and vld_in;
                    end if;

                    if phase1 then
                        p1_vld  <= acc0 and vld_in;
                        if low_zero(c_eff, LD) then
                            p1_sync <= sync_blk;
                        else
                            p1_sync <= '0';
                        end if;
                        if low_max(c_eff, LD) then
                            diff_ok <= acc0 and vld_in;
                        end if;
                    else
                        p1_vld  <= diff_ok;
                        p1_sync <= '0';
                    end if;
                end if;
            end if;
        end if;
    end process;

    -- ------------------------------------------------------------------
    -- Twiddle ROM: W_{2D}^n, n = 0..D-1. Address registered with p1, data
    -- registered with p1b, so both ROM registers map into the M10K.
    -- ------------------------------------------------------------------
    gen_rom : if D > 2 generate
        signal cos_rom  : coef_rom_t(0 to D-1) := gen_cos(D);
        signal msin_rom : coef_rom_t(0 to D-1) := gen_msin(D);
        attribute romstyle : string;
        attribute romstyle of cos_rom  : signal is "M10K";
        attribute romstyle of msin_rom : signal is "M10K";
    begin
        process(clock)
        begin
            if rising_edge(clock) then
                if ce = '1' then
                    if sync_in = '1' then
                        tw_addr <= (others => '0');
                    else
                        tw_addr <= cnt(LD-1 downto 0);
                    end if;
                end if;
            end if;
        end process;

        process(clock)
        begin
            if rising_edge(clock) then
                if ce = '1' then
                    p1b_tw_re <= cos_rom(to_integer(tw_addr));
                    p1b_tw_im <= msin_rom(to_integer(tw_addr));
                end if;
            end if;
        end process;
    end generate;

    gen_norom : if D <= 2 generate
        p1b_tw_re <= (others => '0');
        p1b_tw_im <= (others => '0');
    end generate;

    -- ------------------------------------------------------------------
    -- p1b/p1c: delay p1 to meet the (double-registered) twiddle ROM data
    -- ------------------------------------------------------------------
    process(clock)
    begin
        if rising_edge(clock) then
            if reset = '1' then
                p1b_sync <= '0'; p1b_vld <= '0'; p1b_mode <= "00";
                p1c_sync <= '0'; p1c_vld <= '0'; p1c_mode <= "00";
            elsif ce = '1' then
                p1b_re   <= p1_re;
                p1b_im   <= p1_im;
                p1b_mode <= p1_mode;
                p1b_sync <= p1_sync;
                p1b_vld  <= p1_vld;

                p1c_re    <= p1b_re;
                p1c_im    <= p1b_im;
                p1c_tw_re <= p1b_tw_re;
                p1c_tw_im <= p1b_tw_im;
                p1c_mode  <= p1b_mode;
                p1c_sync  <= p1b_sync;
                p1c_vld   <= p1b_vld;
            end if;
        end if;
    end process;

    -- ------------------------------------------------------------------
    -- Complex multiply (4 real multipliers per channel) and output
    -- ------------------------------------------------------------------
    process(clock)
        variable re_v, im_v : signed(PW downto 0);
    begin
        if rising_edge(clock) then
            if reset = '1' then
                p2_sync <= '0'; p2_vld <= '0'; p2_mode <= "00";
                p3_sync <= '0'; p3_vld <= '0';
            elsif ce = '1' then
                -- p2: products
                for ch in 0 to NCH-1 loop
                    p2_rr(ch) <= p1c_re(ch) * p1c_tw_re;
                    p2_ii(ch) <= p1c_im(ch) * p1c_tw_im;
                    p2_ri(ch) <= p1c_re(ch) * p1c_tw_im;
                    p2_ir(ch) <= p1c_im(ch) * p1c_tw_re;
                end loop;
                p2_re   <= p1c_re;
                p2_im   <= p1c_im;
                p2_mode <= p1c_mode;
                p2_sync <= p1c_sync;
                p2_vld  <= p1c_vld;

                -- p3: sum, round, select
                for ch in 0 to NCH-1 loop
                    case p2_mode is
                        when "01" =>
                            re_v := resize(p2_rr(ch), PW+1) - resize(p2_ii(ch), PW+1);
                            im_v := resize(p2_ri(ch), PW+1) + resize(p2_ir(ch), PW+1);
                            p3_re(ch) <= round_shift(re_v, COEF_FRAC, WO);
                            p3_im(ch) <= round_shift(im_v, COEF_FRAC, WO);
                        when "10" =>
                            -- (re + j im) * (-j) = im - j re
                            p3_re(ch) <= p2_im(ch);
                            p3_im(ch) <= -p2_re(ch);
                        when others =>
                            p3_re(ch) <= p2_re(ch);
                            p3_im(ch) <= p2_im(ch);
                    end case;
                end loop;
                p3_sync <= p2_sync;
                p3_vld  <= p2_vld;
            end if;
        end if;
    end process;

    sync_out <= p3_sync;
    vld_out  <= p3_vld;
    gen_out : for ch in 0 to NCH-1 generate
        dout(ch*2*WO + WO - 1 downto ch*2*WO)        <= std_logic_vector(p3_re(ch));
        dout(ch*2*WO + 2*WO - 1 downto ch*2*WO + WO) <= std_logic_vector(p3_im(ch));
    end generate;

end architecture;
