-- fft_input.vhd
-- Frame counter, frame sync generation and window multiply.
--   * Counts N = 2^log2n samples per frame; sync marks sample 0.
--   * Window ROM holds a 2^LOG2N_MAX periodic Blackman-Harris window; for a
--     smaller FFT it is read with stride 2^(LOG2N_MAX-log2n), which is exactly
--     the periodic window of the smaller length.
--   * Output: DW0 = IN_W + FRAC_BITS bits, sign-extended to stage_in_w(0).
--   Latency: 5 enables.

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;

library work;
    use work.fft_pkg.all;

entity fft_input is
    generic (
        NCH       : positive := 2;
        LOG2N_MAX : positive := 12
    );
    port (
        clock    : in  std_logic;
        reset    : in  std_logic;
        ce       : in  std_logic;
        log2n    : in  unsigned(3 downto 0);   -- MIN_LOG2N .. LOG2N_MAX
        win_en   : in  std_logic;

        din      : in  std_logic_vector(NCH*2*IN_W-1 downto 0);   -- per ch: Q & I

        sync_out : out std_logic;
        vld_out  : out std_logic;
        dout     : out std_logic_vector(NCH*2*stage_in_w(0)-1 downto 0)
    );
end entity;

architecture arch of fft_input is

    constant NMAX : natural := 2**LOG2N_MAX;
    constant WO   : natural := stage_in_w(0);
    signal win_rom : coef_rom_t(0 to NMAX-1) := gen_window(NMAX);
    attribute romstyle : string;
    attribute romstyle of win_rom : signal is "M10K";

    type in_arr_t is array(0 to NCH-1) of signed(IN_W-1 downto 0);
    type pr_arr_t is array(0 to NCH-1) of signed(IN_W+COEF_W-1 downto 0);
    type o_arr_t  is array(0 to NCH-1) of signed(WO-1 downto 0);

    signal n        : unsigned(LOG2N_MAX-1 downto 0) := (others => '0');
    signal last_n   : unsigned(LOG2N_MAX-1 downto 0) := (others => '0');
    signal win_sh   : unsigned(3 downto 0) := (others => '0');

    signal p0_i, p0_q : in_arr_t := (others => (others => '0'));
    signal p0_addr    : unsigned(LOG2N_MAX-1 downto 0) := (others => '0');
    signal p0_sync, p0_vld, p0_win : std_logic := '0';

    signal p1_i, p1_q : in_arr_t := (others => (others => '0'));
    signal p1_w       : signed(COEF_W-1 downto 0) := (others => '0');
    signal p1_sync, p1_vld, p1_win : std_logic := '0';

    -- p1b: ROM output register (p1_w lands in the M10K, p1b_w feeds the DSP)
    signal p1b_i, p1b_q : in_arr_t := (others => (others => '0'));
    signal p1b_w        : signed(COEF_W-1 downto 0) := (others => '0');
    -- one copy per multiplier (I and Q of every channel): a single register
    -- gets packed into the ROM's M10K output register and then has to reach
    -- all the DSP blocks from there; separate copies can each sit in the
    -- input register of their own DSP block
    type w_arr_t is array(0 to 2*NCH-1) of signed(COEF_W-1 downto 0);
    signal p1b_wd       : w_arr_t := (others => (others => '0'));
    attribute dont_merge : boolean;
    attribute dont_merge of p1b_wd : signal is true;
    signal p1b_sync, p1b_vld, p1b_win : std_logic := '0';

    -- pm: registered window products (DSP output register)
    signal pm_i, pm_q : pr_arr_t := (others => (others => '0'));
    signal pm_ri, pm_rq : in_arr_t := (others => (others => '0'));
    signal pm_sync, pm_vld, pm_win : std_logic := '0';

    signal p2_i, p2_q : o_arr_t := (others => (others => '0'));
    signal p2_sync, p2_vld : std_logic := '0';

begin

    -- last sample index of the frame and window stride; registered, since
    -- log2n only changes while the core is held in reset
    process(clock)
    begin
        if rising_edge(clock) then
            last_n <= shift_right(to_unsigned(NMAX-1, LOG2N_MAX), LOG2N_MAX - to_integer(log2n));
            win_sh <= to_unsigned(LOG2N_MAX - to_integer(log2n), win_sh'length);
        end if;
    end process;

    -- window ROM: registered address (p0_addr) and data (p1_w), M10K
    process(clock)
    begin
        if rising_edge(clock) then
            if ce = '1' then
                p1_w <= win_rom(to_integer(p0_addr));
            end if;
        end if;
    end process;

    process(clock)
    begin
        if rising_edge(clock) then
            if reset = '1' then
                n       <= (others => '0');
                p0_sync <= '0'; p0_vld <= '0';
                p1_sync <= '0'; p1_vld <= '0';
                p1b_sync <= '0'; p1b_vld <= '0';
                pm_sync <= '0'; pm_vld <= '0';
                p2_sync <= '0'; p2_vld <= '0';
            elsif ce = '1' then
                -- stage 0: count, window ROM address, register samples
                if n = last_n then
                    n <= (others => '0');
                else
                    n <= n + 1;
                end if;
                if n = 0 then
                    p0_sync <= '1';
                else
                    p0_sync <= '0';
                end if;
                p0_vld  <= '1';
                p0_win  <= win_en;
                p0_addr <= shift_left(n, to_integer(win_sh));
                for ch in 0 to NCH-1 loop
                    p0_i(ch) <= signed(din(ch*2*IN_W + IN_W - 1 downto ch*2*IN_W));
                    p0_q(ch) <= signed(din(ch*2*IN_W + 2*IN_W - 1 downto ch*2*IN_W + IN_W));
                end loop;

                -- stage 1 (p1_w: see the window ROM process)
                p1_sync <= p0_sync;
                p1_vld  <= p0_vld;
                p1_win  <= p0_win;
                p1_i    <= p0_i;
                p1_q    <= p0_q;

                -- stage 1b: register the window coefficient out of the ROM
                p1b_sync <= p1_sync;
                p1b_vld  <= p1_vld;
                p1b_win  <= p1_win;
                p1b_w    <= p1_w;
                for k in 0 to 2*NCH-1 loop
                    p1b_wd(k) <= p1_w;
                end loop;
                p1b_i    <= p1_i;
                p1b_q    <= p1_q;

                -- stage m: window multiply (registered products)
                for ch in 0 to NCH-1 loop
                    pm_i(ch)  <= p1b_i(ch) * p1b_wd(2*ch);
                    pm_q(ch)  <= p1b_q(ch) * p1b_wd(2*ch+1);
                    pm_ri(ch) <= p1b_i(ch);
                    pm_rq(ch) <= p1b_q(ch);
                end loop;
                pm_sync <= p1b_sync;
                pm_vld  <= p1b_vld;
                pm_win  <= p1b_win;

                -- stage 2: round, keep FRAC_BITS fractional bits
                for ch in 0 to NCH-1 loop
                    if pm_win = '1' then
                        p2_i(ch) <= resize(round_shift(pm_i(ch), COEF_FRAC - FRAC_BITS, DW0), WO);
                        p2_q(ch) <= resize(round_shift(pm_q(ch), COEF_FRAC - FRAC_BITS, DW0), WO);
                    else
                        p2_i(ch) <= shift_left(resize(pm_ri(ch), WO), FRAC_BITS);
                        p2_q(ch) <= shift_left(resize(pm_rq(ch), WO), FRAC_BITS);
                    end if;
                end loop;
                p2_sync <= pm_sync;
                p2_vld  <= pm_vld;
            end if;
        end if;
    end process;

    sync_out <= p2_sync;
    vld_out  <= p2_vld;
    gen_out : for ch in 0 to NCH-1 generate
        dout(ch*2*WO + WO - 1 downto ch*2*WO)        <= std_logic_vector(p2_i(ch));
        dout(ch*2*WO + 2*WO - 1 downto ch*2*WO + WO) <= std_logic_vector(p2_q(ch));
    end generate;

end architecture;
