-- chan_fold.vhd
-- Polyphase filter of the 2x oversampled channelizer (DESIGN.md, chan_fold).
--
-- Input sample n = q*D + r' (D = M/2). A wide circular RAM (D words of
-- 15 x 24 bit, write pointer r') holds a chain of 15 runtime-length delays,
-- so with tap(0) = x[n] the taps are tap(i) = x[n - i*D], i = 0..15.
-- Once q >= 15 (priming) each input sample produces frame m = q - 15:
--
--   lane A = z[r']   = sat14(rnd(sum_{j even} C_j[r'] * tap(15-j), 13))
--   lane B = z[r'+D] = sat14(rnd(sum_{j odd}  C_j[r'] * tap(15-j), 13))
--
-- with C_j[r'] = h[r' + j*D] (16 coefficient RAMs, written through cw_*).
-- Everything except the coefficient write port advances on ce (one input
-- sample). Outputs: sync = first sample of a frame (r' = 0), odd = frame
-- parity, sat = one of the four results saturated.

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;

library work;
    use work.fft_pkg.all;
    use work.chan_pkg.all;

entity chan_fold is
    port (
        clock   : in  std_logic;
        reset   : in  std_logic;                   -- synchronous, restarts priming
        ce      : in  std_logic;
        log2m   : in  unsigned(3 downto 0);        -- static while running

        din_i   : in  signed(IN_W-1 downto 0);
        din_q   : in  signed(IN_W-1 downto 0);

        -- coefficient write port (any time; not ce gated)
        cw_we   : in  std_logic;
        cw_j    : in  unsigned(3 downto 0);
        cw_adr  : in  unsigned(CH_LOG2D_MAX-1 downto 0);
        cw_dat  : in  signed(CH_HW-1 downto 0);

        vld     : out std_logic;
        sync    : out std_logic;
        odd     : out std_logic;
        sat     : out std_logic;
        a_i     : out signed(CH_ZW-1 downto 0);
        a_q     : out signed(CH_ZW-1 downto 0);
        b_i     : out signed(CH_ZW-1 downto 0);
        b_q     : out signed(CH_ZW-1 downto 0)
    );
end entity;

architecture arch of chan_fold is

    constant AW   : natural := CH_LOG2D_MAX;
    constant XW   : natural := 2*IN_W;                 -- one complex sample
    constant NDL  : natural := CH_NJ - 1;              -- 15 delayed taps
    constant PW   : natural := IN_W + CH_HW;           -- product width (28)
    constant SW   : natural := PW + 3;                 -- sum of 8 (31)

    type xarr_t   is array(0 to CH_NJ-1) of signed(IN_W-1 downto 0);
    type carr_t   is array(0 to CH_NJ-1) of signed(CH_HW-1 downto 0);
    type parr_t   is array(0 to CH_NJ-1) of signed(PW-1 downto 0);
    type s4_t     is array(0 to 3) of signed(SW-1 downto 0);
    type s2_t     is array(0 to 1) of signed(SW-1 downto 0);

    -- delay RAM
    type dmem_t is array(0 to 2**AW-1) of std_logic_vector(NDL*XW-1 downto 0);
    signal dmem   : dmem_t;
    attribute ramstyle : string;
    attribute ramstyle of dmem : signal is "M10K, no_rw_check";
    signal dq     : std_logic_vector(NDL*XW-1 downto 0) := (others => '0');
    signal dq_r   : std_logic_vector(NDL*XW-1 downto 0) := (others => '0');
    signal dwr    : std_logic_vector(NDL*XW-1 downto 0);

    -- control
    signal mask   : unsigned(AW-1 downto 0) := (others => '0');
    signal r_cnt  : unsigned(AW-1 downto 0) := (others => '0');
    signal q_cnt  : unsigned(3 downto 0) := (others => '0');
    signal fpar   : std_logic := '0';

    -- per-stage control: index 1..8
    signal vld_p, sync_p, odd_p : std_logic_vector(1 to 8) := (others => '0');

    -- datapath
    signal t1_i, t1_q, t2_i, t2_q : xarr_t := (others => (others => '0'));
    signal c1, c2   : carr_t := (others => (others => '0'));
    signal p_i, p_q : parr_t := (others => (others => '0'));
    signal l1ai, l1aq, l1bi, l1bq : s4_t := (others => (others => '0'));
    signal l2ai, l2aq, l2bi, l2bq : s2_t := (others => (others => '0'));
    signal l3ai, l3aq, l3bi, l3bq : signed(SW-1 downto 0) := (others => '0');
    signal l4ai, l4aq, l4bi, l4bq : signed(SW-1 downto 0) := (others => '0');
    signal o_ai, o_aq, o_bi, o_bq : signed(CH_ZW-1 downto 0) := (others => '0');
    signal o_sat  : std_logic := '0';

    attribute dont_merge : boolean;
    attribute dont_merge of c2 : signal is true;

    -- the rounding constant 2^12 was added in stage 7
    procedure rsat(v : in signed(SW-1 downto 0); r : out signed(CH_ZW-1 downto 0);
                   f : out std_logic) is
        variable t  : signed(SW-1 downto 0);
        variable rv : signed(CH_ZW-1 downto 0);
    begin
        t  := shift_right(v, 13);
        rv := saturate(t, CH_ZW);
        if resize(rv, SW) /= t then f := '1'; else f := '0'; end if;
        r  := rv;
    end procedure;

begin

    -- ------------------------------------------------------------------
    -- coefficient RAMs: C_j[r'] = h[r' + j*D]
    -- ------------------------------------------------------------------
    gen_coef : for j in 0 to CH_NJ-1 generate
        type cmem_t is array(0 to 2**AW-1) of signed(CH_HW-1 downto 0);
        signal cmem : cmem_t := (others => (others => '0'));
        attribute ramstyle of cmem : signal is "M10K";
        signal we_r  : std_logic := '0';
        signal adr_r : unsigned(AW-1 downto 0) := (others => '0');
        signal dat_r : signed(CH_HW-1 downto 0) := (others => '0');
    begin
        process(clock)
        begin
            if rising_edge(clock) then
                -- registered per-RAM write decode
                if cw_we = '1' and cw_j = j then we_r <= '1'; else we_r <= '0'; end if;
                adr_r <= cw_adr;
                dat_r <= cw_dat;
                if we_r = '1' then
                    cmem(to_integer(adr_r)) <= dat_r;
                end if;
                if ce = '1' then
                    c1(j) <= cmem(to_integer(r_cnt));
                end if;
            end if;
        end process;
    end generate;

    -- ------------------------------------------------------------------
    -- delay chain: element e of the RAM word = tap e+1 when read back
    -- ------------------------------------------------------------------
    dwr(XW-1 downto 0) <= std_logic_vector(din_q) & std_logic_vector(din_i);
    dwr(NDL*XW-1 downto XW) <= dq_r((NDL-1)*XW-1 downto 0);

    process(clock)
    begin
        if rising_edge(clock) then
            if ce = '1' then
                dmem(to_integer(r_cnt)) <= dwr;
                dq   <= dmem(to_integer((r_cnt + 2) and mask));
                dq_r <= dq;
            end if;
        end if;
    end process;

    -- ------------------------------------------------------------------
    -- counters and stage 1 (taps + coefficients)
    -- ------------------------------------------------------------------
    process(clock)
    begin
        if rising_edge(clock) then
            mask <= resize(shift_left(to_unsigned(1, AW+1), to_integer(log2m) - 1) - 1, AW);
            if reset = '1' then
                r_cnt <= (others => '0');
                q_cnt <= (others => '0');
                fpar  <= '0';
                vld_p(1) <= '0';
                sync_p(1) <= '0';
            elsif ce = '1' then
                t1_i(0) <= din_i;
                t1_q(0) <= din_q;
                for i in 1 to NDL loop
                    t1_i(i) <= signed(dq_r((i-1)*XW + IN_W - 1 downto (i-1)*XW));
                    t1_q(i) <= signed(dq_r((i-1)*XW + XW - 1 downto (i-1)*XW + IN_W));
                end loop;
                if q_cnt = 15 then vld_p(1) <= '1'; else vld_p(1) <= '0'; end if;
                if q_cnt = 15 and r_cnt = 0 then sync_p(1) <= '1'; else sync_p(1) <= '0'; end if;
                odd_p(1) <= fpar;

                if r_cnt = mask then
                    r_cnt <= (others => '0');
                    if q_cnt = 15 then
                        fpar <= not fpar;
                    else
                        q_cnt <= q_cnt + 1;
                    end if;
                else
                    r_cnt <= r_cnt + 1;
                end if;
            end if;
        end if;
    end process;

    -- ------------------------------------------------------------------
    -- stages 2..7: register copies, products, adder tree, round/saturate
    -- ------------------------------------------------------------------
    process(clock)
        variable s1, s2, s3, s4 : std_logic;
        variable r1, r2, r3, r4 : signed(CH_ZW-1 downto 0);
        constant RC : signed(SW-1 downto 0) := to_signed(2**12, SW);
    begin
        if rising_edge(clock) then
            if reset = '1' then
                vld_p(2 to 8)  <= (others => '0');
                sync_p(2 to 8) <= (others => '0');
            elsif ce = '1' then
                vld_p(2 to 8)  <= vld_p(1 to 7);
                sync_p(2 to 8) <= sync_p(1 to 7);
                odd_p(2 to 8)  <= odd_p(1 to 7);

                -- 2: DSP input registers
                t2_i <= t1_i;
                t2_q <= t1_q;
                c2   <= c1;

                -- 3: products; coefficient j multiplies tap 15-j
                for j in 0 to CH_NJ-1 loop
                    p_i(j) <= t2_i(CH_NJ-1-j) * c2(j);
                    p_q(j) <= t2_q(CH_NJ-1-j) * c2(j);
                end loop;

                -- 4: pairs (lane A: even j, lane B: odd j)
                for k in 0 to 3 loop
                    l1ai(k) <= resize(p_i(4*k),   SW) + resize(p_i(4*k+2), SW);
                    l1aq(k) <= resize(p_q(4*k),   SW) + resize(p_q(4*k+2), SW);
                    l1bi(k) <= resize(p_i(4*k+1), SW) + resize(p_i(4*k+3), SW);
                    l1bq(k) <= resize(p_q(4*k+1), SW) + resize(p_q(4*k+3), SW);
                end loop;

                -- 5
                for k in 0 to 1 loop
                    l2ai(k) <= l1ai(2*k) + l1ai(2*k+1);
                    l2aq(k) <= l1aq(2*k) + l1aq(2*k+1);
                    l2bi(k) <= l1bi(2*k) + l1bi(2*k+1);
                    l2bq(k) <= l1bq(2*k) + l1bq(2*k+1);
                end loop;

                -- 6
                l3ai <= l2ai(0) + l2ai(1);
                l3aq <= l2aq(0) + l2aq(1);
                l3bi <= l2bi(0) + l2bi(1);
                l3bq <= l2bq(0) + l2bq(1);

                -- 7: rounding constant (its own stage: a three-input add in
                -- the first tree level missed 124.8 MHz)
                l4ai <= l3ai + RC;
                l4aq <= l3aq + RC;
                l4bi <= l3bi + RC;
                l4bq <= l3bq + RC;

                -- 8
                rsat(l4ai, r1, s1);
                rsat(l4aq, r2, s2);
                rsat(l4bi, r3, s3);
                rsat(l4bq, r4, s4);
                o_ai <= r1;
                o_aq <= r2;
                o_bi <= r3;
                o_bq <= r4;
                o_sat <= (s1 or s2 or s3 or s4) and vld_p(7);
            end if;
        end if;
    end process;

    vld  <= vld_p(8);
    sync <= sync_p(8);
    odd  <= odd_p(8);
    sat  <= o_sat;
    a_i  <= o_ai;
    a_q  <= o_aq;
    b_i  <= o_bi;
    b_q  <= o_bq;

end architecture;
