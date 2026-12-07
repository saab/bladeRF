-- chan_bfly.vhd
-- Radix-2 DIF butterfly across the two fold lanes (DESIGN.md, chan_bfly):
--   lane A out = A + B
--   lane B out = s * (A - B) * W_M^r'     s = -1 on odd frames (B - A)
-- W_M^r' = Q17 cos / -sin, gen_cos/gen_msin(512)(r' << (10 - log2m)),
-- exactly 1 for r' = 0, product rounded with round_shift(.., 17, 16).
-- ce gated; latency 5 enables.

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;

library work;
    use work.fft_pkg.all;
    use work.chan_pkg.all;

entity chan_bfly is
    port (
        clock   : in  std_logic;
        reset   : in  std_logic;
        ce      : in  std_logic;
        log2m   : in  unsigned(3 downto 0);

        vld_in  : in  std_logic;
        sync_in : in  std_logic;
        odd_in  : in  std_logic;
        a_i     : in  signed(CH_ZW-1 downto 0);
        a_q     : in  signed(CH_ZW-1 downto 0);
        b_i     : in  signed(CH_ZW-1 downto 0);
        b_q     : in  signed(CH_ZW-1 downto 0);

        vld_out : out std_logic;
        sync_out: out std_logic;
        dout    : out std_logic_vector(2*2*CH_LW0-1 downto 0)   -- lane B Q&I, lane A Q&I
    );
end entity;

architecture arch of chan_bfly is

    constant W1 : natural := CH_ZW + 1;                 -- sum / difference (15)
    constant PW : natural := W1 + COEF_W;               -- product (33)

    signal cos_rom  : coef_rom_t(0 to CH_DMAX-1) := gen_cos(CH_DMAX);
    signal msin_rom : coef_rom_t(0 to CH_DMAX-1) := gen_msin(CH_DMAX);
    attribute romstyle : string;
    attribute romstyle of cos_rom  : signal is "M10K";
    attribute romstyle of msin_rom : signal is "M10K";

    type w1_arr_t is array(1 to 4) of signed(W1-1 downto 0);

    signal r_cnt   : unsigned(CH_LOG2D_MAX-1 downto 0) := (others => '0');
    signal sh      : natural range 0 to CH_LOG2M_MAX := 0;
    signal tw_addr : unsigned(CH_LOG2D_MAX-1 downto 0) := (others => '0');
    signal tw_re2, tw_im2, tw_re3, tw_im3 : signed(COEF_W-1 downto 0) := (others => '0');

    signal s_i, s_q, d_i, d_q : w1_arr_t := (others => (others => '0'));
    signal one_p   : std_logic_vector(1 to 4) := (others => '0');   -- r' = 0
    signal vld_p   : std_logic_vector(1 to 5) := (others => '0');
    signal sync_p  : std_logic_vector(1 to 5) := (others => '0');

    signal p_rr, p_ii, p_ri, p_ir : signed(PW-1 downto 0) := (others => '0');
    signal o_ai, o_aq, o_bi, o_bq : signed(CH_LW0-1 downto 0) := (others => '0');

begin

    process(clock)
        variable c : unsigned(CH_LOG2D_MAX-1 downto 0);
        variable re_v, im_v : signed(PW downto 0);
    begin
        if rising_edge(clock) then
            sh <= CH_LOG2M_MAX - to_integer(log2m);
            if reset = '1' then
                r_cnt  <= (others => '0');
                vld_p  <= (others => '0');
                sync_p <= (others => '0');
            elsif ce = '1' then
                -- 1: sum / difference, twiddle address
                if sync_in = '1' then c := (others => '0'); else c := r_cnt; end if;
                if vld_in = '1' then r_cnt <= c + 1; end if;
                tw_addr <= shift_left(c, sh);
                if c = 0 then one_p(1) <= '1'; else one_p(1) <= '0'; end if;
                s_i(1) <= resize(a_i, W1) + resize(b_i, W1);
                s_q(1) <= resize(a_q, W1) + resize(b_q, W1);
                if odd_in = '1' then
                    d_i(1) <= resize(b_i, W1) - resize(a_i, W1);
                    d_q(1) <= resize(b_q, W1) - resize(a_q, W1);
                else
                    d_i(1) <= resize(a_i, W1) - resize(b_i, W1);
                    d_q(1) <= resize(a_q, W1) - resize(b_q, W1);
                end if;
                vld_p(1)  <= vld_in;
                sync_p(1) <= sync_in and vld_in;

                -- 2: ROM data (address register + data register in the M10K)
                tw_re2 <= cos_rom(to_integer(tw_addr));
                tw_im2 <= msin_rom(to_integer(tw_addr));
                -- 3: ROM output copy feeding the DSP blocks
                tw_re3 <= tw_re2;
                tw_im3 <= tw_im2;
                s_i(2 to 4) <= s_i(1 to 3);  s_q(2 to 4) <= s_q(1 to 3);
                d_i(2 to 4) <= d_i(1 to 3);  d_q(2 to 4) <= d_q(1 to 3);
                one_p(2 to 4) <= one_p(1 to 3);
                vld_p(2 to 5)  <= vld_p(1 to 4);
                sync_p(2 to 5) <= sync_p(1 to 4);

                -- 4: products (d at stage 3 meets tw at stage 3)
                p_rr <= d_i(3) * tw_re3;
                p_ii <= d_q(3) * tw_im3;
                p_ri <= d_i(3) * tw_im3;
                p_ir <= d_q(3) * tw_re3;

                -- 5: sum, round, select
                o_ai <= resize(s_i(4), CH_LW0);
                o_aq <= resize(s_q(4), CH_LW0);
                if one_p(4) = '1' then
                    o_bi <= resize(d_i(4), CH_LW0);
                    o_bq <= resize(d_q(4), CH_LW0);
                else
                    re_v := resize(p_rr, PW+1) - resize(p_ii, PW+1);
                    im_v := resize(p_ri, PW+1) + resize(p_ir, PW+1);
                    o_bi <= round_shift(re_v, COEF_FRAC, CH_LW0);
                    o_bq <= round_shift(im_v, COEF_FRAC, CH_LW0);
                end if;
            end if;
        end if;
    end process;

    vld_out  <= vld_p(5);
    sync_out <= sync_p(5);
    dout <= std_logic_vector(o_bq) & std_logic_vector(o_bi) &
            std_logic_vector(o_aq) & std_logic_vector(o_ai);

end architecture;
