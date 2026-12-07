-- chan_out.vhd
-- Output side of the channelizer (DESIGN.md, chan_out).
--
-- Write side (ce gated, follows the lanes): each lane bin is scaled
-- (round_shift by `shift`, saturate to 16 or 8 bits, 8-bit placed in bits
-- 11..4) and written to EVEN / ODD[bank][br(i)]: lane A output i is
-- channel 2*br(i), lane B channel 2*br(i)+1.
-- Admission when a frame's last bin is written: a kept frame goes to the
-- reader if it is idle and the output FIFO has room for the whole frame,
-- else it is dropped (drop flag in the next header). The reader owns its
-- bank until done, the writer always writes the other one.
-- Read side (free running, one FIFO word per clock): header + channels in
-- the order of DESIGN.md, single (slot 0) or pair (slots 0 and 1) words.

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;

library work;
    use work.fft_pkg.all;
    use work.chan_pkg.all;

entity chan_out is
    generic (
        FIFO_DEPTH : positive := 2048;
        USED_W     : positive := 11
    );
    port (
        clock      : in  std_logic;
        reset      : in  std_logic;
        ce         : in  std_logic;

        -- configuration (static while running)
        log2m      : in  unsigned(3 downto 0);
        sel        : in  std_logic;
        pair       : in  std_logic;
        eight      : in  std_logic;
        shift      : in  unsigned(3 downto 0);
        decim      : in  unsigned(3 downto 0);
        nsel       : in  unsigned(3 downto 0);         -- K-1
        list       : in  chan_list_t;

        -- fold saturation (aligned with the fold outputs, ce gated)
        fold_vld   : in  std_logic;
        fold_sync  : in  std_logic;
        fold_sat   : in  std_logic;

        -- lanes (last fft_r2sdf_stage outputs, ce gated)
        sync_in    : in  std_logic;
        vld_in     : in  std_logic;
        din        : in  std_logic_vector(2*2*CH_LWF-1 downto 0);

        -- output FIFO (core clock side)
        fifo_used  : in  std_logic_vector(USED_W-1 downto 0);
        fifo_full  : in  std_logic;
        out_we     : out std_logic;
        out_data   : out std_logic_vector(63 downto 0);

        -- status pulses / values
        st_drop    : out std_logic;                    -- a kept frame was dropped
        st_sent    : out std_logic;                    -- a frame was admitted
        st_osat    : out unsigned(1 downto 0);         -- saturated bins this clock
        st_frame   : out unsigned(15 downto 0)         -- frames completed
    );
end entity;

architecture arch of chan_out is

    constant WF  : natural := CH_LWF;
    constant AW  : natural := CH_LOG2D_MAX;            -- 9
    constant TW  : natural := WF + 1;                  -- rounded value width

    type lane_t is array(0 to 1) of signed(WF-1 downto 0);
    type tarr_t is array(0 to 1) of signed(TW-1 downto 0);
    type word_t is array(0 to 1) of std_logic_vector(31 downto 0);

    -- ---------------- write side ----------------
    signal p          : natural range 0 to AW := 2;    -- log2(D)
    signal mask       : unsigned(AW-1 downto 0) := (others => '0');
    signal rconst     : signed(TW-1 downto 0) := (others => '0');
    signal shn        : natural range 0 to 15 := 0;
    signal frame_words: unsigned(10 downto 0) := (others => '0');

    signal w1_vld, w2_vld, w3_vld, w4_vld : std_logic := '0';
    signal w1_last, w2_last, w3_last, w4_last : std_logic := '0';
    signal w1_i, w2_i, w3_i, w4_i : unsigned(AW-1 downto 0) := (others => '0');
    signal w1_re, w1_im : lane_t := (others => (others => '0'));
    signal w2_re, w2_im, w3_re, w3_im : tarr_t := (others => (others => '0'));
    signal w4_d       : word_t := (others => (others => '0'));
    signal w4_sat     : std_logic_vector(0 to 1) := (others => '0');
    signal i_cnt      : unsigned(AW-1 downto 0) := (others => '0');

    signal ram_we     : std_logic := '0';
    signal ram_wa     : unsigned(AW downto 0) := (others => '0');
    signal ram_wd     : word_t := (others => (others => '0'));

    signal wbank      : std_logic := '0';
    signal fsat       : std_logic := '0';               -- out saturation this frame
    signal m_w        : unsigned(15 downto 0) := (others => '0');
    signal first      : std_logic := '1';
    signal pend_drop  : std_logic := '0';
    signal drop_p, sent_p : std_logic := '0';

    -- fold saturation flags per frame (index = frame mod 32)
    signal zq         : std_logic_vector(0 to 31) := (others => '0');
    signal zf         : unsigned(4 downto 0) := (others => '0');
    signal zfirst     : std_logic := '1';

    -- ---------------- read side ----------------
    type rstate_t is (R_IDLE, R_RUN);
    signal rstate     : rstate_t := R_IDLE;
    signal rbank      : std_logic := '0';
    signal r_m        : unsigned(15 downto 0) := (others => '0');
    signal r_sat      : std_logic := '0';
    signal r_drop     : std_logic := '0';
    signal r_cnt      : unsigned(10 downto 0) := (others => '0');
    signal r_n        : unsigned(10 downto 0) := (others => '0');   -- steps in this frame

    -- read pipeline: 1 = request (address registered), 2 = RAM data, 3 = output
    -- kind: 00 data, 01 header, 10 zero pad
    signal q1_v, q2_v : std_logic := '0';
    signal q1_kind, q2_kind : std_logic_vector(1 downto 0) := "00";
    signal q1_both, q2_both : std_logic := '0';                     -- pair read (all, pair)
    signal q1_odd, q2_odd : std_logic := '0';                       -- single: odd RAM
    signal q1_adr     : unsigned(AW downto 0) := (others => '0');
    signal rd         : word_t := (others => (others => '0'));
    signal hdr_w      : std_logic_vector(31 downto 0) := (others => '0');
    signal q2_hdr     : std_logic_vector(31 downto 0) := (others => '0');

    signal have0      : std_logic := '0';
    signal hold0      : std_logic_vector(31 downto 0) := (others => '0');
    signal o_we       : std_logic := '0';
    signal o_data     : std_logic_vector(63 downto 0) := (others => '0');

    signal room       : std_logic := '0';

    function bitrev9(x : unsigned(AW-1 downto 0)) return unsigned is
        variable r : unsigned(AW-1 downto 0);
    begin
        for b in 0 to AW-1 loop
            r(b) := x(AW-1-b);
        end loop;
        return r;
    end function;

begin

    -- ------------------------------------------------------------------
    -- static frame constants
    -- ------------------------------------------------------------------
    process(clock)
        variable k1 : natural;
    begin
        if rising_edge(clock) then
            p     <= to_integer(log2m) - 1;
            mask  <= resize(shift_left(to_unsigned(1, AW+1), to_integer(log2m) - 1) - 1, AW);
            shn   <= to_integer(shift);
            if shift = 0 then
                rconst <= (others => '0');
            else
                rconst <= shift_left(to_signed(1, TW), to_integer(shift) - 1);
            end if;
            k1 := to_integer(nsel) + 2;                 -- K + 1 samples
            if sel = '0' then
                if pair = '1' then
                    frame_words <= shift_left(to_unsigned(1, 11), to_integer(log2m) - 1);
                else
                    frame_words <= shift_left(to_unsigned(1, 11), to_integer(log2m));
                end if;
            elsif pair = '1' then
                frame_words <= to_unsigned((k1 + 1) / 2, 11);
            else
                frame_words <= to_unsigned(k1, 11);
            end if;
            if FIFO_DEPTH - to_integer(unsigned(fifo_used)) >= to_integer(frame_words) + 8
               and fifo_full = '0' then
                room <= '1';
            else
                room <= '0';
            end if;
        end if;
    end process;

    -- ------------------------------------------------------------------
    -- fold saturation queue
    -- ------------------------------------------------------------------
    process(clock)
        variable f : unsigned(4 downto 0);
    begin
        if rising_edge(clock) then
            if reset = '1' then
                zf     <= (others => '0');
                zfirst <= '1';
            elsif ce = '1' and fold_vld = '1' then
                f := zf;
                if fold_sync = '1' then
                    if zfirst = '0' then f := zf + 1; end if;
                    zfirst <= '0';
                    zq(to_integer(f)) <= fold_sat;
                elsif fold_sat = '1' then
                    zq(to_integer(f)) <= '1';
                end if;
                zf <= f;
            end if;
        end if;
    end process;

    -- ------------------------------------------------------------------
    -- write side: W1 capture, W2 round add, W3 shift, W4 saturate, RAM write
    -- ------------------------------------------------------------------
    process(clock)
        variable c   : unsigned(AW-1 downto 0);
        variable v   : signed(TW-1 downto 0);
        variable s16 : signed(15 downto 0);
        variable sf  : std_logic;
        variable re16, im16 : signed(15 downto 0);
    begin
        if rising_edge(clock) then
            if reset = '1' then
                i_cnt  <= (others => '0');
                w1_vld <= '0'; w2_vld <= '0'; w3_vld <= '0'; w4_vld <= '0';
            elsif ce = '1' then
                -- W1
                if sync_in = '1' then c := (others => '0'); else c := i_cnt; end if;
                if vld_in = '1' then i_cnt <= c + 1; end if;
                w1_vld  <= vld_in;
                w1_i    <= c;
                if c = mask then w1_last <= '1'; else w1_last <= '0'; end if;
                for l in 0 to 1 loop
                    w1_re(l) <= signed(din(l*2*WF + WF - 1 downto l*2*WF));
                    w1_im(l) <= signed(din(l*2*WF + 2*WF - 1 downto l*2*WF + WF));
                end loop;
                -- W2
                w2_vld <= w1_vld; w2_i <= w1_i; w2_last <= w1_last;
                for l in 0 to 1 loop
                    w2_re(l) <= resize(w1_re(l), TW) + rconst;
                    w2_im(l) <= resize(w1_im(l), TW) + rconst;
                end loop;
                -- W3
                w3_vld <= w2_vld; w3_i <= w2_i; w3_last <= w2_last;
                for l in 0 to 1 loop
                    w3_re(l) <= shift_right(w2_re(l), shn);
                    w3_im(l) <= shift_right(w2_im(l), shn);
                end loop;
                -- W4
                w4_vld <= w3_vld; w4_i <= w3_i; w4_last <= w3_last;
                for l in 0 to 1 loop
                    if eight = '1' then
                        re16 := shift_left(resize(saturate(w3_re(l), 8), 16), 4);
                        im16 := shift_left(resize(saturate(w3_im(l), 8), 16), 4);
                        if resize(saturate(w3_re(l), 8), TW) /= w3_re(l)
                           or resize(saturate(w3_im(l), 8), TW) /= w3_im(l) then
                            sf := '1';
                        else
                            sf := '0';
                        end if;
                    else
                        re16 := saturate(w3_re(l), 16);
                        im16 := saturate(w3_im(l), 16);
                        if resize(re16, TW) /= w3_re(l) or resize(im16, TW) /= w3_im(l) then
                            sf := '1';
                        else
                            sf := '0';
                        end if;
                    end if;
                    w4_d(l)   <= std_logic_vector(im16) & std_logic_vector(re16);
                    w4_sat(l) <= sf and w3_vld;
                end loop;
            end if;
        end if;
    end process;

    -- RAM write port registers (always, so the write is a single pulse)
    process(clock)
    begin
        if rising_edge(clock) then
            ram_we <= ce and w4_vld and not reset;
            ram_wa <= wbank & shift_right(bitrev9(w4_i), AW - p);
            ram_wd <= w4_d;
        end if;
    end process;

    st_osat <= ("0" & (w4_sat(0) xor w4_sat(1))) + ("0" & (w4_sat(0) and w4_sat(1)))
               when ce = '1' and w4_vld = '1' else "00";

    -- frame completion and admission (at the clock that writes the last bin)
    process(clock)
        variable kept : boolean;
        variable fs   : std_logic;
        variable dmask: unsigned(15 downto 0);
    begin
        if rising_edge(clock) then
            drop_p <= '0';
            sent_p <= '0';
            if reset = '1' then
                wbank     <= '0';
                fsat      <= '0';
                m_w       <= (others => '0');
                first     <= '1';
                pend_drop <= '0';
                rstate    <= R_IDLE;
                rbank     <= '0';
            else
                if ce = '1' and w4_vld = '1' then
                    fs := fsat or w4_sat(0) or w4_sat(1);
                    if w4_last = '1' then
                        fsat <= '0';
                        dmask := shift_left(to_unsigned(1, 16), to_integer(decim)) - 1;
                        kept := sel = '1' or (m_w and dmask) = 0;
                        if kept then
                            if rstate = R_IDLE and room = '1' then
                                rstate <= R_RUN;
                                rbank  <= wbank;
                                wbank  <= not wbank;
                                r_m    <= m_w;
                                r_sat  <= fs or zq(to_integer(m_w(4 downto 0)));
                                r_drop <= pend_drop;
                                pend_drop <= '0';
                                sent_p <= '1';
                            else
                                pend_drop <= '1';
                                drop_p    <= '1';
                            end if;
                        end if;
                        m_w <= m_w + 1;
                    else
                        fsat <= fs;
                    end if;
                end if;
                if rstate = R_RUN and r_cnt = r_n then
                    rstate <= R_IDLE;
                end if;
            end if;
        end if;
    end process;

    -- ------------------------------------------------------------------
    -- read side
    -- ------------------------------------------------------------------
    -- request generator
    process(clock)
        variable k     : unsigned(9 downto 0);
        variable s     : unsigned(10 downto 0);
        variable qa    : unsigned(AW-1 downto 0);
        variable nsamp : natural;
    begin
        if rising_edge(clock) then
            q1_v <= '0';
            if rstate = R_IDLE then
                r_cnt <= (others => '0');
                -- steps per frame
                if sel = '0' then
                    if pair = '1' then
                        r_n <= shift_left(to_unsigned(1, 11), to_integer(log2m) - 1);
                    else
                        r_n <= shift_left(to_unsigned(1, 11), to_integer(log2m));
                    end if;
                else
                    nsamp := to_integer(nsel) + 2;
                    if pair = '1' and (nsamp mod 2) = 1 then
                        nsamp := nsamp + 1;
                    end if;
                    r_n <= to_unsigned(nsamp, 11);
                end if;
            elsif r_cnt /= r_n then
                r_cnt <= r_cnt + 1;
                s := r_cnt;
                q1_v    <= '1';
                q1_kind <= "00";
                q1_both <= '0';
                q1_odd  <= '0';
                if sel = '0' then
                    if pair = '1' then
                        -- word j: channels 2*qa, 2*qa+1, qa = (j + M/4) mod D
                        qa := (resize(s, AW) + shift_left(to_unsigned(1, AW), p - 1)) and mask;
                        q1_both <= '1';
                        q1_adr  <= rbank & qa;
                    else
                        -- sample s: channel k = (s + M/2) mod M
                        k := (resize(s, 10) + shift_left(to_unsigned(1, 10), p))
                             and (shift_left(resize(mask, 10), 1) or to_unsigned(1, 10));
                        q1_odd <= k(0);
                        q1_adr <= rbank & k(AW downto 1);
                    end if;
                    if s = 0 then q1_kind <= "01"; end if;
                else
                    if s = 0 then
                        q1_kind <= "01";
                    elsif s > to_integer(nsel) + 1 then
                        q1_kind <= "10";
                    else
                        k := list(to_integer(s) - 1);
                        q1_odd <= k(0);
                        q1_adr <= rbank & k(AW downto 1);
                    end if;
                end if;
            end if;
        end if;
    end process;

    -- header word
    process(clock)
    begin
        if rising_edge(clock) then
            if eight = '1' then
                hdr_w(15 downto 0)  <= std_logic_vector(shift_left(resize(signed(CH_MAGIC), 16), 4));
                hdr_w(31 downto 16) <= std_logic_vector(shift_left(resize(signed(r_m(7 downto 0)), 16), 4));
            else
                hdr_w(15 downto 8)  <= CH_MAGIC;
                hdr_w(7)            <= r_drop;
                hdr_w(6)            <= r_sat;
                hdr_w(5 downto 3)   <= "000";
                hdr_w(2 downto 0)   <= std_logic_vector(resize(log2m - 3, 3));
                hdr_w(31 downto 16) <= std_logic_vector(r_m);
            end if;
        end if;
    end process;

    -- frame buffer RAMs (lane 0 = even channels, lane 1 = odd)
    gen_ram : for l in 0 to 1 generate
        type mem_t is array(0 to 2**(AW+1)-1) of std_logic_vector(31 downto 0);
        signal mem : mem_t;
        attribute ramstyle : string;
        attribute ramstyle of mem : signal is "M10K, no_rw_check";
    begin
        process(clock)
        begin
            if rising_edge(clock) then
                if ram_we = '1' then
                    mem(to_integer(ram_wa)) <= ram_wd(l);
                end if;
                rd(l) <= mem(to_integer(q1_adr));
            end if;
        end process;
    end generate;

    -- RAM data stage and output (packing)
    process(clock)
        variable smp : std_logic_vector(31 downto 0);
    begin
        if rising_edge(clock) then
            q2_v    <= q1_v;
            q2_kind <= q1_kind;
            q2_both <= q1_both;
            q2_odd  <= q1_odd;
            q2_hdr  <= hdr_w;
            o_we    <= '0';
            if reset = '1' then
                have0 <= '0';
            end if;
            if q2_v = '1' and reset = '0' then
                if q2_both = '1' then
                    -- all channels, pair: one word per request
                    if q2_kind = "01" then o_data(31 downto 0) <= q2_hdr;
                    else o_data(31 downto 0) <= rd(0); end if;
                    o_data(63 downto 32) <= rd(1);
                    o_we <= '1';
                else
                    case q2_kind is
                        when "01"   => smp := q2_hdr;
                        when "10"   => smp := (others => '0');
                        when others =>
                            if q2_odd = '1' then smp := rd(1); else smp := rd(0); end if;
                    end case;
                    if pair = '0' then
                        -- both slots: a one-channel host may stream RX1 or RX2
                        o_data(31 downto 0)  <= smp;
                        o_data(63 downto 32) <= smp;
                        o_we <= '1';
                    elsif have0 = '0' then
                        hold0 <= smp;
                        have0 <= '1';
                    else
                        o_data(31 downto 0)  <= hold0;
                        o_data(63 downto 32) <= smp;
                        o_we  <= '1';
                        have0 <= '0';
                    end if;
                end if;
            end if;
        end if;
    end process;

    out_we   <= o_we;
    out_data <= o_data;
    st_drop  <= drop_p;
    st_sent  <= sent_p;
    st_frame <= m_w;

end architecture;
