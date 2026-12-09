-- fft_reorder_bfp.vhd
-- Bit-reversed -> natural order reorder (ping-pong), fftshift, block floating
-- point to 16 bits, in-band header insertion and frame decimation.
--
--   Write side: frame n in bit-reversed order is written to bank wbank at
--               address bitrev(n). The OR of all sample magnitudes is tracked.
--   At the end of a frame the banks swap and the exponent
--               e = max(0, bitlen(max|v|) - 15) is latched per channel.
--   Read side:  one word per enable, j = 0..N-1, address j xor N/2
--               (fftshift: first word = bin -N/2, last = bin N/2-1).
--               Output = round(v / 2^e), saturated to 16 bits.
--               Words j = 0 and 1 are replaced by the header:
--                 word0.I = x"F00F"                 word0.Q = frame sequence
--                 word1.I = A | log2N | win | decim | e (4|4|1|2|5 bits)
--                 (A = hdr_tag, HDR_NIBBLE x"A" unless a user sets it,
--                 e.g. the scanfft revision's run tag)
--                 word1.Q = not (word0.Q xor word1.I)
--   fmt8 = '1' (bladeRF 8-bit / SC8_Q7 mode): the mantissa is 8 bits, placed in
--   bits 11..4 so fifo_writer's 8-bit packer transmits it unchanged, and the
--   header takes 4 words (bins -N/2 .. -N/2+3), one byte per field:
--                 w0 = (F0, 0F)  w1 = (seq lo, seq hi)
--                 w2 = (log2N|win|decim|1, 101|e)  w3 = not(w1 xor w2)
--   Output latency: one frame + 2 enables.

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;

library work;
    use work.fft_pkg.all;

entity fft_reorder_bfp is
    generic (
        NCH       : positive := 2;
        LOG2N_MAX : positive := 12;
        WF        : positive := 27      -- width of the incoming FFT values
    );
    port (
        clock    : in  std_logic;
        reset    : in  std_logic;
        ce       : in  std_logic;
        log2n    : in  unsigned(3 downto 0);
        win_en   : in  std_logic;
        decim    : in  unsigned(1 downto 0);  -- keep 1 of 4^decim frames
        fmt8     : in  std_logic;             -- '1': 8-bit output for SC8_Q7
        hdr_tag  : in  std_logic_vector(3 downto 0) := HDR_NIBBLE;  -- 16-bit header nibble

        sync_in  : in  std_logic;
        vld_in   : in  std_logic;
        din      : in  std_logic_vector(NCH*2*WF-1 downto 0);

        sync_out : out std_logic;
        vld_out  : out std_logic;
        dout     : out std_logic_vector(NCH*32-1 downto 0)   -- per ch: Q(16) & I(16)
    );
end entity;

architecture arch of fft_reorder_bfp is

    constant NMAX : natural := 2**LOG2N_MAX;
    constant RW   : natural := NCH*2*WF;

    type mem_t   is array(0 to 2*NMAX-1) of std_logic_vector(RW-1 downto 0);
    type mag_t   is array(0 to NCH-1) of unsigned(WF-1 downto 0);
    type exp_t   is array(0 to NCH-1) of unsigned(4 downto 0);
    type o_arr_t is array(0 to NCH-1) of signed(15 downto 0);

    signal mem : mem_t;
    attribute ramstyle : string;
    attribute ramstyle of mem : signal is "M10K, no_rw_check";

    -- write side
    signal wcnt     : unsigned(LOG2N_MAX-1 downto 0) := (others => '0');
    signal wbank    : std_logic := '0';
    signal waligned : std_logic := '0';
    signal wok      : std_logic := '0';
    signal mag_or   : mag_t := (others => (others => '0'));

    -- read side
    signal rcnt     : unsigned(LOG2N_MAX-1 downto 0) := (others => '0');
    signal rbank    : std_logic := '1';
    signal rok      : std_logic := '0';
    signal rkeep    : std_logic := '0';
    signal rexp     : exp_t := (others => (others => '0'));
    signal rseq     : unsigned(15 downto 0) := (others => '0');
    signal seq      : unsigned(15 downto 0) := (others => '0');
    signal ractive  : std_logic := '0';

    -- read pipeline
    signal q        : std_logic_vector(RW-1 downto 0);
    signal r1_j     : unsigned(LOG2N_MAX-1 downto 0) := (others => '0');
    signal r1_vld   : std_logic := '0';
    signal r1_exp   : exp_t := (others => (others => '0'));
    signal r1_seq   : unsigned(15 downto 0) := (others => '0');
    signal r1_log2n : unsigned(3 downto 0) := (others => '0');

    -- Scale pipeline (timing at the 125 MHz rx_clock):
    --   ra: RAM output register
    --   rb: rounding add  (x + 2^(e-1))
    --   rc: shift right by e
    --   r2: saturate
    -- then header insertion into the output register.
    type rnd_arr_t is array(0 to NCH-1) of signed(WF downto 0);

    signal q_r      : std_logic_vector(RW-1 downto 0) := (others => '0');
    signal ra_j     : unsigned(LOG2N_MAX-1 downto 0) := (others => '0');
    signal ra_vld   : std_logic := '0';
    signal ra_exp   : exp_t := (others => (others => '0'));
    signal ra_seq   : unsigned(15 downto 0) := (others => '0');
    signal ra_log2n : unsigned(3 downto 0) := (others => '0');

    signal rnd_i, rnd_q : rnd_arr_t := (others => (others => '0'));
    signal rb_j     : unsigned(LOG2N_MAX-1 downto 0) := (others => '0');
    signal rb_vld   : std_logic := '0';
    signal rb_exp   : exp_t := (others => (others => '0'));
    signal rb_seq   : unsigned(15 downto 0) := (others => '0');
    signal rb_log2n : unsigned(3 downto 0) := (others => '0');

    type sh_arr_t is array(0 to NCH-1) of signed(WF-1 downto 0);
    signal sh_i, sh_q : sh_arr_t := (others => (others => '0'));
    signal rc_j     : unsigned(LOG2N_MAX-1 downto 0) := (others => '0');
    signal rc_vld   : std_logic := '0';
    signal rc_exp   : exp_t := (others => (others => '0'));
    signal rc_seq   : unsigned(15 downto 0) := (others => '0');
    signal rc_log2n : unsigned(3 downto 0) := (others => '0');

    signal sc_i, sc_q : o_arr_t := (others => (others => '0'));
    signal r2_j     : unsigned(LOG2N_MAX-1 downto 0) := (others => '0');
    signal r2_vld   : std_logic := '0';
    signal r2_exp   : exp_t := (others => (others => '0'));
    signal r2_seq   : unsigned(15 downto 0) := (others => '0');
    signal r2_log2n : unsigned(3 downto 0) := (others => '0');

    signal o_i, o_q : o_arr_t := (others => (others => '0'));
    signal o_vld, o_sync : std_logic := '0';

    signal last_n   : unsigned(LOG2N_MAX-1 downto 0) := (others => '0');
    signal half_n   : unsigned(LOG2N_MAX-1 downto 0) := (others => '0');
    signal addr_sh  : unsigned(3 downto 0) := (others => '0');
    signal wn_eff   : unsigned(LOG2N_MAX-1 downto 0);
    signal swap     : std_logic;
    signal ram_waddr, ram_raddr : unsigned(LOG2N_MAX downto 0);
    -- write port registered (one ce late): the address comes from sync_in
    -- through bitrev and a variable shift and fans out to every M10K
    signal wp_addr  : unsigned(LOG2N_MAX downto 0) := (others => '0');
    signal wp_data  : std_logic_vector(din'range) := (others => '0');

    function magnitude(v : signed) return unsigned is
    begin
        -- ones'-complement magnitude: bit length of the result is the number
        -- of bits needed (excluding sign) to hold v
        if v(v'high) = '1' then
            return unsigned(not v);
        else
            return unsigned(v);
        end if;
    end function;

    function bitlen(m : unsigned) return natural is
    begin
        for i in m'high downto m'low loop
            if m(i) = '1' then
                return i - m'low + 1;
            end if;
        end loop;
        return 0;
    end function;

    -- round_shift() + saturate split over three pipeline stages:
    --   round_add: v + 2^(e-1) (nothing for e = 0), one bit wider than v
    --   shift_e:   shift right by e, back to the width of v
    --   sat16/sat8: saturate to the output format
    function round_add(v : signed; e : unsigned) return signed is
        variable t : signed(v'length downto 0) := resize(v, v'length+1);
    begin
        if e /= 0 then
            t := t + shift_left(to_signed(1, v'length+1), to_integer(e) - 1);
        end if;
        return t;
    end function;

    function shift_e(t : signed; e : unsigned) return signed is
    begin
        return resize(shift_right(t, to_integer(e)), t'length-1);
    end function;

    function sat16(v : signed) return signed is
    begin
        return saturate(v, 16);
    end function;

    -- 8-bit mantissa placed in bits 11..4, where fifo_writer's SC8 packer
    -- picks it up (it sends data(11 downto 4))
    function sat8(v : signed) return signed is
    begin
        return shift_left(resize(saturate(v, 8), 16), 4);
    end function;

    function b2w(b : std_logic_vector(7 downto 0)) return signed is
    begin
        return shift_left(resize(signed(b), 16), 4);
    end function;

begin

    -- frame constants; registered, since log2n only changes while the core
    -- is held in reset
    process(clock)
    begin
        if rising_edge(clock) then
            last_n  <= shift_right(to_unsigned(NMAX-1, LOG2N_MAX), LOG2N_MAX - to_integer(log2n));
            half_n  <= shift_right(to_unsigned(NMAX/2, LOG2N_MAX), LOG2N_MAX - to_integer(log2n));
            addr_sh <= to_unsigned(LOG2N_MAX - to_integer(log2n), addr_sh'length);
        end if;
    end process;
    wn_eff <= (others => '0') when sync_in = '1' else wcnt;
    swap   <= '1' when wn_eff = last_n else '0';

    -- addresses: write = bank & bitrev_{log2n}(n), read = bank & (j xor N/2)
    ram_waddr <= wbank & shift_right(bitrev(wn_eff, LOG2N_MAX), to_integer(addr_sh));
    ram_raddr <= rbank & (rcnt xor half_n);

    -- simple dual-port RAM, registered read (M10K).
    -- Writes land one ce after their sample. Each write keeps its own bank
    -- bit, so the only write that lands after a bank swap is the last sample
    -- of a frame (address N-1 of the bank just handed to the read side),
    -- which the read side reaches N/2 enables later (j xor N/2 = N-1).
    U_ram : process(clock)
    begin
        if rising_edge(clock) then
            if ce = '1' then
                wp_addr <= ram_waddr;
                wp_data <= din;
                mem(to_integer(wp_addr)) <= wp_data;
                q <= mem(to_integer(ram_raddr));
            end if;
        end if;
    end process;

    -- ------------------------------------------------------------------
    -- Write side + bank control
    -- ------------------------------------------------------------------
    process(clock)
        variable wn    : unsigned(LOG2N_MAX-1 downto 0);
        variable m     : mag_t;
        variable bl    : natural;
        variable ok    : std_logic;
    begin
        if rising_edge(clock) then
            if reset = '1' then
                wcnt     <= (others => '0');
                wbank    <= '0';
                rbank    <= '1';
                waligned <= '0';
                wok      <= '0';
                rok      <= '0';
                rkeep    <= '0';
                ractive  <= '0';
                seq      <= (others => '0');
                mag_or   <= (others => (others => '0'));
            elsif ce = '1' then
                wn := wn_eff;
                if sync_in = '1' then
                    waligned <= '1';
                end if;

                -- magnitude tracking (includes this sample)
                for ch in 0 to NCH-1 loop
                    m(ch) := mag_or(ch)
                          or magnitude(signed(din(ch*2*WF + WF - 1 downto ch*2*WF)))
                          or magnitude(signed(din(ch*2*WF + 2*WF - 1 downto ch*2*WF + WF)));
                end loop;

                if wn = 0 then
                    ok := vld_in and (waligned or sync_in);
                else
                    ok := wok and vld_in;
                end if;

                if wn = last_n then
                    -- end of frame: swap banks, latch exponent and status
                    wcnt    <= (others => '0');
                    wbank   <= not wbank;
                    rbank   <= wbank;
                    rok     <= ok;
                    ractive <= '1';
                    for ch in 0 to NCH-1 loop
                        bl := bitlen(m(ch));
                        if fmt8 = '1' and bl > 7 then
                            rexp(ch) <= to_unsigned(bl - 7, 5);
                        elsif fmt8 = '0' and bl > 15 then
                            rexp(ch) <= to_unsigned(bl - 15, 5);
                        else
                            rexp(ch) <= (others => '0');
                        end if;
                    end loop;
                    rseq <= seq;
                    case decim is
                        when "00"   => rkeep <= '1';
                        when "01"   => if seq(1 downto 0) = 0 then rkeep <= '1'; else rkeep <= '0'; end if;
                        when "10"   => if seq(3 downto 0) = 0 then rkeep <= '1'; else rkeep <= '0'; end if;
                        when others => if seq(5 downto 0) = 0 then rkeep <= '1'; else rkeep <= '0'; end if;
                    end case;
                    if ok = '1' then
                        seq <= seq + 1;
                    end if;
                    mag_or <= (others => (others => '0'));
                    wok    <= '0';
                else
                    wcnt   <= wn + 1;
                    mag_or <= m;
                    wok    <= ok;
                end if;
            end if;
        end if;
    end process;

    -- ------------------------------------------------------------------
    -- Read side
    -- ------------------------------------------------------------------
    process(clock)
    begin
        if rising_edge(clock) then
            if reset = '1' then
                rcnt   <= (others => '0');
                r1_vld <= '0';
            elsif ce = '1' then
                r1_j     <= rcnt;
                r1_vld   <= rok and rkeep and ractive;
                r1_exp   <= rexp;
                r1_seq   <= rseq;
                r1_log2n <= log2n;
                -- restart the read at every bank swap; otherwise free-run
                if swap = '1' or rcnt = last_n then
                    rcnt <= (others => '0');
                else
                    rcnt <= rcnt + 1;
                end if;
            end if;
        end if;
    end process;

    -- ------------------------------------------------------------------
    -- Scale (registered), then header insertion and output register
    -- ------------------------------------------------------------------
    process(clock)
        variable vi, vq : signed(WF-1 downto 0);
    begin
        if rising_edge(clock) then
            if reset = '1' then
                ra_vld <= '0';
                rb_vld <= '0';
                rc_vld <= '0';
                r2_vld <= '0';
            elsif ce = '1' then
                -- ra: RAM output register
                q_r      <= q;
                ra_j     <= r1_j;
                ra_vld   <= r1_vld;
                ra_exp   <= r1_exp;
                ra_seq   <= r1_seq;
                ra_log2n <= r1_log2n;

                -- rb: rounding add
                for ch in 0 to NCH-1 loop
                    vi := signed(q_r(ch*2*WF + WF - 1 downto ch*2*WF));
                    vq := signed(q_r(ch*2*WF + 2*WF - 1 downto ch*2*WF + WF));
                    rnd_i(ch) <= round_add(vi, ra_exp(ch));
                    rnd_q(ch) <= round_add(vq, ra_exp(ch));
                end loop;
                rb_j     <= ra_j;
                rb_vld   <= ra_vld;
                rb_exp   <= ra_exp;
                rb_seq   <= ra_seq;
                rb_log2n <= ra_log2n;

                -- rc: shift
                for ch in 0 to NCH-1 loop
                    sh_i(ch) <= shift_e(rnd_i(ch), rb_exp(ch));
                    sh_q(ch) <= shift_e(rnd_q(ch), rb_exp(ch));
                end loop;
                rc_j     <= rb_j;
                rc_vld   <= rb_vld;
                rc_exp   <= rb_exp;
                rc_seq   <= rb_seq;
                rc_log2n <= rb_log2n;

                -- r2: saturate
                for ch in 0 to NCH-1 loop
                    if fmt8 = '0' then
                        sc_i(ch) <= sat16(sh_i(ch));
                        sc_q(ch) <= sat16(sh_q(ch));
                    else
                        sc_i(ch) <= sat8(sh_i(ch));
                        sc_q(ch) <= sat8(sh_q(ch));
                    end if;
                end loop;
                r2_j     <= rc_j;
                r2_vld   <= rc_vld;
                r2_exp   <= rc_exp;
                r2_seq   <= rc_seq;
                r2_log2n <= rc_log2n;
            end if;
        end if;
    end process;

    process(clock)
        variable h1     : std_logic_vector(15 downto 0);
        variable i2, q2 : std_logic_vector(7 downto 0);
    begin
        if rising_edge(clock) then
            if reset = '1' then
                o_vld  <= '0';
                o_sync <= '0';
            elsif ce = '1' then
                for ch in 0 to NCH-1 loop
                    h1 := hdr_tag & std_logic_vector(r2_log2n) & win_en
                          & std_logic_vector(decim) & std_logic_vector(r2_exp(ch));
                    -- 8-bit header bytes
                    i2 := std_logic_vector(r2_log2n) & win_en & std_logic_vector(decim) & '1';
                    q2 := "101" & std_logic_vector(r2_exp(ch));
                    if fmt8 = '0' then
                        if r2_j = 0 then
                            o_i(ch) <= signed(HDR_MAGIC);
                            o_q(ch) <= signed(r2_seq);
                        elsif r2_j = 1 then
                            o_i(ch) <= signed(h1);
                            o_q(ch) <= signed(not (std_logic_vector(r2_seq) xor h1));
                        else
                            o_i(ch) <= sc_i(ch);
                            o_q(ch) <= sc_q(ch);
                        end if;
                    else
                        case to_integer(r2_j) is
                            when 0 =>
                                o_i(ch) <= b2w(HDR_MAGIC(15 downto 8));
                                o_q(ch) <= b2w(HDR_MAGIC(7 downto 0));
                            when 1 =>
                                o_i(ch) <= b2w(std_logic_vector(r2_seq(7 downto 0)));
                                o_q(ch) <= b2w(std_logic_vector(r2_seq(15 downto 8)));
                            when 2 =>
                                o_i(ch) <= b2w(i2);
                                o_q(ch) <= b2w(q2);
                            when 3 =>
                                o_i(ch) <= b2w(not (std_logic_vector(r2_seq(7 downto 0)) xor i2));
                                o_q(ch) <= b2w(not (std_logic_vector(r2_seq(15 downto 8)) xor q2));
                            when others =>
                                o_i(ch) <= sc_i(ch);
                                o_q(ch) <= sc_q(ch);
                        end case;
                    end if;
                end loop;
                o_vld  <= r2_vld;
                if r2_j = 0 then o_sync <= r2_vld; else o_sync <= '0'; end if;
            end if;
        end if;
    end process;

    sync_out <= o_sync;
    vld_out  <= o_vld;
    gen_out : for ch in 0 to NCH-1 generate
        dout(ch*32 + 15 downto ch*32)      <= std_logic_vector(o_i(ch));
        dout(ch*32 + 31 downto ch*32 + 16) <= std_logic_vector(o_q(ch));
    end generate;

end architecture;
