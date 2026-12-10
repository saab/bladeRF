-- rx_hop.vhd
-- Autonomous RX LO hopper for the AD9361 (bladeRF 2.0 micro "scan" revision).
--
-- Steps through a table of up to 256 AD9361 RX fast lock profiles, one hop
-- every DWELL samples, starting at an exact RX timestamp. While running it
-- owns the AD9361 SPI bus, the RX1/RX2 antenna switches (SPDT) and register
-- 0x004. Per hop:
--
--   1. recall the preloaded profile (0x25A) and set the switches
--   2. write the RX port selection (0x004)
--   3. read 0x247 POLLS times (RX PLL lock), log the result per table entry
--   4. load the next profile into the other of two fast lock slots (~21 us;
--      with CTRL[8] only the bytes the host marks as changed, ~13 us typ.)
--
-- Preload mode (LAST < 8): all profiles are loaded into the AD9361's eight
-- fast lock slots once, at run; a hop is then only steps 1-3 (~2 us), so the
-- dwell is limited by the LO settling time alone.
--
-- FFT gate (scanfft revision): of every hop, the samples (sample_v) from
-- SETTLE samples after the hop on are passed to the FFT, exactly WINLEN of
-- them (fft_pass), so FFT frames of WINLEN/N per hop line up with the hops.
-- fft_run is the FFT enable: the FFT restarts with every run, and its frame
-- sequence then counts from 0 at the first hop. fft_tag counts runs (mod 16)
-- and goes into the FFT header, so the host can tell the frames of this run
-- from older ones still in flight.
--
-- On hardware the lock bit of 0x247 stays 1 in fast lock mode, even while the
-- LO settles, so the log and UNLOCKED do not prove that a hop settled.
--
-- The sample stream is never touched; hop k happens at START + k*DWELL in the
-- RX timestamp (with per-entry timing: START + the dwells of the entries
-- before it in hop order), so the host can cut the stream from the metadata
-- alone.
--
-- Nios SPI accesses are blocked (chip select held high) while the engine owns
-- the bus: they have no effect and reads return garbage. The host must not
-- use RFIC functions between run and stop.
--
-- Registers: Nios wishbone master. Host byte address = 4 * word.
--   word    access  contents
--   0x000   R       ID = 0x484F5031 ("HOP1")
--   0x001   R       INFO: [15:0] table entries (256), [16] preload mode,
--                   [17] FFT gate, [18] delta loads (CTRL[8], table word 5),
--                   [19] dwell / settle per entry (CTRL[9], table words 6, 7)
--   0x002   RW      CTRL: [0] run, [8] delta loads, [9] per-entry timing; read also [1] owns SPI,
--                   [2] first hop done, [3] preload mode active, [7:4] run tag
--   0x003   RW      LAST: index of the last table entry (entries used - 1)
--   0x004   RW      DWELL in samples (>= 2)
--   0x005   RW      START[31:0]   RX timestamp of the first hop; must lie in
--   0x006   RW      START[63:32]  the future when run is set
--   0x007   RW      POLLS: lock polls per hop, 1..255 (0.75 us each)
--   0x008   R       HOPS done since run
--   0x009   R       MISSED: hop triggers that came while still busy
--   0x00A   R       UNLOCKED: hops whose last poll was unlocked
--   0x00B   R       BUSYMAX: longest hop sequence in 80 MHz clocks
--   0x00C   RW      SETTLE: samples from a hop to the FFT window
--   0x00D   RW      WINLEN: samples per FFT window (0 = gate closed, else >= 2;
--                   SETTLE + WINLEN must not exceed DWELL)
--   0x400+e R       LOG of entry e: [7:0] last 0x247, [15:8] polls up to and
--                   including the last unlocked one (0 = always locked)
--   0x800+8e+w W    table entry e: w = 0..3 profile bytes 4w..4w+3 (LSB first),
--                   w = 4: [7:0] value for 0x004, [11:8] SPDT (rx2 & rx1)
--                   w = 6: DWELL of this entry's hop, w = 7: its SETTLE (in
--                   samples; used instead of DWELL / SETTLE with CTRL[9];
--                   SETTLE + WINLEN must not exceed DWELL, DWELL >= 2)
--                   w = 5: [15:0] bytes of the profile that need no write
--                   (delta loads): bit i set = byte i equals that of the
--                   entry two places earlier in the hop order (LAST+1 >= 2)
-- Watchdog: run clears itself after 2^WDOG_BITS clocks (3.4 s) without any
-- register access, so a crashed host does not lock the Nios out of the RFIC.
-- The configuration and table may only change while stopped (CTRL reads 0).

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;

entity rx_hop is
    generic (
        WDOG_BITS    : positive := 28
    );
    port (
        clock        : in  std_logic;     -- 80 MHz system clock = wishbone clock
        reset        : in  std_logic;

        wb_adr_i     : in  std_logic_vector(31 downto 0);
        wb_dat_i     : in  std_logic_vector(31 downto 0);
        wb_dat_o     : out std_logic_vector(31 downto 0);
        wb_we_i      : in  std_logic;
        wb_cyc_i     : in  std_logic;
        wb_ack_o     : out std_logic;

        rx_clock     : in  std_logic;
        rx_timestamp : in  unsigned(63 downto 0);

        -- FFT gate (rx_clock domain)
        sample_v     : in  std_logic := '0';  -- slot 0 sample valid
        fft_pass     : out std_logic;         -- sample_v inside the FFT window
        fft_run      : out std_logic;         -- hopper running: FFT enable
        fft_tag      : out std_logic_vector(3 downto 0);  -- run count

        -- Nios side of the AD9361 SPI bus
        nios_sclk    : in  std_logic;
        nios_mosi    : in  std_logic;
        nios_csn     : in  std_logic;
        -- AD9361 pins
        spi_sclk     : out std_logic;
        spi_mosi     : out std_logic;
        spi_csn      : out std_logic;
        spi_miso     : in  std_logic;

        owner        : out std_logic;     -- engine owns SPI bus
        spdt_valid   : out std_logic;     -- use spdt instead of the Nios value
        spdt         : out std_logic_vector(3 downto 0)
    );
end entity;

architecture arch of rx_hop is

    constant ID      : std_logic_vector(31 downto 0) := x"484F5031";
    constant CSN_GAP : natural := 3;

    -- configuration (static while running; quasi-static into rx_clock)
    signal run       : std_logic := '0';
    signal wdog      : unsigned(WDOG_BITS-1 downto 0) := (others => '0');
    signal cfg_last  : unsigned(7 downto 0)  := (others => '0');
    signal cfg_dwell : unsigned(31 downto 0) := to_unsigned(2, 32);
    signal cfg_start : unsigned(63 downto 0) := (others => '0');
    signal cfg_polls : unsigned(7 downto 0)  := to_unsigned(1, 8);
    signal cfg_settle: unsigned(31 downto 0) := (others => '0');
    signal cfg_winlen: unsigned(31 downto 0) := (others => '0');
    signal cfg_delta : std_logic := '0';     -- CTRL[8]: skip unchanged profile bytes
    signal cfg_pe    : std_logic := '0';     -- CTRL[9]: dwell and settle per entry
    -- dwell and settle of the entry recalled at the next hop (table words 6
    -- and 7), set at the end of its load: read by the rx_clock domain at
    -- that hop, rewritten only after it (false path, like the cfg_ values)
    signal nxt_dwell  : unsigned(31 downto 0) := to_unsigned(2, 32);
    signal nxt_settle : unsigned(31 downto 0) := (others => '0');
    signal dwell_x, settle_x : unsigned(31 downto 0);

    -- wishbone pipeline
    signal req, req2, req3, ack : std_logic := '0';
    signal rwe, rwe2     : std_logic := '0';
    signal radr, radr2, radr3 : unsigned(11 downto 0) := (others => '0');
    signal rdat, rdat2   : std_logic_vector(31 downto 0) := (others => '0');
    signal ctl3          : std_logic_vector(31 downto 0) := (others => '0');

    -- table and log memories
    type table_t is array(0 to 2047) of std_logic_vector(31 downto 0);
    type log_t   is array(0 to 255)  of std_logic_vector(15 downto 0);
    signal tab     : table_t := (others => (others => '0'));
    signal logmem  : log_t   := (others => (others => '0'));
    signal tab_adr : unsigned(10 downto 0) := (others => '0');
    signal tab_q   : std_logic_vector(31 downto 0) := (others => '0');
    signal log_we  : std_logic := '0';
    signal log_adr : unsigned(7 downto 0) := (others => '0');
    signal log_d   : std_logic_vector(15 downto 0) := (others => '0');
    signal log_q   : std_logic_vector(15 downto 0) := (others => '0');

    -- hop timer (rx_clock)
    signal run_rx    : std_logic;
    signal eq        : std_logic_vector(3 downto 0) := (others => '0');
    signal match     : std_logic := '0';
    signal ts0       : std_logic := '0';
    signal tick      : std_logic := '0';
    signal active    : std_logic := '0';
    signal cnt       : unsigned(31 downto 0) := (others => '0');
    signal cnt_zero  : std_logic := '0';
    signal hop_tog   : std_logic := '0';
    signal hop_sync  : std_logic;
    signal hop_last  : std_logic := '0';

    -- FFT gate (rx_clock)
    signal run_rx_d  : std_logic := '0';
    signal tag       : unsigned(3 downto 0) := (others => '0');
    signal scnt      : unsigned(31 downto 0) := (others => '0');
    signal scnt_zero : std_logic := '0';
    signal arm       : std_logic := '0';
    signal gopen     : std_logic := '0';
    signal gleft     : unsigned(31 downto 0) := (others => '0');
    signal glast     : std_logic := '0';
    signal g         : std_logic := '0';

    -- sequencer
    type state_t is (STOPPED, CLAIM, MASK, MASK2, MASK3, MASK4,
                     FETCH, FETCH2, FETCH3, LOAD, READY,
                     RECALL, PORTSEL, POLL, POLL_DONE,
                     PFETCH, PFETCH2, PFETCH3, PFETCH4,
                     TFETCH, TFETCH2, TFETCH3, TFETCH4, TFETCH5);
    signal state     : state_t := STOPPED;
    signal own       : std_logic := '0';
    signal spdt_v    : std_logic := '0';
    signal spdt_r    : std_logic_vector(3 downto 0) := (others => '0');
    signal entry     : unsigned(7 downto 0) := (others => '0');  -- entry being loaded / recalled
    signal slot      : unsigned(2 downto 0) := (others => '0');  -- fast lock slot
    signal pre       : std_logic := '0';   -- preload mode (LAST < 8)
    signal preload   : std_logic := '0';   -- loading all slots, before the first hop
    signal word      : unsigned(4 downto 0) := (others => '0');
    signal skipm     : std_logic_vector(15 downto 0) := (others => '0');  -- bytes not written
    signal wrote     : std_logic := '0';   -- a byte of this load was written
    signal nfull     : unsigned(1 downto 0) := (others => '0');  -- loads still written whole
    signal init      : std_logic := '0';   -- loading slot 1 at run (normal mode)
    signal pollcnt   : unsigned(7 downto 0) := (others => '0');
    signal unl       : unsigned(7 downto 0) := (others => '0');
    signal pending   : std_logic := '0';
    signal first     : std_logic := '0';
    signal port_r    : std_logic_vector(7 downto 0) := (others => '0');
    signal spdt_n    : std_logic_vector(3 downto 0) := (others => '0');
    signal hops, missed, unlocked, busy, busymax : unsigned(31 downto 0) := (others => '0');

    -- SPI master: SCLK idles high, data changes on rising edges and is sampled
    -- on falling edges (same as the Nios core), 40 MHz
    signal go        : std_logic := '0';
    signal tx        : std_logic_vector(47 downto 0) := (others => '0');
    signal nbits     : natural range 0 to 48 := 0;
    signal sh        : std_logic_vector(47 downto 0) := (others => '0');
    signal rx        : std_logic_vector(7 downto 0) := (others => '0');
    signal left      : natural range 0 to 48 := 0;
    signal gap       : natural range 0 to CSN_GAP := 0;
    signal m_sclk    : std_logic := '1';
    signal m_csn     : std_logic := '1';
    signal spi_busy  : std_logic := '0';

    function next_entry(e, last : unsigned(7 downto 0)) return unsigned is
    begin
        if e = last then
            return to_unsigned(0, 8);
        end if;
        return e + 1;
    end function;

    -- AD9361 SPI command word
    function cmd(wr : std_logic; bytes : positive; adr : natural) return std_logic_vector is
    begin
        return wr & std_logic_vector(to_unsigned(bytes - 1, 3)) & "00"
                  & std_logic_vector(to_unsigned(adr, 10));
    end function;

begin

    -- ------------------------------------------------------------------
    -- Pins. The Nios path stays combinational: its MISO sampling has no
    -- room for another clock.
    -- ------------------------------------------------------------------
    spi_sclk   <= m_sclk  when own = '1' else nios_sclk;
    spi_mosi   <= sh(47)  when own = '1' else nios_mosi;
    spi_csn    <= m_csn   when own = '1' else nios_csn;
    owner      <= own;
    spdt_valid <= spdt_v;
    spdt       <= spdt_r;

    -- ------------------------------------------------------------------
    -- Wishbone slave; every access is acknowledged (4 clocks)
    -- ------------------------------------------------------------------
    wb_ack_o <= ack;

    process(clock)
    begin
        if rising_edge(clock) then
            req  <= wb_cyc_i and not reset;
            rwe  <= wb_we_i;
            radr <= unsigned(wb_adr_i(11 downto 0));
            rdat <= wb_dat_i;

            req2  <= req and not reset;
            rwe2  <= rwe;
            radr2 <= radr;
            rdat2 <= rdat;

            req3  <= req2 and not reset;
            radr3 <= radr2;
            ctl3  <= (others => '0');
            case to_integer(radr2) is
                when 0  => ctl3 <= ID;
                when 1  => ctl3 <= std_logic_vector(to_unsigned(16#F0100#, 32));
                when 2  => ctl3(9 downto 0) <= cfg_pe & cfg_delta & std_logic_vector(tag) & pre & first & own & run;
                when 3  => ctl3(7 downto 0) <= std_logic_vector(cfg_last);
                when 4  => ctl3 <= std_logic_vector(cfg_dwell);
                when 5  => ctl3 <= std_logic_vector(cfg_start(31 downto 0));
                when 6  => ctl3 <= std_logic_vector(cfg_start(63 downto 32));
                when 7  => ctl3(7 downto 0) <= std_logic_vector(cfg_polls);
                when 8  => ctl3 <= std_logic_vector(hops);
                when 9  => ctl3 <= std_logic_vector(missed);
                when 10 => ctl3 <= std_logic_vector(unlocked);
                when 11 => ctl3 <= std_logic_vector(busymax);
                when 12 => ctl3 <= std_logic_vector(cfg_settle);
                when 13 => ctl3 <= std_logic_vector(cfg_winlen);
                when others => null;
            end case;

            ack <= req3 and not reset;
            if radr3(11 downto 8) = x"4" then
                wb_dat_o <= x"0000" & log_q;
            else
                wb_dat_o <= ctl3;
            end if;

            if req2 = '1' and rwe2 = '1' then
                case to_integer(radr2) is
                    when 2 => run       <= rdat2(0);
                              cfg_delta <= rdat2(8);
                              cfg_pe    <= rdat2(9);
                    when 3 => cfg_last  <= unsigned(rdat2(7 downto 0));
                    when 4 => cfg_dwell <= unsigned(rdat2);
                    when 5 => cfg_start(31 downto 0)  <= unsigned(rdat2);
                    when 6 => cfg_start(63 downto 32) <= unsigned(rdat2);
                    when 7 => cfg_polls <= unsigned(rdat2(7 downto 0));
                    when 12 => cfg_settle <= unsigned(rdat2);
                    when 13 => cfg_winlen <= unsigned(rdat2);
                    when others => null;
                end case;
            end if;
            if req2 = '1' or run = '0' then
                wdog <= (others => '0');
            else
                wdog <= wdog + 1;
                if wdog = 2**WDOG_BITS - 1 then
                    run <= '0';
                end if;
            end if;
            if reset = '1' then
                run <= '0';
            end if;
        end if;
    end process;

    memories : process(clock)
    begin
        if rising_edge(clock) then
            if req2 = '1' and rwe2 = '1' and radr2(11) = '1' then
                tab(to_integer(radr2(10 downto 0))) <= rdat2;
            end if;
            tab_q <= tab(to_integer(tab_adr));

            if log_we = '1' then
                logmem(to_integer(log_adr)) <= log_d;
            end if;
            log_q <= logmem(to_integer(radr2(7 downto 0)));
        end if;
    end process;

    -- ------------------------------------------------------------------
    -- Hop timer: first hop at timestamp START, then every DWELL samples
    -- ------------------------------------------------------------------
    U_sync_run : entity work.synchronizer
        generic map ( RESET_LEVEL => '0' )
        port map ( reset => '0', clock => rx_clock, async => run, sync => run_rx );

    dwell_x  <= nxt_dwell  when cfg_pe = '1' else cfg_dwell;
    settle_x <= nxt_settle when cfg_pe = '1' else cfg_settle;

    hop_timer : process(rx_clock)
    begin
        if rising_edge(rx_clock) then
            for i in eq'range loop
                if rx_timestamp(16*i+15 downto 16*i) = cfg_start(16*i+15 downto 16*i) then
                    eq(i) <= '1';
                else
                    eq(i) <= '0';
                end if;
            end loop;
            match <= eq(0) and eq(1) and eq(2) and eq(3);
            ts0   <= rx_timestamp(0);
            tick  <= rx_timestamp(0) xor ts0;

            if cnt = 0 then
                cnt_zero <= '1';
            else
                cnt_zero <= '0';
            end if;

            -- ticks are at least two clocks apart, so cnt_zero is settled
            if run_rx = '0' then
                active <= '0';
            elsif active = '0' then
                if match = '1' then
                    active   <= '1';
                    cnt      <= dwell_x - 1;
                    -- cnt_zero still describes the old cnt (0 after
                    -- configuration): a tick on the next clock would fire a
                    -- second hop, so the hopper fell one entry behind for
                    -- the whole run (seen on hardware: first run after load)
                    cnt_zero <= '0';
                    hop_tog  <= not hop_tog;
                end if;
            elsif tick = '1' then
                if cnt_zero = '1' then
                    cnt      <= dwell_x - 1;
                    cnt_zero <= '0';
                    hop_tog  <= not hop_tog;
                else
                    cnt <= cnt - 1;
                end if;
            end if;
        end if;
    end process;

    -- ------------------------------------------------------------------
    -- FFT gate: WINLEN samples, from SETTLE samples (ticks) after each hop
    -- ------------------------------------------------------------------
    fft_gate : process(rx_clock)
        variable hop_now : boolean;
    begin
        if rising_edge(rx_clock) then
            run_rx_d <= run_rx;
            if run_rx = '1' and run_rx_d = '0' then
                tag <= tag + 1;
            end if;

            -- the hop events of hop_timer, one clock later
            hop_now := (active = '0' and match = '1' and run_rx = '1')
                       or (active = '1' and tick = '1' and cnt_zero = '1' and run_rx = '1');

            if scnt = 0 then
                scnt_zero <= '1';
            else
                scnt_zero <= '0';
            end if;
            gopen <= '0';
            if hop_now then
                if settle_x = 0 then
                    gopen <= '1';
                    arm   <= '0';
                else
                    scnt      <= settle_x;
                    scnt_zero <= '0';
                    arm       <= '1';
                end if;
            elsif arm = '1' then
                if scnt_zero = '1' then
                    gopen <= '1';
                    arm   <= '0';
                elsif tick = '1' then
                    scnt <= scnt - 1;
                end if;
            end if;

            -- samples are at least two clocks apart, so glast is settled
            if gleft = 1 then
                glast <= '1';
            else
                glast <= '0';
            end if;
            if gopen = '1' then
                gleft <= cfg_winlen;
                glast <= '0';
                if cfg_winlen /= 0 then
                    g <= '1';
                end if;
            elsif sample_v = '1' and g = '1' then
                gleft <= gleft - 1;
                if glast = '1' then
                    g <= '0';
                end if;
            end if;

            if run_rx = '0' then
                arm <= '0';
                g   <= '0';
            end if;
        end if;
    end process;

    fft_pass <= sample_v and g and run_rx;     -- nothing after a stop
    fft_run  <= run_rx;
    fft_tag  <= std_logic_vector(tag);

    U_sync_hop : entity work.synchronizer
        generic map ( RESET_LEVEL => '0' )
        port map ( reset => '0', clock => clock, async => hop_tog, sync => hop_sync );

    -- ------------------------------------------------------------------
    -- Sequencer
    -- ------------------------------------------------------------------
    sequencer : process(clock)
        variable b : std_logic_vector(7 downto 0);
        variable a : std_logic_vector(7 downto 0);
        variable i : natural range 0 to 3;
    begin
        if rising_edge(clock) then
            go       <= '0';
            log_we   <= '0';
            hop_last <= hop_sync;
            busy     <= busy + 1;

            if hop_sync /= hop_last and own = '1' then
                pending <= '1';
                if state /= READY or pending = '1' then
                    missed <= missed + 1;
                end if;
            end if;

            case state is
                when STOPPED =>
                    own     <= '0';
                    spdt_v  <= '0';
                    pending <= '0';
                    pre     <= '0';
                    preload <= '0';
                    init    <= '0';
                    if run = '1' then
                        first    <= '0';
                        hops     <= (others => '0');
                        missed   <= (others => '0');
                        unlocked <= (others => '0');
                        busymax  <= (others => '0');
                        state    <= CLAIM;
                    end if;

                -- take the bus between two Nios transactions
                when CLAIM =>
                    if run = '0' then
                        state <= STOPPED;
                    elsif nios_csn = '1' then
                        own   <= '1';
                        entry <= (others => '0');
                        slot  <= (others => '0');
                        if cfg_last < 8 then
                            pre     <= '1';
                            preload <= '1';
                        else
                            -- slot 1 gets the entry that precedes entry 1 by
                            -- two in the hop order (LAST), slot 0 entry 0: so
                            -- even the load after the first hop can skip bytes
                            entry <= cfg_last;
                            slot  <= "001";
                            init  <= '1';
                        end if;
                        word  <= (others => '0');
                        nfull <= "10";
                        state <= MASK;
                    end if;

                -- skip mask of the entry (table word 5). Normal mode, delta on:
                -- slot s last held the entry loaded two hops ago, the host
                -- marks the bytes equal to it. Whole loads: preload mode and
                -- the two loads at run, before the first hop.
                when MASK =>
                    tab_adr <= entry & "101";
                    state   <= MASK2;
                when MASK2 =>
                    state   <= MASK3;
                when MASK3 =>
                    state   <= MASK4;
                when MASK4 =>
                    if cfg_delta = '1' and pre = '0' and nfull = 0 then
                        skipm <= tab_q(15 downto 0);
                    else
                        skipm <= (others => '0');
                    end if;
                    wrote <= '0';
                    state <= FETCH;

                -- one table word holds profile bytes 4w..4w+3
                when FETCH =>
                    tab_adr <= entry & "0" & word(3 downto 2);
                    state   <= FETCH2;
                when FETCH2 =>
                    state   <= FETCH3;
                when FETCH3 =>
                    state   <= LOAD;

                -- words 0..15: profile bytes (each transfer also strobes the
                -- previous byte in), 16: last strobe, 17: clock off
                when LOAD =>
                    if spi_busy = '0' and go = '0' then
                        i := to_integer(word(1 downto 0));
                        b := tab_q(8*i+7 downto 8*i);
                        a := "0" & std_logic_vector(slot) & std_logic_vector(word(3 downto 0));
                        if word < 16 and skipm(to_integer(word(3 downto 0))) = '1' then
                            null;                       -- unchanged byte
                        elsif word < 16 and wrote = '0' then
                            go    <= '1';
                            wrote <= '1';
                            tx    <= cmd('1', 2, 16#25D#) & b & a & x"0000";
                            nbits <= 32;
                        elsif word < 16 then
                            go    <= '1';
                            tx    <= cmd('1', 4, 16#25F#) & x"0300" & b & a;
                            nbits <= 48;
                        elsif word = 16 then
                            go    <= wrote;
                            tx    <= cmd('1', 1, 16#25F#) & x"03000000";
                            nbits <= 24;
                        else
                            go    <= '1';
                            tx    <= cmd('1', 1, 16#25F#) & x"00000000";
                            nbits <= 24;
                        end if;
                        -- port/SPDT word of this entry, fetched below
                        if word = 17 and preload = '1' then
                            -- preload mode: all entries into slots 0..LAST,
                            -- then the port word of entry 0
                            word <= (others => '0');
                            if entry = cfg_last then
                                preload <= '0';
                                entry   <= (others => '0');
                                slot    <= (others => '0');
                                state   <= PFETCH;
                            else
                                entry <= entry + 1;
                                slot  <= slot + 1;
                                state <= MASK;
                            end if;
                        elsif word = 17 and init = '1' then
                            init  <= '0';
                            nfull <= nfull - 1;
                            word  <= (others => '0');
                            entry <= (others => '0');
                            slot  <= (others => '0');
                            state <= MASK;
                        elsif word = 17 then
                            port_r <= tab_q(7 downto 0);
                            spdt_n <= tab_q(11 downto 8);
                            if nfull /= 0 then
                                nfull <= nfull - 1;
                            end if;
                            state  <= TFETCH;
                            busy   <= busy;
                            if busy > busymax and first = '1' then
                                busymax <= busy;
                            end if;
                        else
                            word <= word + 1;
                            if word = 15 then
                                tab_adr <= entry & "100";
                            elsif word(1 downto 0) = 3 then
                                state <= FETCH;
                            end if;
                        end if;
                    end if;

                when READY =>
                    if spi_busy = '0' and go = '0' then
                        if run = '0' then
                            state <= STOPPED;
                        elsif pending = '1' then
                            pending <= '0';
                            busy    <= (others => '0');
                            state   <= RECALL;
                        end if;
                    end if;

                when RECALL =>
                    tx     <= cmd('1', 1, 16#25A#) & std_logic_vector(slot) & "00001" & x"000000";
                    nbits  <= 24;
                    go     <= '1';
                    spdt_r <= spdt_n;
                    spdt_v <= '1';
                    hops   <= hops + 1;
                    first  <= '1';
                    state  <= PORTSEL;

                when PORTSEL =>
                    if spi_busy = '0' and go = '0' then
                        tx      <= cmd('1', 1, 16#004#) & port_r & x"000000";
                        nbits   <= 24;
                        go      <= '1';
                        pollcnt <= (others => '0');
                        unl     <= (others => '0');
                        state   <= POLL;
                    end if;

                when POLL =>
                    if spi_busy = '0' and go = '0' then
                        tx      <= cmd('0', 1, 16#247#) & x"00000000";
                        nbits   <= 24;
                        go      <= '1';
                        pollcnt <= pollcnt + 1;
                        state   <= POLL_DONE;
                    end if;

                when POLL_DONE =>
                    if spi_busy = '0' and go = '0' then
                        if rx(1) = '0' then
                            unl <= pollcnt;
                        end if;
                        if pollcnt < cfg_polls then
                            state <= POLL;
                        else
                            log_we  <= '1';
                            log_adr <= entry;
                            log_d   <= std_logic_vector(unl) & rx;
                            if rx(1) = '0' then
                                log_d    <= std_logic_vector(pollcnt) & rx;
                                unlocked <= unlocked + 1;
                            end if;
                            entry <= next_entry(entry, cfg_last);
                            word  <= (others => '0');
                            if pre = '1' then
                                -- every profile is in its slot already
                                slot  <= resize(next_entry(entry, cfg_last), 3);
                                state <= PFETCH;
                            else
                                slot  <= "00" & not slot(0);
                                state <= MASK;
                            end if;
                        end if;
                    end if;

                -- preload mode: only the port / SPDT word of the next entry
                when PFETCH =>
                    tab_adr <= entry & "100";
                    state   <= PFETCH2;
                when PFETCH2 =>
                    state   <= PFETCH3;
                when PFETCH3 =>
                    state   <= PFETCH4;
                when PFETCH4 =>
                    port_r <= tab_q(7 downto 0);
                    spdt_n <= tab_q(11 downto 8);
                    state  <= TFETCH;
                    busy   <= busy;
                    if busy > busymax and first = '1' then
                        busymax <= busy;
                    end if;

                -- dwell and settle of the entry recalled next (tab_q follows
                -- tab_adr one clock later)
                when TFETCH =>
                    tab_adr <= entry & "110";
                    state   <= TFETCH2;
                when TFETCH2 =>
                    state   <= TFETCH3;
                when TFETCH3 =>
                    nxt_dwell <= unsigned(tab_q);
                    tab_adr   <= entry & "111";
                    state     <= TFETCH4;
                when TFETCH4 =>
                    state     <= TFETCH5;
                when TFETCH5 =>
                    nxt_settle <= unsigned(tab_q);
                    state      <= READY;
            end case;

            if reset = '1' then
                state  <= STOPPED;
                own    <= '0';
                spdt_v <= '0';
            end if;
        end if;
    end process;

    -- ------------------------------------------------------------------
    -- SPI master, one bit per two clocks
    -- ------------------------------------------------------------------
    spi_master : process(clock)
    begin
        if rising_edge(clock) then
            if go = '1' then
                sh       <= tx;
                left     <= nbits;
                m_csn    <= '0';
                m_sclk   <= '1';
                spi_busy <= '1';
                gap      <= CSN_GAP;
            elsif spi_busy = '1' then
                if left > 0 then
                    if m_sclk = '1' then
                        m_sclk <= '0';                  -- slave samples MOSI
                    else
                        m_sclk <= '1';                  -- next bit; sample MISO
                        rx     <= rx(6 downto 0) & spi_miso;
                        sh     <= sh(46 downto 0) & '0';
                        left   <= left - 1;
                    end if;
                elsif gap = 0 then
                    spi_busy <= '0';
                else
                    m_csn <= '1';
                    gap   <= gap - 1;
                end if;
            end if;
            if reset = '1' then
                m_csn    <= '1';
                m_sclk   <= '1';
                spi_busy <= '0';
            end if;
        end if;
    end process;

end architecture;
