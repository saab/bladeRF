-- Self-checking test of rx_hop against a model of the AD9361 SPI port with its
-- RX fast lock memory: table contents reach the right slot before each recall,
-- hops are DWELL samples apart, port/SPDT/lock log, bus hand-over and stop;
-- preload mode (all profiles in the eight slots, LAST < 8); the FFT gate
-- (WINLEN samples from SETTLE after every hop) and the run tag.
library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;

entity tb_rx_hop is end entity;

architecture tb of tb_rx_hop is
    constant NA     : natural := 10;      -- table entries, normal mode
    constant NB     : natural := 3;       -- table entries, preload mode
    constant DWELL  : natural := 2500;    -- samples (~40.7 us at 61.44 MSPS)
    constant DWELLB : natural := 600;     -- preload mode (~9.8 us)

    signal clock, rx_clock : std_logic := '0';
    signal done   : boolean := false;
    signal reset  : std_logic := '1';
    signal adr, dat, q : std_logic_vector(31 downto 0) := (others => '0');
    signal we, cyc, ack : std_logic := '0';
    signal ts     : unsigned(63 downto 0) := (others => '0');
    signal sample_v : std_logic := '0';
    signal fft_pass, fft_run : std_logic;
    signal fft_tag : std_logic_vector(3 downto 0);
    signal n_sclk, n_mosi, n_csn : std_logic := '1';
    signal sclk, mosi, csn, owner, sv : std_logic;
    signal miso   : std_logic := '0';
    signal spdt   : std_logic_vector(3 downto 0);

    type fl_t is array(0 to 127) of std_logic_vector(7 downto 0);
    signal fl     : fl_t := (others => x"EE");
    signal reg4   : std_logic_vector(7 downto 0) := x"00";
    signal recalls: natural := 0;
    signal nios_writes : natural := 0;
    signal unlock_for  : time := 3 us;
    signal t_recall    : time := 0 ns;
    signal strict      : boolean := true;    -- check every recall (off for the overload test)

    -- current phase, set by stim while the hopper is stopped
    signal rbase   : natural := 0;           -- recalls before this run
    signal n_ent   : natural := NA;
    signal preload : boolean := false;
    signal start_s : natural := 3000;
    signal dwell_s : natural := DWELL;
    signal settle_s, winlen_s : natural := 0;
    signal windows : natural := 0;           -- complete FFT windows checked

    function prof(e, w : natural) return std_logic_vector is
    begin
        return std_logic_vector(to_unsigned((e * 37 + w * 5 + 11) mod 256, 8));
    end function;
begin
    clock    <= not clock    after 6.25 ns when not done;
    rx_clock <= not rx_clock after 4.069 ns when not done;

    -- one sample (and timestamp count) every other rx_clock, as at 61.44 MSPS
    process(rx_clock)
        variable t : boolean := false;
    begin
        if rising_edge(rx_clock) then
            if t then ts <= ts + 1; end if;
            sample_v <= '1' when t else '0';
            t := not t;
        end if;
    end process;

    dut : entity work.rx_hop
        generic map ( WDOG_BITS => 15 )      -- 410 us
        port map (
            clock => clock, reset => reset,
            wb_adr_i => adr, wb_dat_i => dat, wb_dat_o => q, wb_we_i => we,
            wb_cyc_i => cyc, wb_ack_o => ack,
            rx_clock => rx_clock, rx_timestamp => ts,
            sample_v => sample_v, fft_pass => fft_pass, fft_run => fft_run, fft_tag => fft_tag,
            nios_sclk => n_sclk, nios_mosi => n_mosi, nios_csn => n_csn,
            spi_sclk => sclk, spi_mosi => mosi, spi_csn => csn, spi_miso => miso,
            owner => owner, spdt_valid => sv, spdt => spdt);

    -- FFT gate: every pass lies in [SETTLE, SETTLE + WINLEN + 3) of its hop,
    -- and each hop passes exactly WINLEN samples
    gate_mon : process(rx_clock)
        variable k, cur : integer := -1;
        variable cnt    : natural := 0;
        variable rel, pos : integer;
    begin
        if rising_edge(rx_clock) then
            if fft_pass = '1' then
                assert fft_run = '1' report "gate open while stopped" severity failure;
                rel := to_integer(ts) - start_s;
                assert rel >= 0 report "gate before start" severity failure;
                k   := rel / dwell_s;
                pos := rel mod dwell_s;
                assert pos >= settle_s and pos < settle_s + winlen_s + 3
                    report "pass outside the window: pos " & integer'image(pos) severity failure;
                if k /= cur then
                    if cur >= 0 and strict then
                        assert cnt = winlen_s report "window of " & integer'image(cnt)
                            & " samples" severity failure;
                        windows <= windows + 1;
                    end if;
                    cur := k;
                    cnt := 0;
                end if;
                cnt := cnt + 1;
            end if;
            if fft_run = '0' then
                cur := -1;
                cnt := 0;
            end if;
        end if;
    end process;

    -- AD9361: samples MOSI on falling SCLK, drives MISO after rising SCLK
    ad9361 : process
        variable cmd   : std_logic_vector(15 downto 0);
        variable b     : std_logic_vector(7 downto 0);
        variable a, e, r, slot : natural;
        variable paddr, pdata, rd : std_logic_vector(7 downto 0) := x"00";
        variable last_ts : unsigned(63 downto 0) := (others => '0');
        variable aborted : boolean;
    begin
        wait until falling_edge(csn);
        aborted := false;
        for i in 15 downto 0 loop
            wait until falling_edge(sclk) or rising_edge(csn);
            if csn = '1' then aborted := true; exit; end if;
            cmd(i) := mosi;
        end loop;
        if not aborted then
            a := to_integer(unsigned(cmd(9 downto 0)));
            for k in 0 to to_integer(unsigned(cmd(14 downto 12))) loop
                if cmd(15) = '0' then
                    assert a = 16#247# report "unexpected read" severity failure;
                    rd := x"80";
                    if now - t_recall > unlock_for then rd := x"02"; end if;
                end if;
                for i in 7 downto 0 loop
                    if cmd(15) = '0' then
                        wait until rising_edge(sclk);
                        miso <= rd(i) after 8 ns;
                    end if;
                    wait until falling_edge(sclk);
                    b(i) := mosi;
                end loop;
                if cmd(15) = '1' then
                    if owner = '0' then
                        nios_writes <= nios_writes + 1;
                    end if;
                    case a is
                        when 16#25D# => pdata := b;
                        when 16#25C# => paddr := b;
                        when 16#25E# => null;
                        when 16#25F# =>
                            if b(1 downto 0) = "11" then
                                fl(to_integer(unsigned(paddr(6 downto 0)))) <= pdata;
                            end if;
                        when 16#004# => reg4 <= b;
                        when 16#25A# =>
                            r := recalls - rbase;
                            if strict then
                            e := r mod n_ent;
                            if preload then slot := e; else slot := r mod 2; end if;
                            wait for 1 ns;
                            assert b(4 downto 0) = "00001" report "bad recall" severity failure;
                            assert to_integer(unsigned(b(7 downto 5))) = slot
                                report "wrong slot" severity failure;
                            for w in 0 to 15 loop
                                assert fl(16 * slot + w) = prof(e, w)
                                    report "wrong profile byte " & integer'image(w)
                                         & " at recall " & integer'image(r) severity failure;
                            end loop;
                            assert to_integer(unsigned(spdt)) = e + 1 and sv = '1'
                                report "wrong spdt" severity failure;
                            if r = 0 then
                                assert to_integer(ts) - start_s < 60 and to_integer(ts) >= start_s
                                    report "late start" severity failure;
                            else
                                assert abs(to_integer(ts - last_ts) - dwell_s) <= 2
                                    report "bad hop spacing" severity failure;
                                assert to_integer(unsigned(reg4)) = 16 * ((r - 1) mod n_ent) + 3
                                    report "wrong port" severity failure;
                            end if;
                            end if;
                            last_ts := ts;
                            t_recall <= now;
                            recalls <= recalls + 1;
                        when others => assert owner = '0' report "bad write" severity failure;
                    end case;
                end if;
                a := a - 1;
            end loop;
        end if;
    end process;

    stim : process
        procedure xfer(w : std_logic; a : natural; d : std_logic_vector(31 downto 0)) is
        begin
            wait until rising_edge(clock);
            adr <= std_logic_vector(to_unsigned(a, 32)); dat <= d; we <= w; cyc <= '1';
            wait until rising_edge(clock);
            cyc <= '0'; we <= '0'; adr <= (others => 'X'); dat <= (others => 'X');
            wait until rising_edge(clock) and ack = '1';
        end procedure;
        procedure wr(a, d : natural) is
        begin xfer('1', a, std_logic_vector(to_unsigned(d, 32))); end procedure;
        procedure nios_spi is
            constant v : std_logic_vector(23 downto 0) := x"8010" & x"55";
        begin
            n_csn <= '0';
            for i in 23 downto 0 loop
                n_mosi <= v(i); wait for 12.5 ns; n_sclk <= '0'; wait for 12.5 ns; n_sclk <= '1';
            end loop;
            wait for 12.5 ns; n_csn <= '1';
        end procedure;
        procedure table(n : natural) is
            variable v : std_logic_vector(31 downto 0);
        begin
            for e in 0 to n-1 loop
                for w in 0 to 3 loop
                    v := prof(e, 4*w+3) & prof(e, 4*w+2) & prof(e, 4*w+1) & prof(e, 4*w);
                    xfer('1', 16#800# + 8*e + w, v);
                end loop;
                wr(16#800# + 8*e + 4, (e + 1) * 256 + 16 * e + 3);
            end loop;
        end procedure;
        variable st : natural;
        variable tag0 : std_logic_vector(3 downto 0);
        variable w0   : natural;
    begin
        wait for 200 ns; reset <= '0';
        xfer('0', 0, x"00000000");
        assert q = x"484F5031" report "bad ID" severity failure;
        xfer('0', 1, x"00000000");
        assert q = x"00030100" report "bad INFO" severity failure;

        -- ---- normal mode: two slots, next profile loaded after each hop
        table(NA);
        settle_s <= 300; winlen_s <= 1024;
        wr(3, NA-1); wr(4, DWELL); wr(5, 3000); wr(6, 0); wr(7, 8);
        wr(12, 300); wr(13, 1024);
        nios_spi;
        wait for 100 ns;
        assert nios_writes = 1 report "nios write lost" severity failure;

        -- run set while the Nios has the bus: wait for it
        tag0 := fft_tag;
        n_csn <= '0';
        wr(2, 1);
        wait for 500 ns;
        assert owner = '0' report "bus stolen" severity failure;
        assert unsigned(fft_tag) = unsigned(tag0) + 1 and fft_run = '1' report "run tag" severity failure;
        n_csn <= '1';
        wait until owner = '1' for 1 us;
        assert owner = '1' report "bus not claimed" severity failure;

        wait until recalls = 8 for 1 ms;   -- watchdog: 410 us
        assert recalls = 8 report "no hops: " & integer'image(recalls) & " ts " & integer'image(to_integer(ts)) severity failure;
        nios_spi;                        -- blocked, must not disturb anything
        wait for 35 us;
        xfer('0', 2, x"00000000");
        assert q(3 downto 0) = "0111" and q(7 downto 4) = fft_tag report "CTRL (normal)" severity failure;
        xfer('0', 9, x"00000000");  assert unsigned(q) = 0 report "missed hops" severity failure;
        xfer('0', 10, x"00000000"); assert unsigned(q) = 0 report "unlocked" severity failure;
        xfer('0', 8, x"00000000");  assert unsigned(q) = 8 report "hop count" severity failure;
        xfer('0', 11, x"00000000");
        report "hop sequence: " & integer'image(to_integer(unsigned(q)) * 125 / 10) & " ns with 8 polls";
        for e in 0 to 7 loop            -- the entries hopped so far
            xfer('0', 16#400# + e, x"00000000");
            assert q(7 downto 0) = x"02" and unsigned(q(15 downto 8)) >= 2
                   and unsigned(q(15 downto 8)) <= 5 report "bad lock log" severity failure;
        end loop;
        assert windows >= 6 report "FFT windows not checked" severity failure;

        unlock_for <= 1 ms;              -- PLL never locks: must be reported
        wait until recalls = 10 for 1 ms;
        wait for 30 us;
        xfer('0', 10, x"00000000"); assert unsigned(q) = 2 report "unlock count" severity failure;
        wr(2, 0);
        wait until owner = '0' for 50 us;
        assert owner = '0' and sv = '0' report "no stop" severity failure;
        nios_spi; wait for 100 ns;
        assert nios_writes = 2 report "nios locked out" severity failure;
        unlock_for <= 3 us;

        -- ---- preload mode: LAST < 8, all profiles in slots 0..LAST
        table(NB);
        st := to_integer(ts) + 6000;      -- after the preload (~3 x 22 us)
        rbase <= recalls; n_ent <= NB; preload <= true;
        start_s <= st; dwell_s <= DWELLB; settle_s <= 100; winlen_s <= 256;
        w0 := windows;
        wr(3, NB-1); wr(4, DWELLB); wr(5, st); wr(7, 1); wr(12, 100); wr(13, 256);
        wr(2, 1);
        wait until recalls = rbase + 25 for 1 ms;   -- watchdog: 410 us
        assert recalls = rbase + 25 report "no preload hops" severity failure;
        xfer('0', 2, x"00000000");  assert q(3) = '1' report "preload not active" severity failure;
        xfer('0', 9, x"00000000");  assert unsigned(q) = 0 report "missed hops (preload)" severity failure;
        xfer('0', 11, x"00000000");
        report "hop sequence (preload): " & integer'image(to_integer(unsigned(q)) * 125 / 10) & " ns with 1 poll";
        assert unsigned(q) < 320 report "preload hop too slow" severity failure;   -- < 4 us
        assert windows - w0 >= 20 report "FFT windows not checked (preload)" severity failure;
        wr(2, 0);
        wait until owner = '0' for 50 us;
        assert owner = '0' report "no stop (preload)" severity failure;

        -- ---- dwell shorter than the hop sequence: must be reported as missed
        strict <= false;
        wait for 1 us;
        rbase <= recalls; n_ent <= NA; preload <= false;
        wr(3, NA-1); wr(4, 1000); wr(5, to_integer(ts) + 3000); wr(13, 0); wr(2, 1);
        wait for 150 us;
        xfer('0', 9, x"00000000"); assert unsigned(q) > 0 report "miss not counted" severity failure;
        wait for 350 us;
        assert owner = '1' report "watchdog too early" severity failure;
        wait for 110 us;
        assert owner = '0' report "watchdog did not stop" severity failure;
        report "PASS";
        done <= true;
        wait;
    end process;
end architecture;
