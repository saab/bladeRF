-- tb_scanfft.vhd : rx_hop gating fft_rx_cdc, as wired in the scanfft revision.
--   61.44 MSPS (sample every other 122.88 MHz rx_clock), 80 MHz sys_clock,
--   124.8 MHz FFT core clock. The input is a tone whose bin depends on the
--   hop entry; during each hop's first SETTLE samples it is still the previous
--   entry's tone (an LO that has not settled), which the gate must keep out.
--   Two runs; every output word is written to RESULT as "i q" (check_scanfft.py
--   checks frame alignment, entries from the sequence number, and the run tag).
library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;
    use ieee.math_real.all;
    use std.textio.all;

library work;
    use work.fifo_readwrite_p.all;

entity tb_scanfft is
    generic (
        RESULT : string   := "out_scanfft.txt";
        NE     : positive := 3;        -- hop entries (preload mode)
        DWELL  : positive := 400;
        SETTLE : natural  := 60;
        WINLEN : positive := 128;      -- 2 frames of 64
        CFG    : natural  := 14        -- N = 64 (code 6), window on
    );
end entity;

architecture sim of tb_scanfft is
    type int_arr is array(natural range <>) of integer;
    constant TONE : int_arr(0 to 7) := (5, -9, 17, -20, 3, 11, -2, 25);   -- bins of N = 64

    signal clock, rx_clock, cclk : std_logic := '0';
    signal reset : std_logic := '1';
    signal done  : boolean := false;
    signal ts    : unsigned(63 downto 0) := (others => '0');
    signal sample_v : std_logic := '0';
    signal di, dq : signed(15 downto 0) := (others => '0');
    signal adr, dat, q : std_logic_vector(31 downto 0) := (others => '0');
    signal we, cyc, ack : std_logic := '0';
    signal sclk, mosi, csn : std_logic;
    signal pass, run, hop_v, sv : std_logic;
    signal tag : std_logic_vector(3 downto 0);
    signal spdt : std_logic_vector(3 downto 0);
    signal ins, outs : sample_streams_t(0 to 1) := (others => ZERO_SAMPLE);
    signal start_s : natural := 0;
begin
    clock    <= not clock    after 6.25 ns   when not done;   -- 80 MHz
    rx_clock <= not rx_clock after 4.069 ns  when not done;   -- 122.88 MHz
    cclk     <= not cclk     after 4.0064 ns when not done;   -- 124.8 MHz

    -- samples and timestamp, one every other rx_clock
    src : process(rx_clock)
        variable t : boolean := false;
        variable rel, h, pos, e : integer;
        variable ph : real := 0.0;
    begin
        if rising_edge(rx_clock) then
            sample_v <= '0';
            if t then
                ts <= ts + 1;
                rel := to_integer(ts) - start_s;
                e := 7;
                if start_s > 0 and rel >= 0 then
                    h := rel / DWELL;
                    pos := rel mod DWELL;
                    if pos < SETTLE and h > 0 then h := h - 1; end if;   -- not settled yet
                    e := h mod NE;
                end if;
                ph := ph + 2.0 * MATH_PI * real(TONE(e)) / 64.0;
                if ph > MATH_PI then ph := ph - 2.0 * MATH_PI; end if;
                if ph < -MATH_PI then ph := ph + 2.0 * MATH_PI; end if;
                di <= to_signed(integer(round(1500.0 * cos(ph))), 16);
                dq <= to_signed(integer(round(1500.0 * sin(ph))), 16);
                sample_v <= '1';
            end if;
            t := not t;
        end if;
    end process;

    hop : entity work.rx_hop
        port map (
            clock => clock, reset => reset,
            wb_adr_i => adr, wb_dat_i => dat, wb_dat_o => q, wb_we_i => we,
            wb_cyc_i => cyc, wb_ack_o => ack,
            rx_clock => rx_clock, rx_timestamp => ts,
            sample_v => sample_v, fft_pass => pass, fft_run => run, fft_tag => tag,
            nios_sclk => '1', nios_mosi => '0', nios_csn => '1',
            spi_sclk => sclk, spi_mosi => mosi, spi_csn => csn, spi_miso => '0',
            owner => open, spdt_valid => sv, spdt => spdt);

    -- as rx-scanfft.vhd: both slots carry the samples, data_v gated
    gen_in : for ch in 0 to 1 generate
        ins(ch).data_i <= di;
        ins(ch).data_q <= dq;
        ins(ch).data_v <= sample_v and pass;
    end generate;

    dut : entity work.fft_rx_cdc
        generic map ( NUM_STREAMS => 2, LOG2N_MAX => 12, BPF_HALF => 0 )
        port map (
            clock => rx_clock, reset => reset, enable => run,
            cfg => std_logic_vector(to_unsigned(CFG, 6)),
            hdr_tag => tag,
            in_streams => ins, out_streams => outs,
            core_clock => cclk, core_locked => '1' );

    dump : process(rx_clock)
        file f : text open write_mode is RESULT;
        variable l : line;
    begin
        if rising_edge(rx_clock) and outs(0).data_v = '1' then
            write(l, to_integer(outs(0).data_i)); write(l, string'(" "));
            write(l, to_integer(outs(0).data_q));
            writeline(f, l);
        end if;
    end process;

    stim : process
        procedure xfer(w : std_logic; a : natural; d : std_logic_vector(31 downto 0)) is
        begin
            wait until rising_edge(clock);
            adr <= std_logic_vector(to_unsigned(a, 32)); dat <= d; we <= w; cyc <= '1';
            wait until rising_edge(clock);
            cyc <= '0'; we <= '0';
            wait until rising_edge(clock) and ack = '1';
        end procedure;
        procedure wr(a, d : natural) is
        begin xfer('1', a, std_logic_vector(to_unsigned(d, 32))); end procedure;
        procedure one_run(hops : natural) is
            variable st : natural;
        begin
            st := to_integer(ts) + 8000;         -- after the preload (NE x 22 us)
            start_s <= st;
            wr(5, st); wr(6, 0); wr(2, 1);
            wait until to_integer(ts) >= st + hops * DWELL;
            wr(2, 0);
            wait for 20 us;
        end procedure;
    begin
        wait for 200 ns; reset <= '0';
        wait for 100 ns;
        for e in 0 to NE-1 loop
            for w in 0 to 3 loop
                wr(16#800# + 8*e + w, 16#01010101# * (e + 1));
            end loop;
            wr(16#800# + 8*e + 4, 16#103#);
        end loop;
        wr(3, NE-1); wr(4, DWELL); wr(7, 1); wr(12, SETTLE); wr(13, WINLEN);
        one_run(30);
        one_run(20);
        report "done";
        done <= true;
        wait;
    end process;
end architecture;
