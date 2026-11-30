-- tb_chan_cdc.vhd : file-driven testbench for chan_rx_cdc (two clocks)
--   rx clock 245.76 MHz, core clock 124.8 MHz, data_v every VALID_DIV clocks
--   CFG file : line 1 "ctrl", line 2 eight list entries,
--              then one line per tap word "word_address lo hi" (16-bit signed)
--   STIM     : one line per input sample "i0 q0 i1 q1" (12-bit)
--   RESULT   : one line per output data_v "i0 q0 i1 q1"
--   REGS     : "drop sat out status" read back at the end
-- Registers are accessed with wishbone cycles shaped like the Nios bridge's
-- (one-clock cyc, wait for ack).
library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;
    use std.textio.all;

library work;
    use work.fifo_readwrite_p.all;

entity tb_chan_cdc is
    generic (
        CFG       : string   := "cfg.txt";
        STIM      : string   := "stim.txt";
        RESULT    : string   := "out.txt";
        REGS      : string   := "regs.txt";
        VALID_DIV : positive := 2;
        EIGHT     : natural  := 0
    );
end entity;

architecture sim of tb_chan_cdc is
    signal clock   : std_logic := '0';
    signal cclk    : std_logic := '0';
    signal reset   : std_logic := '1';
    signal creset  : std_logic := '1';
    signal done    : boolean := false;
    signal eight_s : std_logic := '0';
    signal ins, outs : sample_streams_t(0 to 1) := (others => ZERO_SAMPLE);

    signal wb_adr, wb_wdat, wb_rdat : std_logic_vector(31 downto 0) := (others => '0');
    signal wb_we, wb_cyc, wb_ack    : std_logic := '0';
    signal cfg_done  : boolean := false;
    signal stim_done : boolean := false;
begin
    clock <= not clock after 2.0345 ns when not done;   -- 245.76 MHz
    cclk  <= not cclk  after 4.0064 ns when not done;   -- 124.8 MHz
    eight_s <= '1' when EIGHT = 1 else '0';

    dut : entity work.chan_rx_cdc
        port map (
            clock => clock, reset => reset, enable => '1', eight_bit => eight_s,
            in_streams => ins, out_streams => outs,
            core_clock => cclk, core_locked => '1', core_reset => creset,
            wb_adr_i => wb_adr, wb_dat_i => wb_wdat, wb_dat_o => wb_rdat,
            wb_we_i => wb_we, wb_cyc_i => wb_cyc, wb_ack_o => wb_ack );

    wb_host : process
        file f     : text;
        file r     : text;
        variable l : line;
        variable a, lo, hi, ctrl : integer;
        variable rd : std_logic_vector(31 downto 0);
        procedure xfer(adr : natural; we : std_logic; dat : std_logic_vector(31 downto 0)) is
        begin
            wait until rising_edge(cclk);
            wb_adr <= std_logic_vector(to_unsigned(adr, 32));
            wb_wdat <= dat; wb_we <= we; wb_cyc <= '1';
            wait until rising_edge(cclk);
            wb_cyc <= '0';
            for k in 0 to 9 loop
                if wb_ack = '1' then
                    rd := wb_rdat;
                    return;
                end if;
                wait until rising_edge(cclk);
            end loop;
            report "wishbone: no ack" severity failure;
        end procedure;
    begin
        for i in 0 to 19 loop wait until rising_edge(cclk); end loop;
        creset <= '0';
        for i in 0 to 9 loop wait until rising_edge(cclk); end loop;
        xfer(0, '0', x"00000000");
        assert rd = x"50464231" report "bad ID" severity failure;
        xfer(1, '0', x"00000000");
        assert rd(3 downto 0) = x"A" report "bad INFO" severity failure;

        file_open(f, CFG, read_mode);
        readline(f, l); read(l, ctrl);
        readline(f, l);
        for i in 0 to 7 loop
            read(l, a);
            xfer(8 + i, '1', std_logic_vector(to_unsigned(a, 32)));
        end loop;
        while not endfile(f) loop
            readline(f, l); read(l, a); read(l, lo); read(l, hi);
            xfer(a, '1', std_logic_vector(to_signed(hi, 16)) & std_logic_vector(to_signed(lo, 16)));
        end loop;
        file_close(f);
        xfer(9, '0', x"00000000");                        -- list readback
        xfer(2, '1', std_logic_vector(to_unsigned(ctrl, 32)));
        xfer(2, '0', x"00000000");
        assert to_integer(unsigned(rd)) = ctrl report "CTRL readback" severity failure;
        cfg_done <= true;

        wait until stim_done;
        file_open(r, REGS, write_mode);
        for i in 4 to 6 loop
            xfer(i, '0', x"00000000");
            write(l, to_integer(unsigned(rd(30 downto 0)))); write(l, string'(" "));
        end loop;
        xfer(3, '0', x"00000000");
        write(l, to_integer(unsigned(rd(30 downto 0))));
        writeline(r, l);
        file_close(r);
        xfer(4, '1', x"00000000");                        -- clear DROP
        xfer(4, '0', x"00000000");
        assert unsigned(rd) = 0 report "DROP clear" severity failure;
        done <= true;
        wait;
    end process;

    drive : process
        file f     : text open read_mode is STIM;
        variable l : line;
        variable a, b, c, d : integer;
    begin
        for i in 0 to 9 loop wait until rising_edge(clock); end loop;
        reset <= '0';
        wait until cfg_done;
        for i in 0 to 199 loop wait until rising_edge(clock); end loop;
        while not endfile(f) loop
            readline(f, l);
            read(l, a); read(l, b); read(l, c); read(l, d);
            ins(0).data_i <= to_signed(a, 16); ins(0).data_q <= to_signed(b, 16);
            ins(1).data_i <= to_signed(c, 16); ins(1).data_q <= to_signed(d, 16);
            ins(0).data_v <= '1'; ins(1).data_v <= '1';
            wait until rising_edge(clock);
            ins(0).data_v <= '0'; ins(1).data_v <= '0';
            for k in 2 to VALID_DIV loop wait until rising_edge(clock); end loop;
        end loop;
        -- drain (largest frame: 1024 words, one every other clock)
        for i in 0 to 9999 loop wait until rising_edge(clock); end loop;
        stim_done <= true;
        wait;
    end process;

    capture : process(clock)
        file f     : text open write_mode is RESULT;
        variable l : line;
    begin
        if rising_edge(clock) then
            if outs(0).data_v = '1' then
                write(l, to_integer(outs(0).data_i)); write(l, string'(" "));
                write(l, to_integer(outs(0).data_q)); write(l, string'(" "));
                write(l, to_integer(outs(1).data_i)); write(l, string'(" "));
                write(l, to_integer(outs(1).data_q));
                writeline(f, l);
            end if;
        end if;
    end process;
end architecture;
