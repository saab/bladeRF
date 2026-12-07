-- tb_fft_cdc.vhd : file-driven testbench for fft_rx_cdc (two clocks)
--   rx clock 245.76 MHz (OVERSAMPLE interface rate), core clock 124.8 MHz
--   stimulus: one line per sample "i0 q0 i1 q1" (12-bit integers)
--   output  : one line per output data_v "i0 q0 i1 q1"
--   BPF = 1   : the band-pass taps (COEFS) are loaded through fft_bpf_regs
--               with wishbone cycles shaped like the Nios bridge's (one-clock
--               cyc, wait for ack), then committed and enabled
library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;
    use std.textio.all;

library work;
    use work.fifo_readwrite_p.all;

entity tb_fft_cdc is
    generic (
        LOG2N_MAX : positive := 12;
        CFG       : natural  := 8;          -- cfg(5:0)
        STIM      : string   := "stim.txt";
        RESULT    : string   := "out.txt";
        VALID_DIV : positive := 2;          -- data_v every VALID_DIV clocks
        EIGHT     : natural  := 0;          -- 8-bit output format
        WB        : natural  := 0;          -- slot pair = one wideband channel
        BPF_HALF  : natural  := 31;
        BPF       : natural  := 0;
        COEFS     : string   := "coefs.txt"
    );
end entity;

architecture sim of tb_fft_cdc is
    signal clock : std_logic := '0';
    signal cclk  : std_logic := '0';
    signal reset : std_logic := '1';
    signal done  : boolean := false;
    signal eight_s : std_logic := '0';
    signal wb_s    : std_logic := '0';
    signal ins, outs : sample_streams_t(0 to 1) := (others => ZERO_SAMPLE);

    signal wb_adr, wb_wdat, wb_rdat : std_logic_vector(31 downto 0) := (others => '0');
    signal wb_we, wb_cyc, wb_ack    : std_logic := '0';
    signal bpf_en     : std_logic;
    signal bpf_coef   : std_logic_vector(32*(BPF_HALF+1)-1 downto 0);
    signal bpf_commit : std_logic;
    signal cfg_done   : boolean := false;
begin
    clock <= not clock after 2.0345 ns when not done;   -- 245.76 MHz
    cclk  <= not cclk  after 4.0064 ns when not done;   -- 124.8 MHz
    eight_s <= '1' when EIGHT = 1 else '0';
    wb_s    <= '1' when WB = 1 else '0';

    dut : entity work.fft_rx_cdc
        generic map ( NUM_STREAMS => 2, LOG2N_MAX => LOG2N_MAX )
        port map (
            clock => clock, reset => reset, enable => '1',
            cfg => std_logic_vector(to_unsigned(CFG, 6)),
            eight_bit => eight_s, wb_pair => wb_s,
            in_streams => ins, out_streams => outs,
            core_clock => cclk, core_locked => '1',
            bpf_en => bpf_en, bpf_coef => bpf_coef, bpf_commit => bpf_commit );

    U_regs : entity work.fft_bpf_regs
        generic map ( HALF => BPF_HALF )
        port map (
            clock => cclk, reset => '0',
            wb_adr_i => wb_adr, wb_dat_i => wb_wdat, wb_dat_o => wb_rdat,
            wb_we_i => wb_we, wb_cyc_i => wb_cyc, wb_ack_o => wb_ack,
            bpf_en => bpf_en, bpf_coef => bpf_coef, bpf_commit => bpf_commit );

    -- host side: wishbone word address = byte address / 4
    wb_host : process
        file f     : text;
        variable l : line;
        variable a, b : integer;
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
        xfer(0, '0', x"00000000");
        assert rd = x"42504631" report "bad ID" severity failure;
        xfer(1, '0', x"00000000");
        assert to_integer(unsigned(rd(7 downto 0))) = BPF_HALF report "bad INFO" severity failure;
        if BPF = 1 then
            file_open(f, COEFS, read_mode);
            for m in 0 to BPF_HALF loop
                readline(f, l); read(l, a); read(l, b);
                xfer(16#100# + m, '1', std_logic_vector(to_signed(b, 16)) & std_logic_vector(to_signed(a, 16)));
            end loop;
            file_close(f);
            xfer(16#100# + 5, '0', x"00000000");          -- shadow readback
            xfer(3, '1', x"00000001");                    -- commit
            xfer(3, '0', x"00000000");
            assert unsigned(rd) = 1 report "commit count" severity failure;
            xfer(2, '1', x"00000001");                    -- enable
        end if;
        cfg_done <= true;
        wait;
    end process;

    drive : process
        file f     : text open read_mode is STIM;
        variable l : line;
        variable a, b, c, d : integer;
        variable div : natural := 0;
    begin
        for i in 0 to 9 loop wait until rising_edge(clock); end loop;
        reset <= '0';
        -- core_clock reset (synchronizer + fft_rx restart) must finish first
        for i in 0 to 199 loop wait until rising_edge(clock); end loop;
        wait until cfg_done;
        for i in 0 to 99 loop wait until rising_edge(clock); end loop;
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
        for i in 0 to 999 loop wait until rising_edge(clock); end loop;
        done <= true;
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
