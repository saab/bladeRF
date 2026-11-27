-- tb_fft_rx.vhd : file-driven testbench for fft_rx
--   stimulus: one line per sample "i0 q0 i1 q1" (12-bit integers)
--   output  : one line per output data_v "i0 q0 i1 q1"
library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;
    use std.textio.all;

library work;
    use work.fifo_readwrite_p.all;

entity tb_fft_rx is
    generic (
        LOG2N_MAX : positive := 12;
        CFG       : natural  := 8;          -- cfg(5:0)
        STIM      : string   := "stim.txt";
        RESULT    : string   := "out.txt";
        VALID_DIV : positive := 2;          -- data_v every VALID_DIV clocks
        EIGHT     : natural  := 0;          -- 8-bit output format
        WB        : natural  := 0;          -- slot pair = one wideband channel
        BPF_HALF  : natural  := 31;
        BPF       : natural  := 0;          -- 1 = band-pass enabled
        COEFS     : string   := "coefs.txt" -- BPF_HALF+1 lines "gr gi" (Q15)
    );
end entity;

architecture sim of tb_fft_rx is
    signal clock : std_logic := '0';
    signal reset : std_logic := '1';
    signal done  : boolean := false;
    signal eight_s : std_logic := '0';
    signal wb_s    : std_logic := '0';
    signal ins, outs : sample_streams_t(0 to 1) := (others => ZERO_SAMPLE);
    signal bpf_en_s  : std_logic := '0';

    impure function read_coefs return std_logic_vector is
        file f     : text;
        variable l : line;
        variable a, b : integer;
        variable rv : std_logic_vector(32*(BPF_HALF+1)-1 downto 0) := (others => '0');
    begin
        if BPF = 0 then
            return rv;
        end if;
        file_open(f, COEFS, read_mode);
        for m in 0 to BPF_HALF loop
            readline(f, l); read(l, a); read(l, b);
            rv(32*m + 15 downto 32*m)      := std_logic_vector(to_signed(a, 16));
            rv(32*m + 31 downto 32*m + 16) := std_logic_vector(to_signed(b, 16));
        end loop;
        file_close(f);
        return rv;
    end function;
    constant COEF_V : std_logic_vector(32*(BPF_HALF+1)-1 downto 0) := read_coefs;
begin
    clock <= not clock after 4 ns when not done;
    eight_s <= '1' when EIGHT = 1 else '0';
    wb_s    <= '1' when WB = 1 else '0';
    bpf_en_s <= '1' when BPF = 1 else '0';

    dut : entity work.fft_rx
        generic map ( NUM_STREAMS => 2, LOG2N_MAX => LOG2N_MAX, BPF_HALF => BPF_HALF )
        port map (
            clock => clock, reset => reset, enable => '1',
            cfg => std_logic_vector(to_unsigned(CFG, 6)),
            eight_bit => eight_s, wb_pair => wb_s,
            bpf_en => bpf_en_s, bpf_coef => COEF_V, bpf_commit => '0',
            in_streams => ins, out_streams => outs );

    drive : process
        file f     : text open read_mode is STIM;
        variable l : line;
        variable a, b, c, d : integer;
        variable div : natural := 0;
    begin
        for i in 0 to 9 loop wait until rising_edge(clock); end loop;
        reset <= '0';
        for i in 0 to 19 loop wait until rising_edge(clock); end loop;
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
        for i in 0 to 20 loop wait until rising_edge(clock); end loop;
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
