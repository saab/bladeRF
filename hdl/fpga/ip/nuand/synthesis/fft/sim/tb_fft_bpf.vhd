-- tb_fft_bpf.vhd : bit-exact check of fft_bpf (driven by run_bpf.py)
--   stimulus: one line per sample "i0 q0 i1 q1 gap" (gap = idle clocks after)
--   output  : one line per ce "i0 q0 i1 q1" (dout after that ce)
library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;
    use std.textio.all;

library work;
    use work.fft_pkg.all;

entity tb_fft_bpf is
    generic (
        HALF   : positive := 31;
        STIM   : string   := "stim_bpf.txt";
        COEFS  : string   := "coefs_bpf.txt";
        RESULT : string   := "out_bpf.txt"
    );
end entity;

architecture sim of tb_fft_bpf is
    signal clock : std_logic := '0';
    signal done  : boolean := false;
    signal ce, ce_d : std_logic := '0';
    signal din   : std_logic_vector(2*2*IN_W-1 downto 0) := (others => '0');
    signal dout  : std_logic_vector(2*2*IN_W-1 downto 0);
    signal coef  : std_logic_vector(32*(HALF+1)-1 downto 0) := (others => '0');
begin
    clock <= not clock after 4 ns when not done;

    dut : entity work.fft_bpf
        generic map ( NCH => 2, HALF => HALF )
        port map ( clock => clock, ce => ce, coef => coef, din => din, dout => dout );

    drive : process
        file f, fc : text;
        variable l : line;
        variable a, b, c, d, g : integer;
    begin
        file_open(fc, COEFS, read_mode);
        for m in 0 to HALF loop
            readline(fc, l); read(l, a); read(l, b);
            coef(32*m + 15 downto 32*m)      <= std_logic_vector(to_signed(a, 16));
            coef(32*m + 31 downto 32*m + 16) <= std_logic_vector(to_signed(b, 16));
        end loop;
        file_open(f, STIM, read_mode);
        for i in 0 to 4 loop wait until rising_edge(clock); end loop;
        while not endfile(f) loop
            readline(f, l);
            read(l, a); read(l, b); read(l, c); read(l, d); read(l, g);
            din <= std_logic_vector(to_signed(d, IN_W)) & std_logic_vector(to_signed(c, IN_W))
                 & std_logic_vector(to_signed(b, IN_W)) & std_logic_vector(to_signed(a, IN_W));
            ce  <= '1';
            wait until rising_edge(clock);
            ce  <= '0';
            din <= (others => 'X');          -- din must only matter under ce
            for k in 1 to g loop wait until rising_edge(clock); end loop;
        end loop;
        wait until rising_edge(clock);
        done <= true;
        wait;
    end process;

    capture : process(clock)
        file f     : text open write_mode is RESULT;
        variable l : line;
    begin
        if rising_edge(clock) then
            ce_d <= ce;
            if ce_d = '1' then
                for k in 0 to 3 loop
                    write(l, to_integer(signed(dout(k*IN_W + IN_W - 1 downto k*IN_W))));
                    if k < 3 then write(l, string'(" ")); end if;
                end loop;
                writeline(f, l);
            end if;
        end if;
    end process;
end architecture;
