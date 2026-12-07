-- fft_delay.vhd
-- Clock-enabled delay line of DEPTH samples, WIDTH bits.
--   DEPTH >= RAM_MIN : simple dual-port RAM (M10K). Write at p, read at p+2,
--                      so read and write never collide; the registered read
--                      plus an output register give exactly DEPTH enables of
--                      delay, with a registered RAM output for timing.
--   DEPTH <  RAM_MIN : register shift chain.
-- Behaviour (both forms): dout after enable k equals din presented at
-- enable k-DEPTH+1 ... i.e. identical to a DEPTH-long shift register whose
-- last register is dout.

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;

library work;
    use work.fft_pkg.all;

entity fft_delay is
    generic (
        DEPTH   : positive := 16;
        WIDTH   : positive := 32;
        RAM_MIN : positive := 32
    );
    port (
        clock : in  std_logic;
        ce    : in  std_logic;
        din   : in  std_logic_vector(WIDTH-1 downto 0);
        dout  : out std_logic_vector(WIDTH-1 downto 0)
    );
end entity;

architecture arch of fft_delay is
begin

    gen_ram : if DEPTH >= RAM_MIN generate
        constant AW : natural := clog2(DEPTH);
        type mem_t is array(0 to DEPTH-1) of std_logic_vector(WIDTH-1 downto 0);
        signal mem  : mem_t := (others => (others => '0'));
        signal wptr : unsigned(AW-1 downto 0) := (others => '0');
        signal q    : std_logic_vector(WIDTH-1 downto 0) := (others => '0');
        signal q_r  : std_logic_vector(WIDTH-1 downto 0) := (others => '0');
        attribute ramstyle : string;
        attribute ramstyle of mem : signal is "M10K, no_rw_check";
    begin
        assert 2**AW = DEPTH report "fft_delay: RAM depth must be a power of two" severity failure;

        process(clock)
        begin
            if rising_edge(clock) then
                if ce = '1' then
                    -- read 2 ahead of the write pointer, then two
                    -- registers (M10K output register + q_r): DEPTH enables
                    -- of delay in total, with a registered RAM output
                    mem(to_integer(wptr)) <= din;
                    q    <= mem(to_integer(wptr + 2));
                    q_r  <= q;
                    wptr <= wptr + 1;
                end if;
            end if;
        end process;
        dout <= q_r;
    end generate;

    gen_srl : if DEPTH < RAM_MIN generate
        type sr_t is array(0 to DEPTH-1) of std_logic_vector(WIDTH-1 downto 0);
        signal sr : sr_t := (others => (others => '0'));
    begin
        process(clock)
        begin
            if rising_edge(clock) then
                if ce = '1' then
                    sr(0) <= din;
                    for i in 1 to DEPTH-1 loop
                        sr(i) <= sr(i-1);
                    end loop;
                end if;
            end if;
        end process;
        dout <= sr(DEPTH-1);
    end generate;

end architecture;
