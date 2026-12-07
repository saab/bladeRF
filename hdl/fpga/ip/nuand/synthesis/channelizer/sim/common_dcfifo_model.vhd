-- Behavioural common_dcfifo for GHDL (show-ahead, same widths), with
-- wrusedw (write-side fill level, lagging the read pointer by two clocks,
-- like the real dcfifo). Port widths as in ip/altera/common_dcfifo for
-- ADD_USEDW_MSB_BIT = "OFF": log2(LPM_NUMWORDS) bits.
library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;
    use ieee.math_real.all;

entity common_dcfifo is
    generic (
        ADD_RAM_OUTPUT_REGISTER : string  := "OFF";
        ADD_USEDW_MSB_BIT       : string  := "OFF";
        CLOCKS_ARE_SYNCHRONIZED : string  := "FALSE";
        DELAY_RDUSEDW           : natural := 1;
        DELAY_WRUSEDW           : natural := 1;
        INTENDED_DEVICE_FAMILY  : string  := "UNUSED";
        LPM_NUMWORDS            : natural := 4096;
        LPM_SHOWAHEAD           : string  := "ON";
        LPM_WIDTH               : natural := 32;
        LPM_WIDTH_R             : natural := 32;
        OVERFLOW_CHECKING       : string  := "ON";
        RDSYNC_DELAYPIPE        : natural := 5;
        READ_ACLR_SYNCH         : string  := "ON";
        UNDERFLOW_CHECKING      : string  := "ON";
        USE_EAB                 : string  := "ON";
        WRITE_ACLR_SYNCH        : string  := "ON";
        WRSYNC_DELAYPIPE        : natural := 5
    );
    port (
        aclr    : in  std_logic := '0';
        data    : in  std_logic_vector(LPM_WIDTH-1 downto 0);
        rdclk   : in  std_logic;
        rdreq   : in  std_logic;
        wrclk   : in  std_logic;
        wrreq   : in  std_logic;
        q       : out std_logic_vector(LPM_WIDTH_R-1 downto 0);
        rdempty : out std_logic;
        rdfull  : out std_logic;
        rdusedw : out std_logic_vector(integer(ceil(log2(real(LPM_NUMWORDS))))-1 downto 0);
        wrempty : out std_logic;
        wrfull  : out std_logic;
        wrusedw : out std_logic_vector(integer(ceil(log2(real(LPM_NUMWORDS))))-1 downto 0)
    );
end entity;

architecture model of common_dcfifo is
    constant UW : natural := integer(ceil(log2(real(LPM_NUMWORDS))));
    type mem_t is array(0 to LPM_NUMWORDS-1) of std_logic_vector(LPM_WIDTH-1 downto 0);
    signal mem : mem_t := (others => (others => '0'));
    signal wcnt, rcnt           : natural := 0;
    signal wcnt_r1, wcnt_r2     : natural := 0;
    signal rcnt_w1, rcnt_w2     : natural := 0;
    signal empty_s, full_s      : std_logic;
    signal overflow             : boolean := false;
begin
    assert LPM_WIDTH = LPM_WIDTH_R report "model: same width only" severity failure;

    process(wrclk, aclr)
    begin
        if aclr = '1' then
            wcnt <= 0; rcnt_w1 <= 0; rcnt_w2 <= 0;
        elsif rising_edge(wrclk) then
            rcnt_w1 <= rcnt; rcnt_w2 <= rcnt_w1;
            if wrreq = '1' and full_s = '0' then
                mem(wcnt mod LPM_NUMWORDS) <= data;
                wcnt <= wcnt + 1;
            elsif wrreq = '1' then
                overflow <= true;
            end if;
        end if;
    end process;

    process(rdclk, aclr)
    begin
        if aclr = '1' then
            rcnt <= 0; wcnt_r1 <= 0; wcnt_r2 <= 0;
        elsif rising_edge(rdclk) then
            wcnt_r1 <= wcnt; wcnt_r2 <= wcnt_r1;
            if rdreq = '1' and empty_s = '0' then
                rcnt <= rcnt + 1;
            end if;
        end if;
    end process;

    empty_s <= '1' when wcnt_r2 = rcnt else '0';
    full_s  <= '1' when wcnt - rcnt_w2 >= LPM_NUMWORDS - 1 else '0';
    q       <= mem(rcnt mod LPM_NUMWORDS);
    rdempty <= empty_s;
    wrfull  <= full_s;
    rdfull  <= '0'; wrempty <= '0';
    rdusedw <= (others => '0');
    wrusedw <= std_logic_vector(to_unsigned((wcnt - rcnt_w2) mod 2**UW, UW));
end architecture;
