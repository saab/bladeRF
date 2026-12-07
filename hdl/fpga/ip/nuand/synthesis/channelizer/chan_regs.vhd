-- chan_regs.vhd
-- Wishbone slave for the channelizer (Nios wishbone_master bridge,
-- NIOS_PKT_32x32_TARGET_WB_MSTR), on the core clock. Map: DESIGN.md §4.
-- Word addresses on the bus (host byte address = 4 * word):
--
--   word    byte     access
--   0x000   0x000    R      ID = 0x50464231 ("PFB1")
--   0x001   0x004    R      INFO
--   0x002   0x008    RW     CTRL (a write restarts the core)
--   0x003   0x00C    R      STATUS: [15:0] frame counter, [16] running
--   0x004   0x010    R/Wc   DROP counter (any write clears)
--   0x005   0x014    R/Wc   SAT counter
--   0x006   0x018    R/Wc   OUT (frames sent) counter
--   0x008+i 0x020+4i RW     LIST[i] [9:0], i = 0..7
--   0x2000+w 0x8000+4w W    taps: w = 256*j + r'/2: [15:0] h[r'+jD], [31:16] h[r'+1+jD]
--
-- Every access is acknowledged (the bridge waits for ack on reads and
-- writes). The request is registered twice before decode (the first stage
-- packs into the bridge FIFO's RAM output register, see fft_bpf_regs).
-- A tap word is written to the fold's coefficient RAMs as two consecutive
-- 16-bit writes.

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;

library work;
    use work.chan_pkg.all;

entity chan_regs is
    port (
        clock     : in  std_logic;
        reset     : in  std_logic;

        wb_adr_i  : in  std_logic_vector(31 downto 0);
        wb_dat_i  : in  std_logic_vector(31 downto 0);
        wb_dat_o  : out std_logic_vector(31 downto 0);
        wb_we_i   : in  std_logic;
        wb_cyc_i  : in  std_logic;
        wb_ack_o  : out std_logic;

        cfg       : out chan_cfg_t;
        list      : out chan_list_t;
        restart   : out std_logic;

        cw_we     : out std_logic;
        cw_j      : out unsigned(3 downto 0);
        cw_adr    : out unsigned(CH_LOG2D_MAX-1 downto 0);
        cw_dat    : out signed(CH_HW-1 downto 0);

        running   : in  std_logic;
        st_drop   : in  std_logic;
        st_sent   : in  std_logic;
        st_sat    : in  unsigned(1 downto 0);
        st_frame  : in  unsigned(15 downto 0)
    );
end entity;

architecture arch of chan_regs is

    constant INFO : std_logic_vector(31 downto 0) :=
        x"00" & std_logic_vector(to_unsigned(CH_VERSION, 8)) &
        std_logic_vector(to_unsigned(CH_KMAX, 4)) & std_logic_vector(to_unsigned(CH_T, 4)) &
        std_logic_vector(to_unsigned(CH_LOG2M_MIN, 4)) & std_logic_vector(to_unsigned(CH_LOG2M_MAX, 4));

    signal req, req2   : std_logic := '0';
    signal adr, adr2   : unsigned(13 downto 0) := (others => '0');
    signal dat, dat2   : std_logic_vector(31 downto 0) := (others => '0');
    signal we, we2     : std_logic := '0';

    signal ctrl        : std_logic_vector(31 downto 0) := (others => '0');
    signal list_r      : chan_list_t := (others => (others => '0'));
    signal rst_p       : std_logic := '0';
    signal ack         : std_logic := '0';
    signal rdata       : std_logic_vector(31 downto 0) := (others => '0');

    signal cnt_drop, cnt_sat, cnt_out : unsigned(31 downto 0) := (others => '0');
    signal clr_drop, clr_sat, clr_out : std_logic := '0';
    signal frame_r     : unsigned(15 downto 0) := (others => '0');
    signal run_r       : std_logic := '0';

    -- tap writer: two 16-bit writes per tap word
    signal tw_pend     : std_logic := '0';
    signal tw_hi       : signed(CH_HW-1 downto 0) := (others => '0');
    signal c_we        : std_logic := '0';
    signal c_j         : unsigned(3 downto 0) := (others => '0');
    signal c_adr       : unsigned(CH_LOG2D_MAX-1 downto 0) := (others => '0');
    signal c_dat       : signed(CH_HW-1 downto 0) := (others => '0');

begin

    process(clock)
        variable a : natural;
    begin
        if rising_edge(clock) then
            -- request stages
            req  <= wb_cyc_i and not reset;
            adr  <= unsigned(wb_adr_i(13 downto 0));
            dat  <= wb_dat_i;
            we   <= wb_we_i;
            req2 <= req and not reset;
            adr2 <= adr;
            dat2 <= dat;
            we2  <= we;

            ack      <= '0';
            rst_p    <= '0';
            clr_drop <= '0';
            clr_sat  <= '0';
            clr_out  <= '0';
            c_we     <= '0';
            frame_r  <= st_frame;
            run_r    <= running;

            if tw_pend = '1' then
                tw_pend <= '0';
                c_we    <= '1';
                c_adr   <= c_adr + 1;
                c_dat   <= tw_hi;
            end if;

            if reset = '1' then
                ctrl    <= (others => '0');
                tw_pend <= '0';
            elsif req2 = '1' then
                ack <= '1';
                a := to_integer(adr2);
                if adr2(13) = '1' then
                    -- taps
                    if we2 = '1' then
                        c_we    <= '1';
                        c_j     <= adr2(11 downto 8);
                        c_adr   <= adr2(7 downto 0) & '0';
                        c_dat   <= signed(dat2(15 downto 0));
                        tw_hi   <= signed(dat2(31 downto 16));
                        tw_pend <= '1';
                    end if;
                    rdata <= (others => '0');
                elsif adr2(13 downto 4) = 0 then
                    if we2 = '1' then
                        case a is
                            when 2 => ctrl <= dat2; rst_p <= '1';
                            when 4 => clr_drop <= '1';
                            when 5 => clr_sat  <= '1';
                            when 6 => clr_out  <= '1';
                            when 8 to 15 => list_r(a - 8) <= unsigned(dat2(9 downto 0));
                            when others => null;
                        end case;
                    end if;
                    case a is
                        when 0  => rdata <= CH_ID;
                        when 1  => rdata <= INFO;
                        when 2  => rdata <= ctrl;
                        when 3  => rdata <= x"000" & "000" & run_r & std_logic_vector(frame_r);
                        when 4  => rdata <= std_logic_vector(cnt_drop);
                        when 5  => rdata <= std_logic_vector(cnt_sat);
                        when 6  => rdata <= std_logic_vector(cnt_out);
                        when 8 to 15 => rdata <= "000000" & x"0000" & std_logic_vector(list_r(a - 8));
                        when others => rdata <= (others => '0');
                    end case;
                else
                    rdata <= (others => '0');
                end if;
            end if;
        end if;
    end process;

    -- status counters
    process(clock)
    begin
        if rising_edge(clock) then
            if reset = '1' or clr_drop = '1' then
                cnt_drop <= (others => '0');
            elsif st_drop = '1' then
                cnt_drop <= cnt_drop + 1;
            end if;
            if reset = '1' or clr_sat = '1' then
                cnt_sat <= (others => '0');
            else
                cnt_sat <= cnt_sat + st_sat;
            end if;
            if reset = '1' or clr_out = '1' then
                cnt_out <= (others => '0');
            elsif st_sent = '1' then
                cnt_out <= cnt_out + 1;
            end if;
        end if;
    end process;

    wb_ack_o <= ack;
    wb_dat_o <= rdata;
    cfg      <= cfg_from_slv(ctrl);
    list     <= list_r;
    restart  <= rst_p;
    cw_we    <= c_we;
    cw_j     <= c_j;
    cw_adr   <= c_adr;
    cw_dat   <= c_dat;

end architecture;
