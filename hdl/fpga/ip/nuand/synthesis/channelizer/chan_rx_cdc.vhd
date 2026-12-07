-- chan_rx_cdc.vhd
-- Runs the channelizer core in its own clock domain (core_clock, 124.8 MHz)
-- between two dual-clock FIFOs, like fft_rx_cdc (see there for why: with
-- OVERSAMPLE rx_clock is 245.76 MHz, twice what the RX constraints cover).
--
-- rx_clock side (shallow):
--   in : every slot-0 data_v writes both slots' 12-bit I/Q into the input FIFO
--   out: the output FIFO is read at most every other rx_clock (<= one word
--        per input sample, the stream shape fifo_writer handles at 245.76 MHz);
--        a word drives both slots (slot 1 only matters with a 2-channel host)
-- core_clock side: chan_core and the Wishbone registers (chan_regs). The core
--   admits a frame only when the output FIFO (2048 words) has room for all of
--   it, so a slow drain drops whole frames, never words.

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;

library work;
    use work.fifo_readwrite_p.all;
    use work.fft_pkg.all;
    use work.chan_pkg.all;

entity chan_rx_cdc is
    generic (
        IN_DEPTH    : positive := 256;
        OUT_DEPTH   : positive := 2048;
        OUT_USED_W  : positive := 11
    );
    port (
        -- RX sample clock domain
        clock       : in  std_logic;
        reset       : in  std_logic;
        enable      : in  std_logic;                 -- '1' when RX mux = channelizer
        eight_bit   : in  std_logic := '0';
        in_streams  : in  sample_streams_t(0 to 1);
        out_streams : out sample_streams_t(0 to 1) := (others => ZERO_SAMPLE);

        -- core clock domain
        core_clock  : in  std_logic;
        core_locked : in  std_logic;
        core_reset  : in  std_logic;                 -- synchronized, for the registers

        wb_adr_i    : in  std_logic_vector(31 downto 0);
        wb_dat_i    : in  std_logic_vector(31 downto 0);
        wb_dat_o    : out std_logic_vector(31 downto 0);
        wb_we_i     : in  std_logic;
        wb_cyc_i    : in  std_logic;
        wb_ack_o    : out std_logic
    );
end entity;

architecture arch of chan_rx_cdc is

    constant IW : positive := 2*2*IN_W;
    constant OW : positive := 64;

    -- rx_clock domain
    signal ins_r      : sample_streams_t(0 to 1) := (others => ZERO_SAMPLE);
    signal fifo_aclr  : std_logic := '1';
    signal in_wdata   : std_logic_vector(IW-1 downto 0);
    signal out_rreq   : std_logic;
    signal out_rreq_d : std_logic := '0';
    signal out_rdata  : std_logic_vector(OW-1 downto 0);
    signal out_rempty : std_logic;

    -- core_clock domain
    signal rst_async  : std_logic;
    signal c_reset    : std_logic;
    signal c_enable   : std_logic;
    signal c_eight    : std_logic;
    signal in_rreq    : std_logic;
    signal in_rdata   : std_logic_vector(IW-1 downto 0);
    signal in_rempty  : std_logic;
    signal c_v        : std_logic := '0';
    signal c_i0, c_q0, c_i1, c_q1 : signed(IN_W-1 downto 0) := (others => '0');
    signal out_wdata  : std_logic_vector(OW-1 downto 0);
    signal out_wreq   : std_logic;
    signal out_wfull  : std_logic;
    signal out_wused  : std_logic_vector(OUT_USED_W-1 downto 0);

    signal cfg        : chan_cfg_t;
    signal list       : chan_list_t;
    signal restart    : std_logic;
    signal cw_we      : std_logic;
    signal cw_j       : unsigned(3 downto 0);
    signal cw_adr     : unsigned(CH_LOG2D_MAX-1 downto 0);
    signal cw_dat     : signed(CH_HW-1 downto 0);
    signal running    : std_logic;
    signal st_drop, st_sent : std_logic;
    signal st_sat     : unsigned(1 downto 0);
    signal st_frame   : unsigned(15 downto 0);

begin

    -- ==================================================================
    -- rx_clock domain: input capture
    -- ==================================================================
    process(clock)
    begin
        if rising_edge(clock) then
            ins_r     <= in_streams;
            fifo_aclr <= reset or not enable;
        end if;
    end process;

    gen_win : for ch in 0 to 1 generate
        in_wdata(ch*2*IN_W + IN_W - 1 downto ch*2*IN_W)          <= std_logic_vector(ins_r(ch).data_i(IN_W-1 downto 0));
        in_wdata(ch*2*IN_W + 2*IN_W - 1 downto ch*2*IN_W + IN_W) <= std_logic_vector(ins_r(ch).data_q(IN_W-1 downto 0));
    end generate;

    U_in_fifo : entity work.common_dcfifo
        generic map (
            LPM_NUMWORDS  => IN_DEPTH,
            LPM_WIDTH     => IW,
            LPM_WIDTH_R   => IW,
            LPM_SHOWAHEAD => "ON"
        )
        port map (
            aclr    => fifo_aclr,
            data    => in_wdata,
            wrclk   => clock,
            wrreq   => ins_r(0).data_v,
            wrfull  => open,
            wrempty => open,
            wrusedw => open,
            rdclk   => core_clock,
            rdreq   => in_rreq,
            q       => in_rdata,
            rdempty => in_rempty,
            rdfull  => open,
            rdusedw => open
        );

    -- ==================================================================
    -- core_clock domain
    -- ==================================================================
    rst_async <= reset or not core_locked;

    U_sync_reset : entity work.synchronizer
        generic map ( RESET_LEVEL => '1' )
        port map ( reset => '0', clock => core_clock, async => rst_async, sync => c_reset );

    U_sync_enable : entity work.synchronizer
        generic map ( RESET_LEVEL => '0' )
        port map ( reset => '0', clock => core_clock, async => enable, sync => c_enable );

    U_sync_eight : entity work.synchronizer
        generic map ( RESET_LEVEL => '0' )
        port map ( reset => '0', clock => core_clock, async => eight_bit, sync => c_eight );

    in_rreq <= not in_rempty;

    process(core_clock)
    begin
        if rising_edge(core_clock) then
            c_v  <= in_rreq;
            c_i0 <= signed(in_rdata(IN_W-1 downto 0));
            c_q0 <= signed(in_rdata(2*IN_W-1 downto IN_W));
            c_i1 <= signed(in_rdata(3*IN_W-1 downto 2*IN_W));
            c_q1 <= signed(in_rdata(4*IN_W-1 downto 3*IN_W));
        end if;
    end process;

    U_regs : entity work.chan_regs
        port map (
            clock    => core_clock,
            reset    => core_reset,
            wb_adr_i => wb_adr_i,
            wb_dat_i => wb_dat_i,
            wb_dat_o => wb_dat_o,
            wb_we_i  => wb_we_i,
            wb_cyc_i => wb_cyc_i,
            wb_ack_o => wb_ack_o,
            cfg      => cfg,
            list     => list,
            restart  => restart,
            cw_we    => cw_we,
            cw_j     => cw_j,
            cw_adr   => cw_adr,
            cw_dat   => cw_dat,
            running  => running,
            st_drop  => st_drop,
            st_sent  => st_sent,
            st_sat   => st_sat,
            st_frame => st_frame
        );

    U_core : entity work.chan_core
        generic map ( FIFO_DEPTH => OUT_DEPTH, USED_W => OUT_USED_W )
        port map (
            clock     => core_clock,
            reset     => c_reset,
            enable    => c_enable,
            cfg       => cfg,
            list      => list,
            restart   => restart,
            eight     => c_eight,
            in_v      => c_v,
            in0_i     => c_i0,
            in0_q     => c_q0,
            in1_i     => c_i1,
            in1_q     => c_q1,
            cw_we     => cw_we,
            cw_j      => cw_j,
            cw_adr    => cw_adr,
            cw_dat    => cw_dat,
            fifo_used => out_wused,
            fifo_full => out_wfull,
            out_we    => out_wreq,
            out_data  => out_wdata,
            running   => running,
            st_drop   => st_drop,
            st_sent   => st_sent,
            st_sat    => st_sat,
            st_frame  => st_frame
        );

    U_out_fifo : entity work.common_dcfifo
        generic map (
            LPM_NUMWORDS  => OUT_DEPTH,
            LPM_WIDTH     => OW,
            LPM_WIDTH_R   => OW,
            LPM_SHOWAHEAD => "ON"
        )
        port map (
            aclr    => fifo_aclr,
            data    => out_wdata,
            wrclk   => core_clock,
            wrreq   => out_wreq,
            wrfull  => out_wfull,
            wrempty => open,
            wrusedw => out_wused,
            rdclk   => clock,
            rdreq   => out_rreq,
            q       => out_rdata,
            rdempty => out_rempty,
            rdfull  => open,
            rdusedw => open
        );

    -- ==================================================================
    -- rx_clock domain: output, at most one word every other clock
    -- ==================================================================
    out_rreq <= (not out_rempty) and (not out_rreq_d);

    process(clock)
    begin
        if rising_edge(clock) then
            out_rreq_d <= out_rreq;
            for ch in 0 to 1 loop
                out_streams(ch).data_i <= signed(out_rdata(ch*32 + 15 downto ch*32));
                out_streams(ch).data_q <= signed(out_rdata(ch*32 + 31 downto ch*32 + 16));
                out_streams(ch).data_v <= out_rreq and not fifo_aclr;
            end loop;
        end if;
    end process;

end architecture;
