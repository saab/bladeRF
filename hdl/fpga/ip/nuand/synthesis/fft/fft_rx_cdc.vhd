-- fft_rx_cdc.vhd
-- Runs fft_rx in its own clock domain (core_clock) between two dual-clock
-- FIFOs, so the FFT does not depend on the RX sample clock frequency.
--
-- Why: with the OVERSAMPLE feature (122.88 MSPS) the AD9361 data interface is
-- overclocked and rx_clock runs at 245.76 MHz, twice what the RX constraints
-- describe; slot 0 then carries one sample every other rx_clock. The FFT core
-- closes timing at ~125 MHz single-cycle, so it is fed through a FIFO into a
-- 124.8 MHz core clock (>= the 122.88 MSPS peak input rate) and its output is
-- returned through a second FIFO.
--
-- rx_clock side (kept shallow, like the stock RX path):
--   in : every slot-0 data_v writes all slots' 12-bit I/Q into the input FIFO
--   out: the output FIFO is read at most every other rx_clock, which is the
--        stream shape fifo_writer already handles at 245.76 MHz; the output
--        rate equals the input rate (<= rx_clock / 2), so it never backs up.
-- core_clock side:
--   lockstep : one FIFO word per clock (all channels in parallel)
--   wb_pair  : one FIFO word every other clock (fft_rx serializes the pair);
--              needs 2x the slot rate in core_clock, so it is only usable up
--              to 61.44 MSPS per slot (i.e. not with OVERSAMPLE).
-- Configuration and reset are synchronized per bit into core_clock; any
-- change already restarts the FFT core (see fft_rx).

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;

library work;
    use work.fifo_readwrite_p.all;
    use work.fft_pkg.all;

entity fft_rx_cdc is
    generic (
        NUM_STREAMS : positive := 2;
        LOG2N_MAX   : positive := 12;
        FIFO_DEPTH  : positive := 256;
        BPF_HALF    : natural  := 31        -- band-pass taps = 2*BPF_HALF+1, 0 = none
    );
    port (
        -- RX sample clock domain
        clock       : in  std_logic;
        reset       : in  std_logic;
        enable      : in  std_logic;                 -- '1' when RX mux = FFT
        cfg         : in  std_logic_vector(5 downto 0);
        eight_bit   : in  std_logic := '0';
        wb_pair     : in  std_logic := '0';
        -- header word1.I[15:12]; may only change while enable = '0' (it is
        -- synchronized per bit, and the core restarts on enable)
        hdr_tag     : in  std_logic_vector(3 downto 0) := HDR_NIBBLE;
        in_streams  : in  sample_streams_t(0 to NUM_STREAMS-1);
        out_streams : out sample_streams_t(0 to NUM_STREAMS-1) := (others => ZERO_SAMPLE);

        -- FFT core clock domain
        core_clock  : in  std_logic;
        core_locked : in  std_logic;                 -- core_clock PLL locked

        -- band-pass configuration, already in the core_clock domain
        -- (fft_bpf_regs runs on core_clock)
        bpf_en      : in  std_logic := '0';
        bpf_coef    : in  std_logic_vector(32*(BPF_HALF+1)-1 downto 0) := (others => '0');
        bpf_commit  : in  std_logic := '0'
    );
end entity;

architecture arch of fft_rx_cdc is

    constant NCH  : positive := NUM_STREAMS;
    constant IW   : positive := NCH*2*IN_W;          -- input FIFO word
    constant OW   : positive := NCH*32;              -- output FIFO word

    -- rx_clock domain
    signal ins_r      : sample_streams_t(0 to NCH-1) := (others => ZERO_SAMPLE);
    signal fifo_aclr  : std_logic := '1';
    signal in_wdata   : std_logic_vector(IW-1 downto 0);
    signal in_wreq    : std_logic;
    signal in_wfull   : std_logic;
    signal out_rreq   : std_logic;
    signal out_rreq_d : std_logic := '0';
    signal out_rdata  : std_logic_vector(OW-1 downto 0);
    signal out_rempty : std_logic;

    -- core_clock domain
    signal rst_async  : std_logic;
    signal c_reset    : std_logic;
    signal c_enable   : std_logic;
    signal c_eight    : std_logic;
    signal c_wb       : std_logic;
    signal c_cfg      : std_logic_vector(5 downto 0);
    signal c_tag      : std_logic_vector(3 downto 0);
    signal in_rreq    : std_logic;
    signal in_rreq_d  : std_logic := '0';
    signal in_rdata   : std_logic_vector(IW-1 downto 0);
    signal in_rempty  : std_logic;
    signal core_in    : sample_streams_t(0 to NCH-1) := (others => ZERO_SAMPLE);
    signal core_out   : sample_streams_t(0 to NCH-1);
    signal out_wdata  : std_logic_vector(OW-1 downto 0);
    signal out_wreq   : std_logic;
    signal out_wfull  : std_logic;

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

    gen_win : for ch in 0 to NCH-1 generate
        in_wdata(ch*2*IN_W + IN_W - 1 downto ch*2*IN_W)        <= std_logic_vector(ins_r(ch).data_i(IN_W-1 downto 0));
        in_wdata(ch*2*IN_W + 2*IN_W - 1 downto ch*2*IN_W + IN_W) <= std_logic_vector(ins_r(ch).data_q(IN_W-1 downto 0));
    end generate;

    -- Straight from a register: the dcfifo already ignores writes while full
    -- (OVERFLOW_CHECKING) or cleared, and any logic here sits in front of its
    -- write pointer at 245.76 MHz.
    in_wreq <= ins_r(0).data_v;

    U_in_fifo : entity work.common_dcfifo
        generic map (
            LPM_NUMWORDS  => FIFO_DEPTH,
            LPM_WIDTH     => IW,
            LPM_WIDTH_R   => IW,
            LPM_SHOWAHEAD => "ON"
        )
        port map (
            aclr    => fifo_aclr,
            data    => in_wdata,
            wrclk   => clock,
            wrreq   => in_wreq,
            wrfull  => in_wfull,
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

    U_sync_wb : entity work.synchronizer
        generic map ( RESET_LEVEL => '0' )
        port map ( reset => '0', clock => core_clock, async => wb_pair, sync => c_wb );

    gen_sync_cfg : for i in cfg'range generate
        U_sync_cfg : entity work.synchronizer
            generic map ( RESET_LEVEL => '0' )
            port map ( reset => '0', clock => core_clock, async => cfg(i), sync => c_cfg(i) );
    end generate;

    gen_sync_tag : for i in hdr_tag'range generate
        U_sync_tag : entity work.synchronizer
            generic map ( RESET_LEVEL => '0' )
            port map ( reset => '0', clock => core_clock, async => hdr_tag(i), sync => c_tag(i) );
    end generate;

    -- Read the input FIFO: every clock in lockstep, every other clock in
    -- pair mode (fft_rx uses the following clock for the second slot).
    in_rreq <= (not in_rempty) and (not c_wb or not in_rreq_d);

    process(core_clock)
    begin
        if rising_edge(core_clock) then
            in_rreq_d <= in_rreq;
            for ch in 0 to NCH-1 loop
                core_in(ch).data_i <= resize(signed(in_rdata(ch*2*IN_W + IN_W - 1 downto ch*2*IN_W)), 16);
                core_in(ch).data_q <= resize(signed(in_rdata(ch*2*IN_W + 2*IN_W - 1 downto ch*2*IN_W + IN_W)), 16);
                core_in(ch).data_v <= in_rreq;
            end loop;
        end if;
    end process;

    U_fft_rx : entity work.fft_rx
        generic map (
            NUM_STREAMS => NCH,
            LOG2N_MAX   => LOG2N_MAX,
            BPF_HALF    => BPF_HALF
        )
        port map (
            clock       => core_clock,
            reset       => c_reset,
            enable      => c_enable,
            cfg         => c_cfg,
            eight_bit   => c_eight,
            wb_pair     => c_wb,
            hdr_tag     => c_tag,
            bpf_en      => bpf_en,
            bpf_coef    => bpf_coef,
            bpf_commit  => bpf_commit,
            in_streams  => core_in,
            out_streams => core_out
        );

    gen_wout : for ch in 0 to NCH-1 generate
        out_wdata(ch*32 + 15 downto ch*32)      <= std_logic_vector(core_out(ch).data_i);
        out_wdata(ch*32 + 31 downto ch*32 + 16) <= std_logic_vector(core_out(ch).data_q);
    end generate;

    -- all slots are written together (lockstep, and re-paired pair mode)
    out_wreq <= core_out(0).data_v and not out_wfull;

    U_out_fifo : entity work.common_dcfifo
        generic map (
            LPM_NUMWORDS  => FIFO_DEPTH,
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
            wrusedw => open,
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
            for ch in 0 to NCH-1 loop
                out_streams(ch).data_i <= signed(out_rdata(ch*32 + 15 downto ch*32));
                out_streams(ch).data_q <= signed(out_rdata(ch*32 + 31 downto ch*32 + 16));
                out_streams(ch).data_v <= out_rreq and not fifo_aclr;
            end loop;
        end if;
    end process;

end architecture;
