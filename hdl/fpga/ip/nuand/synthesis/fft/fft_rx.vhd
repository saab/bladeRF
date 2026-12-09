-- fft_rx.vhd
-- Streaming FFT for the bladeRF 2.0 micro RX path.
-- Drop-in between adc_streams and fifo_writer (sample_streams_t in and out).
--
-- cfg (from config_gpio[27:22]):
--   cfg(2 downto 0) : size code, log2N = LOG2N_MAX - code (clamped to >= 6)
--   cfg(3)          : 1 = Blackman-Harris window, 0 = rectangular
--   cfg(5 downto 4) : frame decimation, keep 1 of 4^code frames
--
-- eight_bit = '1' (SC8_Q7 formats, required by the 122.88 MSPS oversample
--   feature): 8-bit block-floating-point output in bits 11..4, 4-word header.
-- wb_pair = '1': stream slots 0 and 1 carry consecutive samples of ONE
--   channel (slot 0 first). The pair is serialized and the FFT runs on
--   one channel at one sample per clock; output is re-paired the same way.
--   With wb_pair = '0' all channels run in lockstep and the core advances
--   only on data_v of channel 0 (true for the AD9361 2R2T interface), so
--   one sample per clock per channel is also handled if rx_clock doubles.
-- Output: one 16-bit I/Q word per input sample; data_v is suppressed for
-- frames dropped by decimation and while the pipeline primes.
-- Band-pass (BPF_HALF > 0): fft_bpf sits between the input serializer and
--   the window, so in pair mode it filters the serialized wideband channel.
--   bpf_en = '0' bypasses it (fixed one-clock register stage either way).
--   bpf_en, bpf_coef and bpf_commit are in this clock domain; a change of
--   bpf_en or a commit restarts the core like a cfg change.

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;

library work;
    use work.fifo_readwrite_p.all;
    use work.fft_pkg.all;

entity fft_rx is
    generic (
        NUM_STREAMS : positive := 2;
        LOG2N_MAX   : positive := 12;
        BPF_HALF    : natural  := 31        -- band-pass taps = 2*BPF_HALF+1, 0 = none
    );
    port (
        clock       : in  std_logic;
        reset       : in  std_logic;
        enable      : in  std_logic;                 -- '1' when RX mux = FFT
        cfg         : in  std_logic_vector(5 downto 0);
        eight_bit   : in  std_logic := '0';          -- fifo_writer 8-bit mode
        wb_pair     : in  std_logic := '0';          -- slots 0/1 = one channel
        hdr_tag     : in  std_logic_vector(3 downto 0) := HDR_NIBBLE;  -- header word1.I[15:12]

        bpf_en      : in  std_logic := '0';
        bpf_coef    : in  std_logic_vector(32*(BPF_HALF+1)-1 downto 0) := (others => '0');
        bpf_commit  : in  std_logic := '0';

        in_streams  : in  sample_streams_t(0 to NUM_STREAMS-1);
        out_streams : out sample_streams_t(0 to NUM_STREAMS-1)
    );
end entity;

architecture arch of fft_rx is

    constant NCH : positive := NUM_STREAMS;
    constant WF  : positive := stage_in_w(LOG2N_MAX);   -- final datapath width

    type bus_arr_t is array(0 to LOG2N_MAX) of std_logic_vector(NCH*2*WF-1 downto 0);

    signal cfg_r       : std_logic_vector(5 downto 0) := (others => '0');
    signal rst_cnt     : unsigned(3 downto 0) := (others => '1');
    signal core_reset  : std_logic := '1';

    signal log2n       : unsigned(3 downto 0);
    signal win_en      : std_logic;
    signal decim       : unsigned(1 downto 0);

    signal ce          : std_logic := '0';
    signal in_bus      : std_logic_vector(NCH*2*IN_W-1 downto 0);
    signal in_bus_r    : std_logic_vector(NCH*2*IN_W-1 downto 0) := (others => '0');
    signal byp_r       : std_logic_vector(0 to LOG2N_MAX-1) := (others => '0');

    -- Per-block copies of ce and core_reset (0: input, 1..LOG2N_MAX: stage
    -- s+1, LOG2N_MAX+1: reorder). Identical values; they only split the
    -- fan-out so the enable / reset nets close timing at 125 MHz.
    constant NBLK      : positive := LOG2N_MAX + 2;
    signal ce_v        : std_logic_vector(0 to NBLK-1) := (others => '0');
    signal rst_v       : std_logic_vector(0 to NBLK-1) := (others => '1');
    attribute dont_merge : boolean;
    attribute dont_merge of ce_v  : signal is true;
    attribute dont_merge of rst_v : signal is true;

    -- reorder input register (stage output is routed across the device)
    signal ri_sync, ri_vld : std_logic := '0';
    signal ri_data     : std_logic_vector(NCH*2*WF-1 downto 0) := (others => '0');

    signal sync_s, vld_s : std_logic_vector(0 to LOG2N_MAX);
    signal bus_s       : bus_arr_t := (others => (others => '0'));

    signal ro_sync, ro_vld : std_logic;
    signal ro_data     : std_logic_vector(NCH*32-1 downto 0);
    signal ce_d        : std_logic := '0';

    -- wideband pair serializer / deserializer
    signal wb_r        : std_logic := '0';
    signal fmt8_r      : std_logic := '0';
    signal ser_pend    : std_logic := '0';
    signal ser_i, ser_q: signed(15 downto 0) := (others => '0');
    signal ce_raw      : std_logic;

    -- input register: the ADI core's data_v comes straight out of an M10K
    -- (dcfilter shift taps), so register the streams before any logic
    signal ins_r       : sample_streams_t(0 to NUM_STREAMS-1) := (others => ZERO_SAMPLE);

    -- band-pass stage
    signal ce_a        : std_logic := '0';            -- ce, one clock before ce_v
    signal bpf_en_r    : std_logic := '0';
    signal bpf_on      : std_logic := '0';
    signal byp_bus     : std_logic_vector(NCH*2*IN_W-1 downto 0) := (others => '0');
    signal bpf_bus     : std_logic_vector(NCH*2*IN_W-1 downto 0);
    signal core_bus    : std_logic_vector(NCH*2*IN_W-1 downto 0);
    signal des_have    : std_logic := '0';
    signal des_i, des_q: signed(15 downto 0) := (others => '0');

begin

    -- ------------------------------------------------------------------
    -- Configuration, and a short synchronous reset whenever it changes
    -- ------------------------------------------------------------------
    process(clock)
        variable code : natural;
    begin
        if rising_edge(clock) then
            cfg_r <= cfg;
            wb_r   <= wb_pair;
            fmt8_r <= eight_bit;
            bpf_en_r <= bpf_en;
            if reset = '1' or enable = '0' or cfg /= cfg_r
               or wb_pair /= wb_r or eight_bit /= fmt8_r
               or bpf_en /= bpf_en_r or bpf_commit = '1' then
                rst_cnt <= (others => '1');
            elsif rst_cnt /= 0 then
                rst_cnt <= rst_cnt - 1;
            end if;
            if rst_cnt /= 0 then core_reset <= '1'; else core_reset <= '0'; end if;
            for i in rst_v'range loop
                if rst_cnt /= 0 then rst_v(i) <= '1'; else rst_v(i) <= '0'; end if;
            end loop;

            code := to_integer(unsigned(cfg_r(2 downto 0)));
            if LOG2N_MAX - code < MIN_LOG2N then
                log2n <= to_unsigned(MIN_LOG2N, 4);
            else
                log2n <= to_unsigned(LOG2N_MAX - code, 4);
            end if;
            win_en <= cfg_r(3);
            decim  <= unsigned(cfg_r(5 downto 4));
        end if;
    end process;

    -- ------------------------------------------------------------------
    -- Input: lockstep channels, or one channel serialized from a slot pair
    -- ------------------------------------------------------------------
    process(clock)
    begin
        if rising_edge(clock) then
            if core_reset = '1' or wb_r = '0' then
                ser_pend <= '0';
            elsif ins_r(0).data_v = '1' then
                ser_pend <= '1';
                ser_i    <= ins_r(1).data_i;
                ser_q    <= ins_r(1).data_q;
            else
                ser_pend <= '0';
            end if;
        end if;
    end process;

    process(clock)
    begin
        if rising_edge(clock) then
            ins_r <= in_streams;
        end if;
    end process;

    ce_raw <= ins_r(0).data_v or (ser_pend and wb_r);

    -- Register the core clock enable together with the input samples: ce
    -- fans out to every register in the core and must not carry the
    -- data_v / ser_pend / wb_r / core_reset logic in front of it.
    -- ce_a / in_bus_r feed the band-pass (or its bypass register); the core
    -- (ce, ce_v) runs one clock later on core_bus.
    process(clock)
    begin
        if rising_edge(clock) then
            ce_a     <= ce_raw and not core_reset;
            in_bus_r <= in_bus;
            ce       <= ce_a;
            for i in ce_v'range loop
                ce_v(i) <= ce_a;
            end loop;
            byp_bus  <= in_bus_r;
            bpf_on   <= bpf_en_r;
        end if;
    end process;

    gen_bpf : if BPF_HALF > 0 generate
        U_bpf : entity work.fft_bpf
            generic map ( NCH => NCH, HALF => BPF_HALF )
            port map (
                clock => clock,
                ce    => ce_a,
                coef  => bpf_coef,
                din   => in_bus_r,
                dout  => bpf_bus
            );
        core_bus <= bpf_bus when bpf_on = '1' else byp_bus;
    end generate;

    gen_nobpf : if BPF_HALF = 0 generate
        bpf_bus  <= (others => '0');
        core_bus <= byp_bus;
    end generate;

    gen_in : for ch in 0 to NCH-1 generate
        gen_ch0 : if ch = 0 generate
            in_bus(IN_W-1 downto 0) <=
                std_logic_vector(ins_r(0).data_i(IN_W-1 downto 0)) when ins_r(0).data_v = '1'
                else std_logic_vector(ser_i(IN_W-1 downto 0));
            in_bus(2*IN_W-1 downto IN_W) <=
                std_logic_vector(ins_r(0).data_q(IN_W-1 downto 0)) when ins_r(0).data_v = '1'
                else std_logic_vector(ser_q(IN_W-1 downto 0));
        end generate;
        gen_chn : if ch > 0 generate
            in_bus(ch*2*IN_W + IN_W - 1 downto ch*2*IN_W)        <= std_logic_vector(ins_r(ch).data_i(IN_W-1 downto 0));
            in_bus(ch*2*IN_W + 2*IN_W - 1 downto ch*2*IN_W + IN_W) <= std_logic_vector(ins_r(ch).data_q(IN_W-1 downto 0));
        end generate;
    end generate;

    -- ------------------------------------------------------------------
    -- Window
    -- ------------------------------------------------------------------
    U_input : entity work.fft_input
        generic map ( NCH => NCH, LOG2N_MAX => LOG2N_MAX )
        port map (
            clock    => clock,
            reset    => rst_v(0),
            ce       => ce_v(0),
            log2n    => log2n,
            win_en   => win_en,
            din      => core_bus,
            sync_out => sync_s(0),
            vld_out  => vld_s(0),
            dout     => bus_s(0)(NCH*2*stage_in_w(0)-1 downto 0)
        );

    -- ------------------------------------------------------------------
    -- R2SDF stages; the first LOG2N_MAX - log2n are bypassed
    -- ------------------------------------------------------------------
    gen_stages : for s in 0 to LOG2N_MAX-1 generate
    begin
        -- registered: log2n only changes while core_reset is asserted
        process(clock)
        begin
            if rising_edge(clock) then
                if s < LOG2N_MAX - to_integer(log2n) then
                    byp_r(s) <= '1';
                else
                    byp_r(s) <= '0';
                end if;
            end if;
        end process;

        U_stage : entity work.fft_r2sdf_stage
            generic map ( NCH => NCH, LOG2N_MAX => LOG2N_MAX, S => s )
            port map (
                clock    => clock,
                reset    => rst_v(s+1),
                ce       => ce_v(s+1),
                bypass   => byp_r(s),
                sync_in  => sync_s(s),
                vld_in   => vld_s(s),
                din      => bus_s(s)(NCH*2*stage_in_w(s)-1 downto 0),
                sync_out => sync_s(s+1),
                vld_out  => vld_s(s+1),
                dout     => bus_s(s+1)(NCH*2*stage_in_w(s+1)-1 downto 0)
            );
    end generate;

    -- ------------------------------------------------------------------
    -- Reorder, block floating point, header, decimation
    -- ------------------------------------------------------------------
    process(clock)
    begin
        if rising_edge(clock) then
            if rst_v(NBLK-1) = '1' then
                ri_sync <= '0';
                ri_vld  <= '0';
            elsif ce_v(NBLK-1) = '1' then
                ri_sync <= sync_s(LOG2N_MAX);
                ri_vld  <= vld_s(LOG2N_MAX);
                ri_data <= bus_s(LOG2N_MAX);
            end if;
        end if;
    end process;

    U_reorder : entity work.fft_reorder_bfp
        generic map ( NCH => NCH, LOG2N_MAX => LOG2N_MAX, WF => WF )
        port map (
            clock    => clock,
            reset    => rst_v(NBLK-1),
            ce       => ce_v(NBLK-1),
            log2n    => log2n,
            win_en   => win_en,
            decim    => decim,
            fmt8     => fmt8_r,
            hdr_tag  => hdr_tag,
            sync_in  => ri_sync,
            vld_in   => ri_vld,
            din      => ri_data,
            sync_out => ro_sync,
            vld_out  => ro_vld,
            dout     => ro_data
        );

    -- ------------------------------------------------------------------
    -- Back to sample_streams_t: one data_v pulse per input sample
    -- ------------------------------------------------------------------
    process(clock)
    begin
        if rising_edge(clock) then
            ce_d <= ce;
            for ch in 0 to NCH-1 loop
                out_streams(ch).data_v <= '0';
            end loop;

            if wb_r = '0' then
                for ch in 0 to NCH-1 loop
                    out_streams(ch).data_i <= signed(ro_data(ch*32 + 15 downto ch*32));
                    out_streams(ch).data_q <= signed(ro_data(ch*32 + 31 downto ch*32 + 16));
                    out_streams(ch).data_v <= ce_d and ro_vld;
                end loop;
            elsif ce_d = '1' and ro_vld = '1' then
                -- re-pair channel-0 bins: even word -> slot 0, odd -> slot 1
                if ro_sync = '1' or des_have = '0' then
                    des_have <= '1';
                    des_i    <= signed(ro_data(15 downto 0));
                    des_q    <= signed(ro_data(31 downto 16));
                else
                    des_have <= '0';
                    out_streams(0).data_i <= des_i;
                    out_streams(0).data_q <= des_q;
                    out_streams(0).data_v <= '1';
                    if NCH > 1 then
                        out_streams(1).data_i <= signed(ro_data(15 downto 0));
                        out_streams(1).data_q <= signed(ro_data(31 downto 16));
                        out_streams(1).data_v <= '1';
                    end if;
                end if;
            end if;

            if reset = '1' or core_reset = '1' then
                des_have <= '0';
                for ch in 0 to NCH-1 loop
                    out_streams(ch).data_v <= '0';
                end loop;
            end if;
        end if;
    end process;

end architecture;
