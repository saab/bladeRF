-- chan_core.vhd
-- Polyphase channelizer core, core clock domain (DESIGN.md):
-- input select / test source -> chan_fold -> chan_bfly -> 2 lockstep
-- R2SDF lanes (fft_r2sdf_stage x9) -> chan_out.
--
-- The datapath up to the frame buffer advances only on ce (one input
-- sample). Any restart request (CTRL write), a change of eight_bit, run = 0
-- or reset holds the core in reset for 16 clocks; the configuration is
-- static while the core runs.

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;

library work;
    use work.fft_pkg.all;
    use work.chan_pkg.all;

entity chan_core is
    generic (
        FIFO_DEPTH : positive := 2048;
        USED_W     : positive := 11
    );
    port (
        clock     : in  std_logic;
        reset     : in  std_logic;
        enable    : in  std_logic;                     -- RX mux = channelizer
        cfg       : in  chan_cfg_t;
        list      : in  chan_list_t;
        restart   : in  std_logic;                     -- CTRL written
        eight     : in  std_logic;

        -- input (one sample per in_v, both slots)
        in_v      : in  std_logic;
        in0_i     : in  signed(IN_W-1 downto 0);
        in0_q     : in  signed(IN_W-1 downto 0);
        in1_i     : in  signed(IN_W-1 downto 0);
        in1_q     : in  signed(IN_W-1 downto 0);

        -- coefficient write port
        cw_we     : in  std_logic;
        cw_j      : in  unsigned(3 downto 0);
        cw_adr    : in  unsigned(CH_LOG2D_MAX-1 downto 0);
        cw_dat    : in  signed(CH_HW-1 downto 0);

        -- output FIFO
        fifo_used : in  std_logic_vector(USED_W-1 downto 0);
        fifo_full : in  std_logic;
        out_we    : out std_logic;
        out_data  : out std_logic_vector(63 downto 0);

        -- status
        running   : out std_logic;
        st_drop   : out std_logic;
        st_sent   : out std_logic;
        st_sat    : out unsigned(1 downto 0);          -- saturations this clock (0..3)
        st_frame  : out unsigned(15 downto 0)
    );
end entity;

architecture arch of chan_core is

    constant NS   : natural := CH_LOG2D_MAX;             -- lane stages (9)
    constant NBLK : natural := NS + 3;                   -- fold, bfly, stages, out
    constant BW   : natural := 2*2*CH_LWF;

    type bus_arr_t is array(0 to NS) of std_logic_vector(BW-1 downto 0);

    signal rst_cnt    : unsigned(3 downto 0) := (others => '1');
    signal core_reset : std_logic := '1';
    signal rst_v      : std_logic_vector(0 to NBLK-1) := (others => '1');
    signal ce_v       : std_logic_vector(0 to NBLK-1) := (others => '0');
    attribute dont_merge : boolean;
    attribute dont_merge of rst_v : signal is true;
    attribute dont_merge of ce_v  : signal is true;

    signal eight_r    : std_logic := '0';
    signal cfg_r      : chan_cfg_t := CH_CFG_DEFAULT;
    signal list_r     : chan_list_t := (others => (others => '0'));
    signal byp_r      : std_logic_vector(0 to NS-1) := (others => '0');

    -- input
    signal v_r        : std_logic := '0';
    signal i0, q0, i1, q1 : signed(IN_W-1 downto 0) := (others => '0');
    signal ts         : unsigned(31 downto 0) := CH_SEED;
    signal x_i, x_q   : signed(IN_W-1 downto 0) := (others => '0');

    -- fold
    signal f_vld, f_sync, f_odd, f_sat : std_logic;
    signal f_ai, f_aq, f_bi, f_bq : signed(CH_ZW-1 downto 0);

    -- lanes
    signal sync_s, vld_s : std_logic_vector(0 to NS);
    signal bus_s      : bus_arr_t := (others => (others => '0'));
    signal b_dout     : std_logic_vector(2*2*CH_LW0-1 downto 0);

    signal o_sat      : unsigned(1 downto 0);
    signal fsat_d     : std_logic := '0';

begin

    -- ------------------------------------------------------------------
    -- configuration and restart
    -- ------------------------------------------------------------------
    process(clock)
    begin
        if rising_edge(clock) then
            eight_r <= eight;
            if reset = '1' or enable = '0' or cfg.run = '0' or restart = '1'
               or eight /= eight_r then
                rst_cnt <= (others => '1');
            elsif rst_cnt /= 0 then
                rst_cnt <= rst_cnt - 1;
            end if;
            -- the configuration is sampled while the core is held in reset
            if rst_cnt /= 0 then
                core_reset <= '1';
                cfg_r      <= cfg;
                list_r     <= list;
            else
                core_reset <= '0';
            end if;
            for i in rst_v'range loop
                if rst_cnt /= 0 then rst_v(i) <= '1'; else rst_v(i) <= '0'; end if;
            end loop;
            for s in 0 to NS-1 loop
                if s < CH_LOG2M_MAX - to_integer(cfg_r.log2m) then
                    byp_r(s) <= '1';
                else
                    byp_r(s) <= '0';
                end if;
            end loop;
        end if;
    end process;

    running <= not core_reset;

    -- ------------------------------------------------------------------
    -- input: register, select slot / test source, clock enables
    -- ------------------------------------------------------------------
    process(clock)
        variable tn : unsigned(31 downto 0);
    begin
        if rising_edge(clock) then
            v_r <= in_v;
            i0 <= in0_i; q0 <= in0_q; i1 <= in1_i; q1 <= in1_q;

            for i in ce_v'range loop
                ce_v(i) <= v_r and not core_reset;
            end loop;

            if core_reset = '1' then
                ts <= CH_SEED;
            elsif v_r = '1' then
                tn := xorshift32(ts);
                ts <= tn;
                if cfg_r.test = '1' then
                    x_i <= signed(tn(11 downto 0));
                    x_q <= signed(tn(27 downto 16));
                elsif cfg_r.rx2 = '1' then
                    x_i <= i1; x_q <= q1;
                else
                    x_i <= i0; x_q <= q0;
                end if;
            end if;
        end if;
    end process;

    -- ------------------------------------------------------------------
    -- datapath
    -- ------------------------------------------------------------------
    U_fold : entity work.chan_fold
        port map (
            clock  => clock,
            reset  => rst_v(0),
            ce     => ce_v(0),
            log2m  => cfg_r.log2m,
            din_i  => x_i,
            din_q  => x_q,
            cw_we  => cw_we,
            cw_j   => cw_j,
            cw_adr => cw_adr,
            cw_dat => cw_dat,
            vld    => f_vld,
            sync   => f_sync,
            odd    => f_odd,
            sat    => f_sat,
            a_i    => f_ai,
            a_q    => f_aq,
            b_i    => f_bi,
            b_q    => f_bq
        );

    U_bfly : entity work.chan_bfly
        port map (
            clock    => clock,
            reset    => rst_v(1),
            ce       => ce_v(1),
            log2m    => cfg_r.log2m,
            vld_in   => f_vld,
            sync_in  => f_sync,
            odd_in   => f_odd,
            a_i      => f_ai,
            a_q      => f_aq,
            b_i      => f_bi,
            b_q      => f_bq,
            vld_out  => vld_s(0),
            sync_out => sync_s(0),
            dout     => b_dout
        );

    bus_s(0)(b_dout'range) <= b_dout;

    gen_stages : for s in 0 to NS-1 generate
        U_stage : entity work.fft_r2sdf_stage
            generic map ( NCH => 2, LOG2N_MAX => NS, S => s, WOFF => CH_WOFF )
            port map (
                clock    => clock,
                reset    => rst_v(s+2),
                ce       => ce_v(s+2),
                bypass   => byp_r(s),
                sync_in  => sync_s(s),
                vld_in   => vld_s(s),
                din      => bus_s(s)(2*2*(stage_in_w(s)+CH_WOFF)-1 downto 0),
                sync_out => sync_s(s+1),
                vld_out  => vld_s(s+1),
                dout     => bus_s(s+1)(2*2*(stage_in_w(s)+CH_WOFF+1)-1 downto 0)
            );
    end generate;

    U_out : entity work.chan_out
        generic map ( FIFO_DEPTH => FIFO_DEPTH, USED_W => USED_W )
        port map (
            clock     => clock,
            reset     => rst_v(NBLK-1),
            ce        => ce_v(NBLK-1),
            log2m     => cfg_r.log2m,
            sel       => cfg_r.sel,
            pair      => cfg_r.pair,
            eight     => eight_r,
            shift     => cfg_r.shift,
            decim     => cfg_r.decim,
            nsel      => cfg_r.nsel,
            list      => list_r,
            fold_vld  => f_vld,
            fold_sync => f_sync,
            fold_sat  => f_sat,
            sync_in   => sync_s(NS),
            vld_in    => vld_s(NS),
            din       => bus_s(NS),
            fifo_used => fifo_used,
            fifo_full => fifo_full,
            out_we    => out_we,
            out_data  => out_data,
            st_drop   => st_drop,
            st_sent   => st_sent,
            st_osat   => o_sat,
            st_frame  => st_frame
        );

    -- fold saturation pulse (sampled on its ce) plus output saturations
    process(clock)
    begin
        if rising_edge(clock) then
            fsat_d <= f_sat and ce_v(0) and f_vld;
        end if;
    end process;
    st_sat <= o_sat + ("0" & fsat_d);

end architecture;
