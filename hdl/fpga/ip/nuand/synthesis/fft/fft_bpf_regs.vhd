-- fft_bpf_regs.vhd
-- Wishbone slave (Nios wishbone_master bridge, NIOS_PKT_32x32_TARGET_WB_MSTR)
-- holding the fft_bpf configuration. Runs on the FFT core clock, so its
-- outputs feed fft_bpf without a clock-domain crossing; the bridge's dcfifos
-- do the Nios <-> core clock crossing.
--
-- Register map. The bridge's Avalon side uses word addressing, so the host
-- (bladerf_wishbone_master_read/write) uses byte address = 4 * word:
--
--   byte   word   access  contents
--   0x000  0x000  R       ID = 0x42504631 ("BPF1")
--   0x004  0x001  R       INFO: [7:0] HALF (taps = 2*HALF+1), [15:8] coef bits
--   0x008  0x002  RW      CTRL: [0] enable (0 = bypass)
--   0x00C  0x003  RW      COMMIT: write = copy shadow taps to the active bank;
--                         read = number of commits (mod 2^32)
--   0x400  0x100+m RW     shadow tap pair m (0..HALF): [31:16] gi, [15:0] gr,
--                         signed Q15 (see fft_bpf.vhd)
--
-- Every access is acknowledged (the bridge waits for wb_ack_i on reads AND
-- writes; without an ack the Nios would stall).
--
-- Timing: the bridge presents each request for one clock straight from its
-- FIFO's show-ahead RAM output, so the request is registered before it is
-- decoded, and a commit is a registered pulse one clock later: the active
-- bank is packed into the DSP input registers all over the filter and its
-- load enable must come from a single flop. The first request stage gets
-- packed into the bridge FIFO's RAM output register, so a second (fabric)
-- stage feeds the decode. Each tap pair has its own decoded write-enable
-- flop (the shadow bank sits next to the DSP blocks all over the chip), and
-- readback goes through two mux stages. Ack follows 4 clocks after cyc.

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;

entity fft_bpf_regs is
    generic (
        HALF : positive := 31
    );
    port (
        clock      : in  std_logic;      -- = wishbone clock = FFT core clock
        reset      : in  std_logic;      -- synchronous

        wb_adr_i   : in  std_logic_vector(31 downto 0);
        wb_dat_i   : in  std_logic_vector(31 downto 0);
        wb_dat_o   : out std_logic_vector(31 downto 0);
        wb_we_i    : in  std_logic;
        wb_cyc_i   : in  std_logic;
        wb_ack_o   : out std_logic;

        bpf_en     : out std_logic;
        bpf_coef   : out std_logic_vector(32*(HALF+1)-1 downto 0);
        bpf_commit : out std_logic       -- one-clock pulse when the bank changes
    );
end entity;

architecture arch of fft_bpf_regs is

    constant ID       : std_logic_vector(31 downto 0) := x"42504631";
    constant COEF_W   : natural := 16;
    constant COEF_BASE: natural := 16#100#;

    type bank_t is array(0 to HALF) of std_logic_vector(31 downto 0);

    -- identity filter (centre tap = 1.0 - 1 LSB in Q15) as power-up state
    function unity return bank_t is
        variable rv : bank_t := (others => (others => '0'));
    begin
        rv(0) := x"00007FFF";
        return rv;
    end function;

    signal shadow  : bank_t := unity;
    signal active  : bank_t := unity;
    signal en      : std_logic := '0';
    signal commits : unsigned(31 downto 0) := (others => '0');
    signal ack     : std_logic := '0';
    signal rdata   : std_logic_vector(31 downto 0) := (others => '0');
    signal commit  : std_logic := '0';
    signal req     : std_logic := '0';
    signal req_adr : unsigned(9 downto 0) := (others => '0');
    signal req_dat : std_logic_vector(31 downto 0) := (others => '0');
    signal req_we  : std_logic := '0';
    signal cmt_req : std_logic := '0';

    -- stage 2 (fabric): request plus a decoded write enable per tap pair
    signal req2     : std_logic := '0';
    signal req2_adr : unsigned(9 downto 0) := (others => '0');
    signal req2_dat : std_logic_vector(31 downto 0) := (others => '0');
    signal req2_we  : std_logic := '0';
    signal wen      : std_logic_vector(0 to HALF) := (others => '0');

    -- readback: 4-way partial muxes (stage 3), final select (stage 4)
    constant NPART  : positive := 4;
    constant PSZ    : positive := (HALF + NPART) / NPART;     -- ceil((HALF+1)/NPART)
    type part_t is array(0 to NPART-1) of std_logic_vector(31 downto 0);
    signal part     : part_t := (others => (others => '0'));
    signal req3     : std_logic := '0';
    signal req3_adr : unsigned(9 downto 0) := (others => '0');
    signal ctl3     : std_logic_vector(31 downto 0) := (others => '0');

begin

    -- stage 1: request as presented (packed into the bridge FIFO's RAM
    -- output register by the fitter)
    -- stage 2: fabric copy, per-tap write enables decoded here
    process(clock)
        variable a : natural range 0 to 1023;
    begin
        if rising_edge(clock) then
            req     <= wb_cyc_i and not reset;
            req_adr <= unsigned(wb_adr_i(9 downto 0));
            req_dat <= wb_dat_i;
            req_we  <= wb_we_i;

            req2     <= req and not reset;
            req2_adr <= req_adr;
            req2_dat <= req_dat;
            req2_we  <= req_we;
            a := to_integer(req_adr);
            for m in 0 to HALF loop
                if req = '1' and req_we = '1' and a = COEF_BASE + m then
                    wen(m) <= '1';
                else
                    wen(m) <= '0';
                end if;
            end loop;
        end if;
    end process;

    -- stage 3: tap writes, one enable flop per tap pair
    process(clock)
    begin
        if rising_edge(clock) then
            for m in 0 to HALF loop
                if wen(m) = '1' then
                    shadow(m) <= req2_dat;
                end if;
            end loop;
        end if;
    end process;

    -- commit: copy the bank on a registered pulse
    process(clock)
    begin
        if rising_edge(clock) then
            commit <= cmt_req;
            if cmt_req = '1' then
                active <= shadow;
            end if;
        end if;
    end process;

    -- stage 3: control registers, partial readback muxes
    -- stage 4: final readback select and ack
    process(clock)
        variable a   : natural range 0 to 1023;
        variable tap : natural range 0 to 1023;
    begin
        if rising_edge(clock) then
            ack     <= '0';
            cmt_req <= '0';
            req3    <= '0';
            if reset = '1' then
                en      <= '0';
                commits <= (others => '0');
            else
                if req2 = '1' then
                    req3     <= '1';
                    req3_adr <= req2_adr;
                    a := to_integer(req2_adr);
                    if req2_we = '1' then
                        if a = 2 then
                            en <= req2_dat(0);
                        elsif a = 3 then
                            cmt_req <= '1';
                            commits <= commits + 1;
                        end if;
                    end if;
                    case a is
                        when 0      => ctl3 <= ID;
                        when 1      => ctl3 <= x"0000" & std_logic_vector(to_unsigned(COEF_W, 8))
                                                       & std_logic_vector(to_unsigned(HALF, 8));
                        when 2      => ctl3 <= (0 => en, others => '0');
                        when 3      => ctl3 <= std_logic_vector(commits);
                        when others => ctl3 <= (others => '0');
                    end case;
                    -- partial muxes over tap pairs: part(k) = shadow(k*PSZ + j)
                    -- with j = tap mod PSZ (a read never writes, so the shadow
                    -- is stable here)
                    tap := to_integer(req2_adr - COEF_BASE);
                    for k in 0 to NPART-1 loop
                        part(k) <= (others => '0');
                        for j in 0 to PSZ-1 loop
                            if k*PSZ + j <= HALF and tap mod PSZ = j then
                                part(k) <= shadow(k*PSZ + j);
                            end if;
                        end loop;
                    end loop;
                end if;
                if req3 = '1' then
                    ack <= '1';
                    a := to_integer(req3_adr);
                    if a >= COEF_BASE and a <= COEF_BASE + HALF then
                        rdata <= part((a - COEF_BASE) / PSZ);
                    else
                        rdata <= ctl3;
                    end if;
                end if;
            end if;
        end if;
    end process;

    wb_ack_o   <= ack;
    wb_dat_o   <= rdata;
    bpf_en     <= en;
    bpf_commit <= commit;

    gen_out : for m in 0 to HALF generate
        bpf_coef(32*m + 31 downto 32*m) <= active(m);
    end generate;

end architecture;
