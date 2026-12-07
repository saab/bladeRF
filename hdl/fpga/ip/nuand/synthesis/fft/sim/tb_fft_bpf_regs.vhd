-- tb_fft_bpf_regs.vhd : register map, readback, commit and ack of fft_bpf_regs
--   wishbone requests shaped like the Nios bridge's (one-clock cyc, then wait
--   for ack). Self-checking; "PASS" is reported at the end.
library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;

entity tb_fft_bpf_regs is
    generic ( HALF : positive := 31 );
end entity;

architecture sim of tb_fft_bpf_regs is
    signal clock : std_logic := '0';
    signal done  : boolean := false;
    signal adr, wdat, rdat : std_logic_vector(31 downto 0) := (others => '0');
    signal we, cyc, ack    : std_logic := '0';
    signal en, commit      : std_logic;
    signal coef            : std_logic_vector(32*(HALF+1)-1 downto 0);
    signal commits_seen    : natural := 0;

    function pat(m : natural; k : natural) return std_logic_vector is
    begin
        return std_logic_vector(to_unsigned((m * 7919 + k * 40503 + 12345) mod 65536, 16)) & std_logic_vector(to_unsigned((m * 104729 + k * 7) mod 65536, 16));
    end function;
begin
    clock <= not clock after 4 ns when not done;

    dut : entity work.fft_bpf_regs
        generic map ( HALF => HALF )
        port map ( clock => clock, reset => '0',
                   wb_adr_i => adr, wb_dat_i => wdat, wb_dat_o => rdat,
                   wb_we_i => we, wb_cyc_i => cyc, wb_ack_o => ack,
                   bpf_en => en, bpf_coef => coef, bpf_commit => commit );

    count : process(clock)
    begin
        if rising_edge(clock) and commit = '1' then
            commits_seen <= commits_seen + 1;
        end if;
    end process;

    stim : process
        variable rd : std_logic_vector(31 downto 0);
        procedure xfer(a : natural; w : std_logic; d : std_logic_vector(31 downto 0)) is
        begin
            wait until rising_edge(clock);
            adr <= std_logic_vector(to_unsigned(a, 32)); wdat <= d; we <= w; cyc <= '1';
            wait until rising_edge(clock);
            cyc <= '0'; we <= '0';
            for k in 0 to 15 loop
                if ack = '1' then rd := rdat; return; end if;
                wait until rising_edge(clock);
            end loop;
            report "no ack for address " & integer'image(a) severity failure;
        end procedure;
    begin
        xfer(0, '0', x"00000000");
        assert rd = x"42504631" report "ID" severity failure;
        xfer(1, '0', x"00000000");
        assert rd = x"0000101F" report "INFO" severity failure;
        xfer(2, '0', x"00000000");
        assert rd = x"00000000" and en = '0' report "CTRL reset" severity failure;
        assert coef(31 downto 0) = x"00007FFF" report "power-up identity tap" severity failure;

        for k in 0 to 1 loop
            for m in 0 to HALF loop
                xfer(16#100# + m, '1', pat(m, k));
            end loop;
            for m in 0 to HALF loop
                xfer(16#100# + m, '0', x"00000000");
                assert rd = pat(m, k) report "shadow readback tap " & integer'image(m) severity failure;
            end loop;
            -- not active until commit
            if k = 0 then
                assert coef(63 downto 32) = x"00000000" report "active changed before commit" severity failure;
            end if;
            xfer(3, '1', x"00000001");
            for i in 0 to 3 loop wait until rising_edge(clock); end loop;
            for m in 0 to HALF loop
                assert coef(32*m + 31 downto 32*m) = pat(m, k)
                    report "active tap " & integer'image(m) severity failure;
            end loop;
            xfer(3, '0', x"00000000");
            assert to_integer(unsigned(rd)) = k + 1 report "commit count" severity failure;
            assert commits_seen = k + 1 report "commit pulse" severity failure;
        end loop;

        xfer(2, '1', x"00000001");
        xfer(2, '0', x"00000000");
        assert rd = x"00000001" and en = '1' report "enable" severity failure;
        xfer(16#100# + HALF + 1, '0', x"00000000");
        assert rd = x"00000000" report "unmapped read" severity failure;
        xfer(2, '1', x"00000000");
        assert en = '0' report "disable" severity failure;

        report "PASS" severity note;
        done <= true;
        wait;
    end process;
end architecture;
