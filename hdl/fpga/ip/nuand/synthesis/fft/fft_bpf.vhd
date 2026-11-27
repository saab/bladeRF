-- fft_bpf.vhd
-- Runtime-programmable complex band-pass FIR in front of the FFT (fft_rx).
--
-- N = 2*HALF+1 taps with conjugate-symmetric coefficients around the centre
-- tap: h[HALF+m] = g[m], h[HALF-m] = conj(g[m]), g[0] real. Any linear-phase
-- real low-pass prototype l[m] shifted to a centre frequency f0 has this form:
--     g[m] = l[m] * exp(j*2*pi*f0*m)        (f0 in cycles/sample)
-- so the host tunes the pass band (centre and width) only by loading g[m];
-- no NCO in the gateware. The symmetry halves the multipliers:
--     g*a + conj(g)*b = gr*(a+b) + j*gi*(a-b)
--     yI = sum gr*(aI+bI) - gi*(aQ-bQ)
--     yQ = sum gr*(aQ+bQ) + gi*(aI-bI)
-- with a = x[n-HALF-m], b = x[n-HALF+m]: 4 real multiplies per tap pair and
-- channel, 2 for the centre tap.
--
-- Coefficients: 16-bit signed Q15, packed per pair m as coef(32*m+31 .. 32*m)
-- = gi(15:0) & gr(15:0). Output = round(sum / 2^15), saturated to IN_W bits.
--
-- Every register advances only on ce (one sample per ce, the FFT's input
-- clock enable), so the filter works for any input cadence: lockstep, pair
-- mode (serialized single channel on ch 0) and OVERSAMPLE. Pipeline latency:
-- 5 + clog2(HALF+1) ce, plus the HALF-sample group delay of the taps.
-- dout is a register output updated on the same edge that consumes din
-- under ce (din has to be stable while ce = '1').

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;

library work;
    use work.fft_pkg.all;

entity fft_bpf is
    generic (
        NCH  : positive := 2;
        HALF : positive := 31          -- taps = 2*HALF+1
    );
    port (
        clock : in  std_logic;
        ce    : in  std_logic;
        coef  : in  std_logic_vector(32*(HALF+1)-1 downto 0);
        din   : in  std_logic_vector(NCH*2*IN_W-1 downto 0);
        dout  : out std_logic_vector(NCH*2*IN_W-1 downto 0)
    );
end entity;

architecture arch of fft_bpf is

    constant NT    : positive := 2*HALF + 1;
    constant CW    : positive := 16;               -- coefficient width (Q15)
    constant CFRAC : natural  := 15;
    constant SW    : positive := IN_W + 1;         -- pre-adder width
    constant PW    : positive := SW + CW;          -- product width
    constant NLEV  : natural  := clog2(HALF+1);    -- adder tree levels
    constant NLEAF : positive := 2**NLEV;
    constant AW    : positive := PW + 1 + NLEV;    -- accumulator width
    constant RND   : signed(AW-1 downto 0) := shift_left(to_signed(1, AW), CFRAC-1);

    type smp_t   is array(0 to NT-1)       of signed(IN_W-1 downto 0);
    type pre_t   is array(0 to HALF)       of signed(SW-1 downto 0);
    type prod_t  is array(0 to HALF)       of signed(PW-1 downto 0);
    type acc_t   is array(0 to NLEAF-1)    of signed(AW-1 downto 0);
    type tree_t  is array(0 to NLEV)       of acc_t;
    type coefs_t is array(0 to HALF)       of signed(CW-1 downto 0);

    signal gr, gi : coefs_t;

begin

    gen_coef : for m in 0 to HALF generate
        gr(m) <= signed(coef(32*m + 15 downto 32*m));
        gi(m) <= signed(coef(32*m + 31 downto 32*m + 16)) when m > 0
                 else (others => '0');            -- centre tap is real
    end generate;

    gen_ch : for ch in 0 to NCH-1 generate
        signal xi, xq         : smp_t   := (others => (others => '0'));
        signal si, sq, di, dq : pre_t   := (others => (others => '0'));
        signal pri, prq       : prod_t  := (others => (others => '0'));  -- gr * s
        signal pii, piq       : prod_t  := (others => (others => '0'));  -- gi * d
        signal tri, trq       : tree_t  := (others => (others => (others => '0')));
        signal yi, yq         : signed(IN_W-1 downto 0) := (others => '0');
    begin
        process(clock)
            variable t : signed(AW-1 downto 0);
        begin
            if rising_edge(clock) then
                if ce = '1' then
                    -- 1: tapped delay line, x(k) = x[n-k]
                    xi(0) <= signed(din(ch*2*IN_W + IN_W - 1 downto ch*2*IN_W));
                    xq(0) <= signed(din(ch*2*IN_W + 2*IN_W - 1 downto ch*2*IN_W + IN_W));
                    for k in 1 to NT-1 loop
                        xi(k) <= xi(k-1);
                        xq(k) <= xq(k-1);
                    end loop;

                    -- 2: symmetric pre-adders (a = x(HALF+m), b = x(HALF-m))
                    si(0) <= resize(xi(HALF), SW);
                    sq(0) <= resize(xq(HALF), SW);
                    di(0) <= (others => '0');
                    dq(0) <= (others => '0');
                    for m in 1 to HALF loop
                        si(m) <= resize(xi(HALF+m), SW) + resize(xi(HALF-m), SW);
                        sq(m) <= resize(xq(HALF+m), SW) + resize(xq(HALF-m), SW);
                        di(m) <= resize(xi(HALF+m), SW) - resize(xi(HALF-m), SW);
                        dq(m) <= resize(xq(HALF+m), SW) - resize(xq(HALF-m), SW);
                    end loop;

                    -- 3: multipliers (registered outputs)
                    for m in 0 to HALF loop
                        pri(m) <= gr(m) * si(m);
                        prq(m) <= gr(m) * sq(m);
                        pii(m) <= gi(m) * dq(m);
                        piq(m) <= gi(m) * di(m);
                    end loop;

                    -- 4: per-pair complex combine, zero-padded tree leaves.
                    -- The output rounding constant 2^(CFRAC-1) enters here
                    -- (leaf 0), so the output stage has no carry chain: the
                    -- fitter's retiming otherwise chains the last tree adder
                    -- and the rounding adder into one cycle.
                    for m in 0 to NLEAF-1 loop
                        if m = 0 then
                            tri(0)(m) <= resize(pri(m), AW) - resize(pii(m), AW) + RND;
                            trq(0)(m) <= resize(prq(m), AW) + resize(piq(m), AW) + RND;
                        elsif m <= HALF then
                            tri(0)(m) <= resize(pri(m), AW) - resize(pii(m), AW);
                            trq(0)(m) <= resize(prq(m), AW) + resize(piq(m), AW);
                        else
                            tri(0)(m) <= (others => '0');
                            trq(0)(m) <= (others => '0');
                        end if;
                    end loop;

                    -- 5: registered adder tree
                    for l in 1 to NLEV loop
                        for k in 0 to NLEAF/(2**l) - 1 loop
                            tri(l)(k) <= tri(l-1)(2*k) + tri(l-1)(2*k+1);
                            trq(l)(k) <= trq(l-1)(2*k) + trq(l-1)(2*k+1);
                        end loop;
                    end loop;

                    -- 6: Q15 -> sample scale (rounded: see stage 4), saturate
                    t  := shift_right(tri(NLEV)(0), CFRAC);
                    yi <= saturate(t, IN_W);
                    t  := shift_right(trq(NLEV)(0), CFRAC);
                    yq <= saturate(t, IN_W);
                end if;
            end if;
        end process;

        dout(ch*2*IN_W + IN_W - 1 downto ch*2*IN_W)          <= std_logic_vector(yi);
        dout(ch*2*IN_W + 2*IN_W - 1 downto ch*2*IN_W + IN_W) <= std_logic_vector(yq);
    end generate;

end architecture;
