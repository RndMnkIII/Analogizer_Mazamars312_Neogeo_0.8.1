// Bench of csync_525i (480i) and csync_prog (480p) at 48 MHz.
//   480i: a Neo Geo AES raster (line 48e6/15734.264 = 3050.7 clk, 264 lines, vs 8 lines wide)
//   480p: the same raster after a line doubler (line 1525.35 clk, 528 lines, vs 16 lines)
// It records the falling and rising edges of csync and checks the pulse widths and the
// vertical sequence the way a TV's sync separator would see it.
`timescale 1ns/1ps
module tb_csync_hd;

reg clk = 0;
always #10.4167 clk = ~clk;   // 48 MHz (the period is not needed to be exact: everything is counted in cycles)

// ------------------------------------------------------------------ source raster generator
function automatic integer iabs(input integer v); iabs = v < 0 ? -v : v; endfunction

reg hs_i = 0, vs_i = 0, hs_p = 0, vs_p = 0;
real line_i = 3050.7, line_p = 1525.35;
integer nl_i = 264, nl_p = 528, vsl_i = 8, vsl_p = 16;
integer hsw_i = 150, hsw_p = 75;

real acc_i = 0.0, acc_p = 0.0;
integer cyc_i = 0, cyc_p = 0, ln_i = 0, ln_p = 0;
always @(posedge clk) begin
    // 480i source
    acc_i = acc_i + 1.0;
    if (acc_i >= line_i) begin acc_i = acc_i - line_i; cyc_i = 0; ln_i = (ln_i == nl_i - 1) ? 0 : ln_i + 1; end
    else cyc_i = cyc_i + 1;
    hs_i <= (cyc_i < hsw_i);
    vs_i <= (ln_i >= 2 && ln_i < 2 + vsl_i);
    // 480p source
    acc_p = acc_p + 1.0;
    if (acc_p >= line_p) begin acc_p = acc_p - line_p; cyc_p = 0; ln_p = (ln_p == nl_p - 1) ? 0 : ln_p + 1; end
    else cyc_p = cyc_p + 1;
    hs_p <= (cyc_p < hsw_p);
    vs_p <= (ln_p >= 4 && ln_p < 4 + vsl_p);
end

wire cs_i, cs_p, odd;
csync_525i #(.CLK_HZ(48_000_000)) u_i (.clk(clk), .hs(hs_i), .vs(vs_i), .csync(cs_i), .odd_frame(odd));
csync_prog #(.CLK_HZ(48_000_000)) u_p (.clk(clk), .hs(hs_p), .vs(vs_p), .csync(cs_p));

// ------------------------------------------------------------------ edge recorders
integer now = 0;
always @(posedge clk) now <= now + 1;

localparam integer MAXP = 4000;
integer fall_i [0:MAXP-1]; integer wid_i [0:MAXP-1]; integer np_i = 0;
integer fall_p [0:MAXP-1]; integer wid_p [0:MAXP-1]; integer np_p = 0;
reg cs_i_d = 1, cs_p_d = 1;
integer t_i = 0, t_p = 0;
always @(posedge clk) begin
    cs_i_d <= cs_i; cs_p_d <= cs_p;
    if (cs_i_d && !cs_i) begin t_i = now; end
    if (!cs_i_d && cs_i && np_i < MAXP) begin fall_i[np_i] = t_i; wid_i[np_i] = now - t_i; np_i = np_i + 1; end
    if (cs_p_d && !cs_p) begin t_p = now; end
    if (!cs_p_d && cs_p && np_p < MAXP) begin fall_p[np_p] = t_p; wid_p[np_p] = now - t_p; np_p = np_p + 1; end
end

integer errors = 0;
task automatic fail(input [255:0] msg);
    begin errors = errors + 1; $display("FAIL: %0s", msg); end
endtask

// ------------------------------------------------------------------ analysis
integer i, k, n_eq, n_broad, n_h, n_other, nfr;
integer wbroad, weq, wh, lines_in_seq;
integer start [0:15];
integer line_clk;
integer d, first, prev;
integer sumb;
integer period [0:15];
integer eq_cnt_ok;

initial begin
    // 7 frames of 480i (264 lines) -> 7 * 805k clk
    #(10.4167 * 2 * 264 * 3051 * 8);

    // ---- 480i: classify the pulses by width
    // widths: H 225, EQ 110, broad low = thalf - 225 = about 1300
    n_eq = 0; n_broad = 0; n_h = 0; n_other = 0; nfr = 0;
    for (i = 0; i < np_i; i = i + 1) begin
        if (iabs(wid_i[i] - 225) <= 3) n_h = n_h + 1;
        else if (iabs(wid_i[i] - 110) <= 3) n_eq = n_eq + 1;
        else if (wid_i[i] > 1200 && wid_i[i] < 1400) n_broad = n_broad + 1;
        else n_other = n_other + 1;
    end
    $display("info 480i: %0d pulses: H %0d  EQ %0d  broad %0d  other %0d", np_i, n_h, n_eq, n_broad, n_other);
    if (n_other != 0) fail("480i: pulses of unexpected width");
    // per frame: 12 equalizing + 6 broad pulses; at least 6 frames fit
    if (n_broad % 6 != 0 || n_broad < 36) fail("480i: expected 6 broad pulses per frame");
    if (n_eq != 2 * n_broad) fail("480i: expected 12 equalizing pulses per frame");

    // ---- frame starts: the first EQ pulse after an H pulse run; frame period alternates N+0.5 / N-0.5 lines
    nfr = 0;
    for (i = 1; i < np_i; i = i + 1)
        if (iabs(wid_i[i] - 110) <= 3 && iabs(wid_i[i-1] - 225) <= 3 && nfr < 16) begin
            start[nfr] = fall_i[i]; nfr = nfr + 1;
        end
    $display("info 480i: %0d vertical sequences", nfr);
    if (nfr < 6) fail("480i: too few vertical sequences");
    line_clk = 3050;   // 3050.7
    for (k = 1; k < nfr; k = k + 1) begin
        period[k] = start[k] - start[k-1];
        $display("info 480i: sequence %0d -> %0d: %0d clk = %0d lines + %0d clk (half line = %0d)",
                 k-1, k, period[k], period[k] / 3051, period[k] - (period[k] / 3051) * 3051, 3051/2);
    end
    // 264 lines = 805 399 clk. The periods must be 264 lines +- half a line, alternating
    for (k = 1; k < nfr; k = k + 1)
        if (iabs(period[k] - 805399 - ((k % 2) ? 1525 : -1525)) > 1600 && iabs(period[k] - 805399 - ((k % 2) ? -1525 : 1525)) > 1600)
            fail("480i: frame period is not 264 lines +- half a line");
    for (k = 2; k < nfr; k = k + 1)
        if (iabs((period[k] - period[k-1])) < 2800 || iabs((period[k] - period[k-1])) > 3300)
            fail("480i: consecutive periods must differ by one line (N+0.5 / N-0.5)");

    // ---- inside a sequence: 18 pulses at half-line spacing
    for (k = 0; k < 3 && k < nfr; k = k + 1) begin
        first = -1;
        for (i = 0; i < np_i; i = i + 1) if (fall_i[i] == start[k]) first = i;
        if (first < 0 || first + 17 >= np_i) fail("480i: sequence not found");
        else begin
            for (i = 0; i < 17; i = i + 1) begin
                d = fall_i[first + i + 1] - fall_i[first + i];
                if (iabs(d - 1525) > 3) fail("480i: pulses of the sequence are not a half line apart");
            end
            for (i = 0; i < 18; i = i + 1) begin
                if (i < 6 || i >= 12) begin if (iabs(wid_i[first + i] - 110) > 3) fail("480i: equalizing width"); end
                else begin if (wid_i[first + i] < 1200 || wid_i[first + i] > 1400) fail("480i: broad pulse width"); end
            end
            // the pulse before the sequence is a normal H pulse one line (or half a line) earlier
            if (first > 0) begin
                d = fall_i[first] - fall_i[first - 1];
                if (iabs(d - 3051) > 4 && iabs(d - 1525) > 4) fail("480i: gap before the sequence");
            end
        end
    end

    // ---- normal H pulses: constant line phase and 225 clk wide
    // H pulses far from the sequences are spaced by one line (3050.7)
    sumb = 0;
    for (i = 1; i < np_i; i = i + 1)
        if (iabs(wid_i[i] - 225) <= 3 && iabs(wid_i[i-1] - 225) <= 3) begin
            d = fall_i[i] - fall_i[i-1];
            if (iabs(d - 3051) > 2 && iabs(d - 3050) > 2) fail("480i: line period of the horizontal sync");
            sumb = sumb + 1;
        end
    if (sumb < 1500) fail("480i: too few ordinary lines");

    // ---- 480p: pulses of 110 clk; vertical: low with notches
    n_h = 0; n_other = 0; n_eq = 0;
    for (i = 0; i < np_p; i = i + 1) begin
        if (iabs(wid_p[i] - 110) <= 3) n_h = n_h + 1;
        else n_other = n_other + 1;
    end
    $display("info 480p: %0d low pulses, %0d of them 2.3 us, %0d other (the broad vertical pulses)", np_p, n_h, n_other);
    // per frame: 528 lines, 16 of them in vsync: 1 broad low pulse (the whole vsync, with a notch per line)
    // so: the notches split the low period into 15 low pulses of one line - 110 each
    if (n_h < 1000) fail("480p: too few 2.3 us pulses");
    for (i = 1; i < np_p; i = i + 1)
        if (iabs(wid_p[i] - 110) <= 3 && iabs(wid_p[i-1] - 110) <= 3) begin
            d = fall_p[i] - fall_p[i-1];
            if (iabs(d - 1525) > 2 && iabs(d - 1526) > 2) fail("480p: line period");
        end
    // the low pulses of the vertical interval: width about one line - 110
    k = 0;
    for (i = 0; i < np_p; i = i + 1) if (wid_p[i] > 1300 && wid_p[i] < 1500) k = k + 1;
    $display("info 480p: %0d serrated vertical low pulses", k);
    if (k < 14) fail("480p: vertical sync is not serrated at line rate");

    if (errors == 0) $display("PASS");
    else $display("FAIL: %0d errors", errors);
    $finish;
end

endmodule
