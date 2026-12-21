// SPDX-License-Identifier: GPL-3.0-or-later
//
// csync_hd - composite sync for the Analogizer YPbPr 480p and 480i modes.
//
// The Analogizer layer does not retime the core's video: it takes the core's HS/VS and, for
// the YPbPr 480p / 480i modes, regenerates a composite sync with the structure a TV expects
// from a 480p or a 480i source. The picture is not changed.
//
// Polarity of the outputs: the same as ANALOGIZER_CSYNC (~^{HS,VS}): high when idle, low
// during the sync tip. Inputs hs/vs: active high pulses (what sync_fix delivers).
//
//  csync_prog  (480p)  The core's raster has gone through the line doubler, so it is a
//                      31 kHz progressive raster. Horizontal sync pulses are regenerated at
//                      2.3 us (CEA-861 480p: 62 pixels of 27 MHz); during the vertical sync
//                      the sync is held low except for a line-rate notch (the serrations).
//
//  csync_525i  (480i)  The core's raster is a 15.7 kHz progressive raster (one field's worth
//                      of lines every frame). Every frame becomes one field: the horizontal
//                      sync is kept (4.7 us, the line phase never changes) and the vertical
//                      sync sequence of 525-line video (RS-170A / SMPTE 170M) is generated
//                      at the core's vertical sync:
//                         6 equalizing pulses (2.3 us, every half line)
//                         6 broad pulses with serrations (low half a line - 4.7 us)
//                         6 equalizing pulses
//                      i.e. 3 + 3 + 3 lines. Every other frame the sequence starts half a
//                      line later, so successive vertical syncs are N + 0.5 and N - 0.5
//                      lines apart: a TV sees two interlaced fields of alternating phase.
//                      The field length is the core's (N = 264 lines for a Neo Geo: 528 lines
//                      per two fields, not 525), and the line rate is the core's.
//                      The sequence occupies nine lines from the core's own vertical sync
//                      pulse, inside its vertical blanking.
//
// Time constants are in clk cycles: CLK_HZ is the frequency of clk.
`default_nettype none

module csync_prog #(
    parameter integer CLK_HZ = 48_000_000
) (
    input  wire clk,
    input  wire hs,        // active high, 31 kHz (output of the line doubler)
    input  wire vs,        // active high
    output wire csync      // low during sync
);

localparam [15:0] W_H = (CLK_HZ / 1000) * 23 / 10000;     // 2.3 us

reg        hs_d = 1'b0;
reg [15:0] pw = 16'd0;
always @(posedge clk) begin
    hs_d <= hs;
    if (hs & ~hs_d) pw <= W_H;
    else if (pw != 16'd0) pw <= pw - 16'd1;
end

wire hs_r = (pw != 16'd0);
assign csync = ~(hs_r ^ vs);

endmodule


module csync_525i #(
    parameter integer CLK_HZ = 48_000_000
) (
    input  wire clk,
    input  wire hs,        // active high, the core's line rate (about 15.7 kHz)
    input  wire vs,        // active high
    output reg  csync,          // low during sync
    output wire odd_frame       // debug: the frame whose sequence starts half a line late
);

localparam [15:0] W_H  = (CLK_HZ / 1000) * 47 / 10000;    // 4.7 us horizontal sync / serration
localparam [15:0] W_EQ = (CLK_HZ / 1000) * 23 / 10000;    // 2.3 us equalizing pulse

initial csync = 1'b1;

reg hs_d = 1'b0, vs_d = 1'b0;
wire hs_rise = hs & ~hs_d;
wire vs_rise = vs & ~vs_d;

// line period (clk cycles between hs edges), and the half line tick
reg [15:0] cnt = 16'd0, tline = 16'd0, thalf = 16'd0;
reg        tick0 = 1'b0, tick1 = 1'b0;     // phase 0 (hs edge) and phase 0.5 of the line

// vertical sequence
reg        odd = 1'b0;
reg        armed = 1'b0;
reg        active = 1'b0;
reg  [4:0] slot = 5'd0;
reg [15:0] pw = 16'd0;

assign odd_frame = odd;

wire [15:0] w_broad = (thalf > W_H) ? (thalf - W_H) : 16'd1;

always @(posedge clk) begin
    hs_d <= hs;
    vs_d <= vs;
    tick0 <= 1'b0;
    tick1 <= 1'b0;

    // time base
    if (hs_rise) begin
        tline <= cnt + 16'd1;
        thalf <= (cnt + 16'd1) >> 1;
        cnt   <= 16'd0;
        tick0 <= 1'b1;
    end else begin
        if (cnt != 16'hFFFF) cnt <= cnt + 16'd1;
        if (cnt + 16'd1 == thalf && thalf != 16'd0) tick1 <= 1'b1;
    end

    // a new frame: the sequence starts at the next phase-0 tick (even frames) or the next
    // half-line tick (odd frames)
    if (vs_rise) begin
        odd   <= ~odd;
        armed <= 1'b1;
    end

    // pulse generator
    if (pw != 16'd0) pw <= pw - 16'd1;

    if (tick0 | tick1) begin
        if (active) begin
            // inside the sequence: every half line is one slot
            pw <= (slot < 5'd6 || slot >= 5'd12) ? W_EQ : w_broad;
            if (slot == 5'd17) active <= 1'b0;
            slot <= slot + 5'd1;
        end
        else if (armed && (odd ? tick1 : tick0)) begin
            armed  <= 1'b0;
            active <= 1'b1;
            slot   <= 5'd1;
            pw     <= W_EQ;          // slot 0 is an equalizing pulse
        end
        else if (tick0) begin
            pw <= W_H;               // ordinary horizontal sync
        end
    end

    csync <= (pw == 16'd0);
end

endmodule

// sync_norm: delivers a sync input as an active high pulse whatever its polarity (the level
// that lasts longer is the idle one). Same algorithm as the layer's sync_fix.
module sync_norm (
    input  wire clk,
    input  wire sync_in,
    output wire sync_out
);

reg pol = 1'b0;
assign sync_out = sync_in ^ pol;

reg        s1 = 1'b0, s2 = 1'b0;
reg [31:0] cnt = 32'd0;
always @(posedge clk) begin
    s1 <= sync_in;
    s2 <= s1;
    cnt <= s2 ? (cnt - 32'd1) : (cnt + 32'd1);
    if (~s2 & s1) begin
        cnt <= 32'd0;
        pol <= cnt[31];
    end
end

endmodule

`default_nettype wire
