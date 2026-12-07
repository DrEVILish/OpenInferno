// tb_ptp_strobe.v - N15: ptp_clock never loses a frame_strobe pulse. Every NCO wrap (n_sum[32]) must give exactly one
// frame_strobe a clock later, also a wrap in the clock where set_media (CLOCK_CMD=2) loads the media time. A reference
// NCO in the bench (the same accumulator on the same media_inc, independent of the DUT) predicts every wrap; set_media
// is swept over the wrap: k clocks after it (k = 0 is the coincident clock), the clock before it (held 1..3 clocks, so
// across it), at the 48 / 96 kHz increments and at increments that wrap every clock or two (set_media held across
// several wraps). Checked every clock: frame_strobe = the reference wrap a clock before; media_ts = the loaded value
// after a set_media clock, else + 1 per wrap (the load wins in the coincident clock, as before); at the end pulses ==
// wraps and the coincident clock was hit. Directed loads (48 / 96 kHz and a wrap every ~4 clocks): one set_media clock
// at wrap -1 (the clock before a wrap clock), wrap 0 (the wrap clock) and wrap +1 (the clock after it); media_ts sampled
// at successive frame_strobe pulses must run +1 per pulse, no repeat, no skip, also across each load: the first pulse
// after a load shows X (the loaded value) when the load is in the wrap clock, else X + 1 (the next wrap increments it,
// unchanged ptp_clock behaviour). Red: the pre-N15 ptp_clock.v (the else-if skips the pulse) must FAIL.
// Provenance: written for OpenProSeries (N15). Licence: GPL-3.0.
`timescale 1ns/1ps
`default_nettype none
module tb_ptp_strobe;
    reg clk = 0, rst = 1;
    always #10 clk = ~clk;
    reg  [31:0] media_inc = 32'h003EEA21, set_media_ts = 0, set_msec = 0;
    reg  [16:0] set_msub = 0;
    reg         set_media = 0;
    wire [47:0] sec; wire [29:0] ns; wire [31:0] media_ts, msec; wire [16:0] msub; wire frame_strobe; wire [77:0] ts_tx, ts_rx;
    ptp_clock dut (.clk(clk), .rst(rst), .incr(32'h14000000), .set_tod(1'b0), .set_sec(48'd0), .set_ns(30'd0), .sec(sec), .ns(ns),
        .media_inc(media_inc), .set_media(set_media), .set_media_ts(set_media_ts), .media_ts(media_ts), .frame_strobe(frame_strobe),
        .media_fs(17'd48000), .set_media_sec(set_msec), .set_media_sub(set_msub), .media_sec(msec), .media_sub(msub),
        .sfd_tx(1'b0), .sfd_rx(1'b0), .ts_tx(ts_tx), .ts_rx(ts_rx));

    // the reference NCO
    reg  [31:0] r_nco = 0;
    wire [32:0] r_sum = {1'b0, r_nco} + {1'b0, media_inc};
    wire [32:0] r_sum2 = {1'b0, r_sum[31:0]} + {1'b0, media_inc};   // the wrap a clock after the next
    integer wraps = 0, pulses = 0, coinc = 0, pre = 0, errors = 0;
    reg exp_q = 0, sm_q = 0, chk = 0;
    reg [31:0] sts_q = 0, ts_prev = 0;
    always @(posedge clk) begin
        r_nco <= rst ? 32'd0 : r_sum[31:0];
        if (!rst && r_sum[32]) wraps = wraps + 1;
        if (!rst && r_sum[32] && set_media) coinc = coinc + 1;
        exp_q <= !rst && r_sum[32];
        sm_q <= !rst && set_media; sts_q <= set_media_ts;
        chk <= !rst;
    end
    // every clock, half a clock after the edge (both sides registered on it)
    always @(negedge clk) if (chk) begin
        if (frame_strobe) pulses = pulses + 1;
        if (frame_strobe !== exp_q) begin
            errors = errors + 1;
            if (errors < 10) $display("ERROR %0t: frame_strobe %b, reference wrap %b (set_media the clock before: %b)", $time, frame_strobe, exp_q, sm_q);
        end
        if (sm_q ? media_ts !== sts_q : media_ts !== ts_prev + exp_q) begin
            errors = errors + 1;
            if (errors < 10) $display("ERROR %0t: media_ts %08x (before %08x, load %b %08x, wrap %b)", $time, media_ts, ts_prev, sm_q, sts_q, exp_q);
        end
        ts_prev = media_ts;
    end
    // the directed loads: media_ts at successive frame_strobe pulses (seq_on), the load clock re-bases the expectation
    reg seq_on = 0, seq_init = 0;
    reg [31:0] seq_want = 0;
    integer seq_n = 0, loads = 0;
    always @(negedge clk) if (chk && seq_on) begin
        if (sm_q) begin seq_want = sts_q + (exp_q ? 32'd0 : 32'd1); seq_init = 1; end
        if (frame_strobe) begin
            if (seq_init && media_ts !== seq_want) begin
                errors = errors + 1;
                if (errors < 10) $display("ERROR %0t: strobe sequence: frame_strobe shows media_ts %08x, want %08x (%0s)", $time, media_ts, seq_want,
                                          media_ts == seq_want + 1 ? "skip" : media_ts == seq_want - 1 ? "repeat" : "jump");
            end
            seq_want = media_ts + 32'd1; seq_init = 1; seq_n = seq_n + 1;
        end
    end

    // one set_media of len clocks: k clocks after the clock that wraps (k = 0: in it), or (k < 0) starting the clock before it
    task hit(input integer k, input integer len);
        integer i;
        begin
            @(negedge clk);
            if (k < 0) while (!(r_sum2[32] && !r_sum[32])) @(negedge clk);
            else begin
                while (!r_sum[32]) @(negedge clk);
                repeat (k) @(negedge clk);
            end
            set_media_ts = $random; set_msec = $random; set_msub = $random % 48000;
            set_media = 1;
            for (i = 0; i < len; i = i + 1) @(negedge clk);
            set_media = 0;
            if (k < 0) pre = pre + 1;
        end
    endtask

    // one set_media clock at wrap off (-1: the clock before a wrap clock, 0: in it, +1: the clock after it), then 3 pulses
    task load_at(input integer off);
        begin
            @(negedge clk);
            if (off < 0) while (!(r_sum2[32] && !r_sum[32])) @(negedge clk);
            else begin while (!r_sum[32]) @(negedge clk); if (off > 0) @(negedge clk); end
            set_media_ts = $random; set_msec = $random; set_msub = $random % 48000;
            set_media = 1; @(negedge clk); set_media = 0;
            repeat (3) @(posedge frame_strobe);
            loads = loads + 1;
        end
    endtask

    integer n, k, len;
    reg [31:0] incs [0:5];
    initial begin
        incs[0] = 32'h003EEA21;   // 48 kHz at 50 MHz
        incs[1] = 32'h007DD441;   // 96 kHz
        incs[2] = 32'h3EEA2100;   // a wrap every ~4 clocks
        incs[3] = 32'h80000000;   // every 2 clocks exactly
        incs[4] = 32'hC0000001;   // 3 wraps in 4 clocks
        incs[5] = 32'hFFFFFFFF;   // a wrap almost every clock
        repeat (3) @(posedge clk); rst <= 0;
        for (n = 0; n < 3; n = n + 1) begin
            @(negedge clk); media_inc = incs[n]; seq_init = 0; seq_on = 1;
            load_at(-1); load_at(0); load_at(1);
            @(negedge clk); seq_on = 0;
        end
        for (n = 0; n < 6; n = n + 1) begin
            @(negedge clk); media_inc = incs[n];
            for (len = 1; len <= 3; len = len + 1) begin
                for (k = -1; k <= 4; k = k + 1)
                    if (!(k < 0 && n == 5)) hit(k, len);      // 0xFFFFFFFF: no clock without a wrap to start before
                repeat (7) @(negedge clk);
            end
        end
        repeat (2000) @(negedge clk); #1;                   // plain running after the sweep; #1: after this negedge's pulse count
        $display("tb_ptp_strobe: %0d wraps, %0d frame_strobe pulses, %0d coincident set_media clocks, %0d starts the clock before a wrap",
                 wraps, pulses, coinc, pre);
        if (pulses != wraps) begin errors = errors + 1; $display("ERROR %0d pulses for %0d wraps", pulses, wraps); end
        if (loads != 9 || seq_n < 27) begin errors = errors + 1; $display("ERROR directed loads %0d (want 9), %0d pulses checked", loads, seq_n); end
        if (coinc < 18) begin errors = errors + 1; $display("ERROR the coincident clock was hit only %0d times", coinc); end
        if (errors == 0) $display("PASS tb_ptp_strobe: no frame_strobe lost over the set_media sweep (pulses == wraps, coincident clock included); media_ts +1 per pulse across loads at wrap -1 / 0 / +1");
        else $display("FAIL tb_ptp_strobe: %0d errors", errors);
        $finish;
    end
endmodule
`default_nettype wire
