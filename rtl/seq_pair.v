`timescale 1ns/1ps
//==============================================================================
// seq_pair : pointwise (same-sequence) pairing / delivery unit
//
// Two input streams A and B, each carrying a strictly increasing sequence
// number with no wraparound (acceptance guarantee of the test stimulus).
// Transactions with equal sequence numbers are paired and delivered together.
// One side is allowed to arrive early: its entries wait (up to two per side)
// inside the input buffers.
//
// Adjacent-sequence misalignment: when both buffers hold a head and the
// sequence numbers differ, the entry with the smaller sequence number has no
// partner and is dropped as an "orphan". err_valid pulses for every dropped
// entry (err_side=0 for A, 1 for B) and pairing resumes automatically once the
// heads line up again. Error recovery proceeds even while the downstream is
// stalled.
//
// Throughput: in the aligned steady state one pair is delivered per clock.
// Buffering: at most two outstanding transactions per side when m_ready is low.
//
// Every state element is an edge-triggered flip-flop (the two side buffers);
// all other signals are continuous assignments, so the design contains no
// combinational latches.
//==============================================================================
module seq_pair #(
    parameter W_SEQ  = 4,
    parameter W_DATA = 8
) (
    input  wire              clk,
    input  wire              rst,          // synchronous, active high

    // stream A
    input  wire              a_valid,
    output wire              a_ready,
    input  wire [W_SEQ-1:0]  a_seq,
    input  wire [W_DATA-1:0] a_data,

    // stream B
    input  wire              b_valid,
    output wire              b_ready,
    input  wire [W_SEQ-1:0]  b_seq,
    input  wire [W_DATA-1:0] b_data,

    // paired output (valid/ready handshake)
    output wire              m_valid,
    input  wire              m_ready,
    output wire [W_SEQ-1:0]  m_seq,
    output wire [W_DATA-1:0] m_a_data,
    output wire [W_DATA-1:0] m_b_data,

    // error reporting: one pulse per dropped orphan entry
    output reg               err_valid,
    output reg               err_side,    // 0 = orphan from A, 1 = orphan from B
    output reg  [W_SEQ-1:0]  err_seq
);

    // buffer heads -----------------------------------------------------------
    wire              ah_v, bh_v;
    wire [W_SEQ-1:0]  ah_s, bh_s;
    wire [W_DATA-1:0] ah_d, bh_d;

    wire              pop_a, pop_b;

    side_buffer2 #(.W_SEQ(W_SEQ), .W_DATA(W_DATA)) u_buf_a (
        .clk       (clk),
        .rst       (rst),
        .in_valid  (a_valid),
        .in_ready  (a_ready),
        .in_seq    (a_seq),
        .in_data   (a_data),
        .head_valid(ah_v),
        .head_seq  (ah_s),
        .head_data (ah_d),
        .pop       (pop_a)
    );

    side_buffer2 #(.W_SEQ(W_SEQ), .W_DATA(W_DATA)) u_buf_b (
        .clk       (clk),
        .rst       (rst),
        .in_valid  (b_valid),
        .in_ready  (b_ready),
        .in_seq    (b_seq),
        .in_data  (b_data),
        .head_valid(bh_v),
        .head_seq  (bh_s),
        .head_data (bh_d),
        .pop       (pop_b)
    );

    // matcher (pure combinational) ------------------------------------------
    // Both heads present: either they match (deliver, subject to downstream
    // readiness) or they are misaligned (drop the smaller sequence number).
    wire both_present = ah_v & bh_v;
    wire seq_equal    = (ah_s == bh_s);
    wire a_is_orphan  = (ah_s <  bh_s);   // strict increase, no wraparound

    wire do_pair      = both_present &   seq_equal & m_ready;
    wire do_misalign  = both_present & (~seq_equal);

    assign m_valid   = both_present & seq_equal;
    assign m_seq     = ah_s;
    assign m_a_data  = ah_d;
    assign m_b_data  = bh_d;

    assign pop_a = do_pair | (do_misalign &  a_is_orphan);
    assign pop_b = do_pair | (do_misalign & ~a_is_orphan);

    // error register (purely synchronous, fully assigned every branch) -------
    always @(posedge clk) begin
        if (rst) begin
            err_valid <= 1'b0;
            err_side  <= 1'b0;
            err_seq   <= {W_SEQ{1'b0}};
        end else if (do_misalign) begin
            err_valid <= 1'b1;
            err_side  <= ~a_is_orphan;                 // 0: A orphan, 1: B orphan
            err_seq   <= a_is_orphan ? ah_s : bh_s;
        end else begin
            err_valid <= 1'b0;
            err_side  <= 1'b0;
            err_seq   <= {W_SEQ{1'b0}};
        end
    end

endmodule
