`timescale 1ns/1ps
//==============================================================================
// side_buffer2 : 2-deep input buffer (working register + skid register)
//
// Holds at most two transactions. in_ready is low exactly when the buffer is
// full. A pop removes the head (working) entry; if the skid slot is occupied it
// shifts into the working slot in the same cycle, and a newly pushed entry may
// take the freed skid slot in that same cycle (allows back-to-back operation).
//
// All storage is edge-triggered flip-flops; there is no combinational state.
//==============================================================================
module side_buffer2 #(
    parameter W_SEQ  = 4,
    parameter W_DATA = 8
) (
    input  wire              clk,
    input  wire              rst,          // synchronous, active high

    // upstream stream
    input  wire              in_valid,
    output wire              in_ready,
    input  wire [W_SEQ-1:0]  in_seq,
    input  wire [W_DATA-1:0] in_data,

    // head (oldest buffered entry)
    output wire              head_valid,
    output wire [W_SEQ-1:0]  head_seq,
    output wire [W_DATA-1:0] head_data,

    // remove the head entry
    input  wire              pop
);

    reg              work_v, skid_v;
    reg [W_SEQ-1:0]  work_s, skid_s;
    reg [W_DATA-1:0] work_d, skid_d;

    wire push = in_valid & in_ready;
    assign in_ready   = ~skid_v;          // full once the skid slot is occupied
    assign head_valid = work_v;
    assign head_seq   = work_s;
    assign head_data  = work_d;

    always @(posedge clk) begin
        if (rst) begin
            work_v  <= 1'b0;
            skid_v  <= 1'b0;
            work_s  <= {W_SEQ{1'b0}};
            skid_s  <= {W_SEQ{1'b0}};
            work_d  <= {W_DATA{1'b0}};
            skid_d  <= {W_DATA{1'b0}};
        end else if (pop) begin
            if (skid_v) begin
                // skid shifts into the working slot; a push reuses the skid slot
                work_v <= 1'b1;
                work_s <= skid_s;
                work_d <= skid_d;
                if (push) begin
                    skid_v <= 1'b1;
                    skid_s <= in_seq;
                    skid_d <= in_data;
                end else begin
                    skid_v <= 1'b0;
                    skid_s <= {W_SEQ{1'b0}};
                    skid_d <= {W_DATA{1'b0}};
                end
            end else if (push) begin
                // working slot vacated and no skid: the pushed entry is the
                // new head straight away, the skid slot stays empty
                work_v <= 1'b1;
                work_s <= in_seq;
                work_d <= in_data;
                skid_v <= 1'b0;
                skid_s <= {W_SEQ{1'b0}};
                skid_d <= {W_DATA{1'b0}};
            end else begin
                work_v <= 1'b0;
                work_s <= {W_SEQ{1'b0}};
                work_d <= {W_DATA{1'b0}};
                skid_v <= 1'b0;
                skid_s <= {W_SEQ{1'b0}};
                skid_d <= {W_DATA{1'b0}};
            end
        end else if (!work_v && push) begin
            // empty buffer: new entry goes straight into the working slot
            work_v <= 1'b1;
            work_s <= in_seq;
            work_d <= in_data;
        end else if (push) begin
            // working slot occupied: new entry goes to the skid slot
            skid_v <= 1'b1;
            skid_s <= in_seq;
            skid_d <= in_data;
        end
        // otherwise: hold every register (inferred flip-flops, never latches)
    end

endmodule
