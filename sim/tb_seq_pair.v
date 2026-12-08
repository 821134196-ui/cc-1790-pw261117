//==============================================================================
// tb_seq_pair : self-checking testbench for seq_pair
//
// Coverage:
//   T1  aligned back-to-back delivery (steady state, one pair / clock)
//   T2  A arrives early, B late
//   T3  B arrives early, A late
//   T4  A-side orphan (A missing a sequence number), automatic resync
//   T5  B-side orphan
//   T6  multiple consecutive orphans on both sides
//   T7  downstream stall: at most two entries buffered per side, third push
//       is refused, then full drainage once m_ready returns
//   T8  error detection/recovery while downstream is stalled
//   T9  throughput: 12 aligned pairs, consecutive handshakes exactly 1 clock
//   T10 staggered interleaved traffic with orphans on both sides
//==============================================================================
`timescale 1ns/1ps

module tb_seq_pair;

    localparam W_SEQ  = 4;
    localparam W_DATA = 8;
    localparam QD     = 256;          // queue depth (power of two not required)

    reg               clk;
    reg               rst;

    reg               a_valid_r, b_valid_r;
    reg  [W_SEQ-1:0]  a_seq_r,   b_seq_r;
    reg  [W_DATA-1:0] a_data_r,  b_data_r;
    wire              a_ready_w, b_ready_w;

    wire              m_valid_w;
    reg               m_ready_r;
    wire [W_SEQ-1:0]  m_seq_w;
    wire [W_DATA-1:0] m_a_w, m_b_w;

    wire              err_valid_w;
    wire              err_side_w;
    wire [W_SEQ-1:0]  err_seq_w;

    integer           failures;
    reg  [255:0]      testname;

    //---------------- driver queues ------------------------------------------
    reg [W_SEQ-1:0]   qa_s [0:QD-1];
    reg [W_DATA-1:0]  qa_d [0:QD-1];
    reg [W_SEQ-1:0]   qb_s [0:QD-1];
    reg [W_DATA-1:0]  qb_d [0:QD-1];
    integer           qa_head, qa_tail, qb_head, qb_tail;

    //---------------- actual captured events --------------------------------
    reg [W_SEQ-1:0]   ap_s  [0:QD-1];
    reg [W_DATA-1:0]  ap_ad [0:QD-1];
    reg [W_DATA-1:0]  ap_bd [0:QD-1];
    time              ap_t  [0:QD-1];
    integer           ap_cnt;

    reg               ae_side [0:QD-1];
    reg [W_SEQ-1:0]   ae_seq  [0:QD-1];
    integer           ae_cnt;

    //---------------- expected events ---------------------------------------
    reg [W_SEQ-1:0]   ep_s  [0:QD-1];
    reg [W_DATA-1:0]  ep_ad [0:QD-1];
    reg [W_DATA-1:0]  ep_bd [0:QD-1];
    integer           ep_cnt;

    reg               ee_side [0:QD-1];
    reg [W_SEQ-1:0]   ee_seq  [0:QD-1];
    integer           ee_cnt;

    //---------------- DUT ----------------------------------------------------
    seq_pair #(.W_SEQ(W_SEQ), .W_DATA(W_DATA)) dut (
        .clk      (clk),
        .rst      (rst),
        .a_valid  (a_valid_r),
        .a_ready  (a_ready_w),
        .a_seq    (a_seq_r),
        .a_data   (a_data_r),
        .b_valid  (b_valid_r),
        .b_ready  (b_ready_w),
        .b_seq    (b_seq_r),
        .b_data   (b_data_r),
        .m_valid  (m_valid_w),
        .m_ready  (m_ready_r),
        .m_seq    (m_seq_w),
        .m_a_data (m_a_w),
        .m_b_data (m_b_w),
        .err_valid(err_valid_w),
        .err_side (err_side_w),
        .err_seq  (err_seq_w)
    );

    // clock 10 ns
    initial clk = 1'b0;
    always #5 clk = ~clk;

    // watchdog
    initial begin
        #200000;
        $display("FAIL: watchdog timeout");
        $fatal(1);
    end

    //---------------- drivers (blocking, negedge) ----------------------------
    // drv_en=0 bypasses the queue driver so a test can drive the interface
    // directly (used to probe explicit push refusal on a full buffer).
    reg a_drv_en, b_drv_en;
    initial begin
        a_valid_r = 1'b0; a_seq_r = 0; a_data_r = 0; a_drv_en = 1'b1;
        forever @(negedge clk) begin
            if (rst) begin
                a_valid_r = 1'b0; a_drv_en = 1'b1;
            end else if (a_drv_en) begin
                if (a_valid_r && a_ready_w) a_valid_r = 1'b0;
                if (!a_valid_r && (qa_head != qa_tail)) begin
                    a_valid_r = 1'b1;
                    a_seq_r   = qa_s[qa_head];
                    a_data_r  = qa_d[qa_head];
                    qa_head   = qa_head + 1;
                end
            end
        end
    end

    initial begin
        b_valid_r = 1'b0; b_seq_r = 0; b_data_r = 0; b_drv_en = 1'b1;
        forever @(negedge clk) begin
            if (rst) begin
                b_valid_r = 1'b0; b_drv_en = 1'b1;
            end else if (b_drv_en) begin
                if (b_valid_r && b_ready_w) b_valid_r = 1'b0;
                if (!b_valid_r && (qb_head != qb_tail)) begin
                    b_valid_r = 1'b1;
                    b_seq_r   = qb_s[qb_head];
                    b_data_r  = qb_d[qb_head];
                    qb_head   = qb_head + 1;
                end
            end
        end
    end

    //---------------- monitors (posedge) -------------------------------------
    integer mon_i;
    always @(posedge clk) begin
        if (!rst && m_valid_w && m_ready_r) begin
            ap_s[ap_cnt]  = m_seq_w;
            ap_ad[ap_cnt] = m_a_w;
            ap_bd[ap_cnt] = m_b_w;
            ap_t[ap_cnt]  = $time;
            ap_cnt        = ap_cnt + 1;
        end
    end

    always @(posedge clk) begin
        if (!rst && err_valid_w) begin
            ae_side[ae_cnt] = err_side_w;
            ae_seq[ae_cnt]  = err_seq_w;
            ae_cnt          = ae_cnt + 1;
        end
    end

    //---------------- tasks --------------------------------------------------
    task put_a;
        input [W_SEQ-1:0]  s;
        input [W_DATA-1:0] d;
        begin
            qa_s[qa_tail] = s; qa_d[qa_tail] = d; qa_tail = qa_tail + 1;
        end
    endtask

    task put_b;
        input [W_SEQ-1:0]  s;
        input [W_DATA-1:0] d;
        begin
            qb_s[qb_tail] = s; qb_d[qb_tail] = d; qb_tail = qb_tail + 1;
        end
    endtask

    task exp_pair;
        input [W_SEQ-1:0]  s;
        input [W_DATA-1:0] ad;
        input [W_DATA-1:0] bd;
        begin
            ep_s[ep_cnt] = s; ep_ad[ep_cnt] = ad; ep_bd[ep_cnt] = bd;
            ep_cnt = ep_cnt + 1;
        end
    endtask

    task exp_err;
        input               side;
        input [W_SEQ-1:0]   s;
        begin
            ee_side[ee_cnt] = side; ee_seq[ee_cnt] = s; ee_cnt = ee_cnt + 1;
        end
    endtask

    `define EXPECT(cond, msg) \
        if (!(cond)) begin \
            $display("FAIL [%0t] %0s: %s", $time, testname, msg); \
            failures = failures + 1; \
        end

    task do_reset;
        integer k;
        begin
            testname  = "reset";
            rst       = 1'b1;
            m_ready_r = 1'b1;
            repeat (3) @(posedge clk);
            rst       = 1'b0;
            @(posedge clk);
            qa_head = 0; qa_tail = 0; qb_head = 0; qb_tail = 0;
            ap_cnt  = 0; ae_cnt  = 0; ep_cnt  = 0; ee_cnt  = 0;
            for (k = 0; k < QD; k = k + 1) begin
                ae_side[k] = 1'b0; ee_side[k] = 1'b0;
            end
        end
    endtask

    task wait_idle;
        begin
            fork: idle_guard
                begin
                    wait (qa_head == qa_tail && qb_head == qb_tail &&
                          a_valid_r === 1'b0 && b_valid_r === 1'b0);
                    disable idle_guard;
                end
                begin
                    repeat (2000) @(posedge clk);
                    `ifdef GATE_SIM
                    $display("FAIL wait_idle timeout: qa(%0d/%0d) qb(%0d/%0d) av=%b bv=%b",
                             qa_head, qa_tail, qb_head, qb_tail,
                             a_valid_r, b_valid_r);
                    `else
                    $display("FAIL wait_idle timeout: qa(%0d/%0d) qb(%0d/%0d) av=%b bv=%b ah_v=%b ah_s=%0d bh_v=%b bh_s=%0d",
                             qa_head, qa_tail, qb_head, qb_tail,
                             a_valid_r, b_valid_r,
                             dut.u_buf_a.work_v, dut.u_buf_a.work_s,
                             dut.u_buf_b.work_v, dut.u_buf_b.work_s);
                    `endif
                    $fatal(1);
                end
            join
            @(posedge clk);
            @(posedge clk);
        end
    endtask

    task check_events;
        integer k;
        begin
            if (ap_cnt != ep_cnt) begin
                $display("FAIL [%0t] %0s: pair count got %0d expected %0d",
                         $time, testname, ap_cnt, ep_cnt);
                failures = failures + 1;
            end
            if (ae_cnt != ee_cnt) begin
                $display("FAIL [%0t] %0s: error count got %0d expected %0d",
                         $time, testname, ae_cnt, ee_cnt);
                failures = failures + 1;
            end
            for (k = 0; k < ap_cnt && k < ep_cnt; k = k + 1) begin
                if (ap_s[k] !== ep_s[k] || ap_ad[k] !== ep_ad[k] ||
                    ap_bd[k] !== ep_bd[k]) begin
                    $display("FAIL [%0t] %0s: pair[%0d] got (s=%0d a=%0d b=%0d) expect (s=%0d a=%0d b=%0d)",
                             $time, testname, k, ap_s[k], ap_ad[k], ap_bd[k],
                             ep_s[k], ep_ad[k], ep_bd[k]);
                    failures = failures + 1;
                end
            end
            for (k = 0; k < ae_cnt && k < ee_cnt; k = k + 1) begin
                if (ae_side[k] !== ee_side[k] || ae_seq[k] !== ee_seq[k]) begin
                    $display("FAIL [%0t] %0s: err[%0d] got (side=%0d seq=%0d) expect (side=%0d seq=%0d)",
                             $time, testname, k, ae_side[k], ae_seq[k],
                             ee_side[k], ee_seq[k]);
                    failures = failures + 1;
                end
            end
            if (ap_cnt == ep_cnt && ae_cnt == ee_cnt)
                $display("PASS %0s: %0d pairs, %0d errors",
                         testname, ep_cnt, ee_cnt);
            ap_cnt = 0; ae_cnt = 0; ep_cnt = 0; ee_cnt = 0;
        end
    endtask

    task check_backtoback;
        integer k;
        begin
            for (k = 1; k < ap_cnt; k = k + 1) begin
                if (ap_t[k] - ap_t[k-1] != 10) begin
                    $display("FAIL %0s: pair[%0d] gap %0t ns, expected 10 ns",
                             testname, k, ap_t[k] - ap_t[k-1]);
                    failures = failures + 1;
                end
            end
        end
    endtask

    //---------------- stimulus ----------------------------------------------
    reg [W_SEQ-1:0]  is;
    reg [W_DATA-1:0] id_a, id_b;
    integer i, to;
    initial begin
        $dumpfile("sim/wave.vcd");
        $dumpvars(0, tb_seq_pair);

        failures = 0;

        //---- T1: aligned steady state -------------------------------------
        do_reset;
        $display("--- start T1"); testname = "T1 aligned steady";
        for (i = 1; i <= 6; i = i + 1) begin
            is   = i;
            id_a = 100 + i;
            id_b = 200 + i;
            put_a(is, id_a);
            put_b(is, id_b);
            exp_pair(is, id_a, id_b);
        end
        wait_idle;
        check_backtoback;
        check_events;

        //---- T2: A early, B late ------------------------------------------
        do_reset;
        $display("--- start T2"); testname = "T2 A early B late";
        put_a(1, 11); put_a(2, 12);
        repeat (4) @(posedge clk);
        put_b(1, 21); put_b(2, 22);
        exp_pair(1, 11, 21); exp_pair(2, 12, 22);
        wait_idle;
        check_events;

        //---- T3: B early, A late ------------------------------------------
        do_reset;
        $display("--- start T3"); testname = "T3 B early A late";
        put_b(1, 31); put_b(2, 32);
        repeat (4) @(posedge clk);
        put_a(1, 41); put_a(2, 42);
        exp_pair(1, 41, 31); exp_pair(2, 42, 32);
        wait_idle;
        check_events;

        //---- T4: A orphan (A skips seq 4), streams re-align at seq 5 ------
        do_reset;
        $display("--- start T4"); testname = "T4 A orphan";
        put_a(1, 11); put_a(2, 12); put_a(3, 13); put_a(5, 15);
        put_b(2, 22); put_b(3, 23); put_b(4, 24); put_b(5, 25);
        exp_err(0, 1);
        exp_pair(2, 12, 22); exp_pair(3, 13, 23);
        exp_err(1, 4);
        exp_pair(5, 15, 25);
        wait_idle;
        check_events;
        `ifndef GATE_SIM
        `EXPECT(dut.u_buf_a.work_v === 1'b0 && dut.u_buf_b.work_v === 1'b0,
                "T4 both buffers drained after resync")
        `endif

        //---- T5: B orphan (B skips seq 4), streams re-align at seq 5 ------
        do_reset;
        $display("--- start T5"); testname = "T5 B orphan";
        put_b(1, 21); put_b(2, 22); put_b(3, 23); put_b(5, 25);
        put_a(2, 12); put_a(3, 13); put_a(4, 14); put_a(5, 15);
        exp_err(1, 1);
        exp_pair(2, 12, 22); exp_pair(3, 13, 23);
        exp_err(0, 4);
        exp_pair(5, 15, 25);
        wait_idle;
        check_events;

        //---- T6: multiple orphans on both sides ---------------------------
        // A: 1 2 3 6 7 8   B: 3 4 5 7 8
        // drops: A1 A2, B4 B5, A6 ; pairs: 3, 7, 8 ; fully re-aligned
        do_reset;
        $display("--- start T6"); testname = "T6 multi orphan resync";
        put_a(1, 1); put_a(2, 2); put_a(3, 3); put_a(6, 6); put_a(7, 7); put_a(8, 8);
        put_b(3, 30); put_b(4, 40); put_b(5, 50); put_b(7, 70); put_b(8, 80);
        exp_err(0, 1); exp_err(0, 2);
        exp_pair(3, 3, 30);
        exp_err(1, 4); exp_err(1, 5); exp_err(0, 6);
        exp_pair(7, 7, 70); exp_pair(8, 8, 80);
        wait_idle;
        check_events;

        //---- T7: downstream stall, 2-deep buffering limit -----------------
        do_reset;
        $display("--- start T7"); testname = "T7 backpressure depth";
        m_ready_r = 1'b0;
        // let the queue driver fill both buffers (seq1, seq2 per side)
        put_a(1, 11); put_a(2, 12);
        put_b(1, 21); put_b(2, 22);
        to = 0;
        while ((a_ready_w !== 1'b0 || b_ready_w !== 1'b0) && to < 50) begin
            @(posedge clk); to = to + 1;
        end
        `EXPECT(to < 50, "T7 both buffers should become full")
        `EXPECT(a_ready_w === 1'b0 && b_ready_w === 1'b0,
                "T7 ready must be low when full")
        `ifndef GATE_SIM
        `EXPECT(dut.u_buf_a.work_v === 1'b1 && dut.u_buf_a.work_s === 4'd1,
                "T7 A work entry should be seq1")
        `EXPECT(dut.u_buf_a.skid_v === 1'b1 && dut.u_buf_a.skid_s === 4'd2,
                "T7 A skid entry should be seq2 (2 deep)")
        `EXPECT(dut.u_buf_b.work_s === 4'd1 && dut.u_buf_b.skid_s === 4'd2,
                "T7 B buffer should hold seq1,seq2")
        `endif

        // explicit third push on the interface, with canary payloads:
        // because ready is low this transaction MUST NOT enter the buffer
        a_drv_en = 1'b0; b_drv_en = 1'b0;
        @(negedge clk);
        a_valid_r = 1'b1; a_seq_r = 4'd3; a_data_r = 8'd77;
        b_valid_r = 1'b1; b_seq_r = 4'd3; b_data_r = 8'd88;
        repeat (4) @(posedge clk);
        `EXPECT(a_valid_r === 1'b1 && a_ready_w === 1'b0 &&
                a_seq_r === 4'd3 && a_data_r === 8'd77,
                "T7 third A push refused on interface, must remain stable")
        `EXPECT(b_valid_r === 1'b1 && b_ready_w === 1'b0 &&
                b_seq_r === 4'd3 && b_data_r === 8'd88,
                "T7 third B push refused on interface, must remain stable")
        `ifndef GATE_SIM
        `EXPECT(dut.u_buf_a.work_s === 4'd1 && dut.u_buf_a.skid_s === 4'd2 &&
                dut.u_buf_b.work_s === 4'd1 && dut.u_buf_b.skid_s === 4'd2,
                "T7 buffered contents unchanged under refused push")
        `endif
        `EXPECT(ae_cnt === 0, "T7 no orphans while aligned and stalled")
        // withdraw the refused transaction and return control to the queue driver
        @(negedge clk);
        a_valid_r = 1'b0; b_valid_r = 1'b0;
        a_drv_en = 1'b1; b_drv_en = 1'b1;

        // release: the real seq3/seq4 traffic drains in order behind seq1/seq2
        m_ready_r = 1'b1;
        put_a(3, 13); put_b(3, 23); put_a(4, 14); put_b(4, 24);
        exp_pair(1, 11, 21); exp_pair(2, 12, 22);
        exp_pair(3, 13, 23); exp_pair(4, 14, 24);
        wait_idle;
        check_events;

        //---- T8: error recovery while stalled -----------------------------
        do_reset;
        $display("--- start T8"); testname = "T8 error recovery under stall";
        m_ready_r = 1'b0;
        put_a(1, 11); put_a(2, 12);
        put_b(2, 22); put_b(3, 23);
        repeat (6) @(posedge clk);
        `EXPECT(ae_cnt === 1 && ae_side[0] === 1'b0 && ae_seq[0] === 4'd1,
                "T8 A1 must be dropped as orphan while downstream stalled")
        `EXPECT(m_valid_w === 1'b1 && m_seq_w === 4'd2,
                "T8 pair seq2 aligned and held while stalled")
        m_ready_r = 1'b1;
        put_a(3, 13); put_b(4, 24); put_a(4, 14);
        exp_err(0, 1);
        exp_pair(2, 12, 22); exp_pair(3, 13, 23); exp_pair(4, 14, 24);
        wait_idle;
        check_events;

        //---- T9: throughput, 12 aligned pairs back-to-back ----------------
        do_reset;
        $display("--- start T9"); testname = "T9 throughput one pair per clock";
        for (i = 1; i <= 12; i = i + 1) begin
            is   = i;
            id_a = 50 + i;
            id_b = 90 + i;
            put_a(is, id_a);
            put_b(is, id_b);
            exp_pair(is, id_a, id_b);
        end
        wait_idle;
        check_backtoback;
        check_events;

        //---- T10: staggered interleaved traffic, orphans both sides -------
        // A: 10 11 13 14 15   B: 10 12 13 15
        // pair 10; drop A11; drop B12; pair 13; drop A14; pair 15
        do_reset;
        $display("--- start T10"); testname = "T10 staggered mixed";
        put_a(10, 110);
        repeat (2) @(posedge clk);
        put_b(10, 210); put_a(11, 111);
        repeat (2) @(posedge clk);
        put_b(12, 212); put_a(13, 113);
        repeat (2) @(posedge clk);
        put_b(13, 213); put_a(14, 114); put_b(15, 215);
        put_a(15, 115);
        exp_pair(10, 110, 210);
        exp_err(0, 11); exp_err(1, 12);
        exp_pair(13, 113, 213);
        exp_err(0, 14);
        exp_pair(15, 115, 215);
        wait_idle;
        check_events;

        //---- summary -------------------------------------------------------
        if (failures == 0) begin
            $display("ALL TESTS PASSED");
            $finish;
        end else begin
            $display("TESTS FAILED: %0d failure(s)", failures);
            $fatal(1);
        end
    end

endmodule
