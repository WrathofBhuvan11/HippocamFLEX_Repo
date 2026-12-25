`timescale 1ns/1ps
// tb_sleep_replay: sleep replay through the AXI-Stream wrapper (rtl_v2).
// A small model of the memories predicts every reply. The receiver pauses at
// random, as the DMA does while it is re-armed between packets.
//
// T1  example of the report: Red 12, Green 1, Blue 3, forward: 16 replays
// T2  the same in reverse
// T3  awake recalls give the same answers before and after sleep
// T4  no rewards: "sleep done" with 0 replays
// T5  corner cases: gap, steps that start at 1, rewarded context without a
//     sequence, one event only
// T6  a sequence of 64 events, steps 0 to 63, both directions
// T7  commands sent during sleep: status answered, recall and reward wait
// T8  random sequences in all 16 contexts, both directions

module tb_sleep_replay;

    localparam NE = 64, NC = 16;

    logic clk = 0, rst_n = 0;
    always #4 clk = ~clk;                 // 125 MHz

    logic [31:0] s_tdata = 0, m_tdata;
    logic [3:0]  s_tkeep = 4'hF, m_tkeep;
    logic        s_tvalid = 0, s_tready, s_tlast = 0;
    logic        m_tvalid, m_tready = 1, m_tlast, irq;

    hippocampex_axis_wrapper dut (
        .axi_aclk(clk), .axi_aresetn(rst_n), .sw_rst_n(1'b1),
        .s_axis_tdata(s_tdata), .s_axis_tkeep(s_tkeep), .s_axis_tvalid(s_tvalid),
        .s_axis_tready(s_tready), .s_axis_tlast(s_tlast),
        .m_axis_tdata(m_tdata), .m_axis_tkeep(m_tkeep), .m_axis_tvalid(m_tvalid),
        .m_axis_tready(m_tready), .m_axis_tlast(m_tlast),
        .irq_result_ready(irq));

    int pass = 0, fail = 0;
    function automatic void check(input bit ok, input string what);
        if (ok) pass++;
        else begin fail++; $display("    [FAIL] %s", what); end
    endfunction

    // ---------------------------------------------------------------- receiver
    typedef logic [31:0] pkt_t [$];
    logic [32:0] fifo [4096];             // {last, data}
    int   wr_ptr = 0, rd_ptr = 0, pkts = 0;
    int   pause_pct = 0;
    logic [31:0] hold_data; logic hold_last, holding = 0;

    always @(posedge clk) begin
        if (holding && !(m_tvalid && m_tdata === hold_data && m_tlast === hold_last))
            check(0, "beat changed while the receiver paused");
        holding   <= m_tvalid && !m_tready;
        hold_data <= m_tdata;
        hold_last <= m_tlast;
        if (m_tvalid && m_tready) begin
            fifo[wr_ptr % 4096] = {m_tlast, m_tdata};
            wr_ptr++;
            if (m_tlast) pkts++;
        end
        m_tready <= #1 ($urandom_range(99) >= pause_pct);
    end

    task automatic get_pkt(output pkt_t p, input int timeout = 200000);
        int t = 0;
        bit last = 0;
        p = {};
        while (pkts == 0 && t < timeout) begin @(posedge clk); t++; end
        if (pkts == 0) begin check(0, "timeout waiting for a reply"); return; end
        while (!last) begin
            p.push_back(fifo[rd_ptr % 4096][31:0]);
            last = fifo[rd_ptr % 4096][32];
            rd_ptr++;
        end
        pkts--;
    endtask

    // ------------------------------------------------------------------ sender
    task automatic beat(input logic [31:0] d, input logic last);
        s_tdata <= #1 d; s_tlast <= #1 last; s_tvalid <= #1 1;
        do @(posedge clk); while (!s_tready);
        s_tvalid <= #1 0; s_tlast <= #1 0;
    endtask

    task automatic ack(input int op);
        pkt_t p; get_pkt(p);
        check(p.size() == 1 && p[0] === {8'hC1, 20'd0, 4'(op)}, $sformatf("ACK for command %0d", op));
    endtask

    // ------------------------------------------- memories: DUT and model in step
    logic [127:0] ev_hv [NE], cx_hv [NC];
    bit           link [NE][NE], gate [NE][NC];
    int           step [NE][NC], rew [NE][NC];

    task automatic wr_link(input int a, b, input bit v);
        beat({4'h3, 7'd0, 7'(a), 7'(b), 6'd0, v}, 1); ack(3); link[a][b] = v;
    endtask
    task automatic wr_gate(input int e, c, input bit v);
        beat({4'h4, 7'd0, 7'(e), 7'(c), 6'd0, v}, 1); ack(4); gate[e][c] = v;
    endtask
    task automatic wr_step(input int e, c, s);
        beat({4'h5, 7'd0, 7'(e), 7'(c), 1'b0, 6'(s)}, 1); ack(5); step[e][c] = s;
    endtask
    task automatic wr_rew(input int e, c, r);
        beat({4'h8, 7'd0, 7'(e), 7'(c), 3'd0, 4'(r)}, 1); ack(8); rew[e][c] = r;
    endtask

    // store events e[0], e[1], ... in context c with steps first, first+1, ...
    task automatic store(input int c, input int e [$], input int first = 0);
        foreach (e[i]) begin
            wr_gate(e[i], c, 1);
            wr_step(e[i], c, first + i);
            if (i > 0) wr_link(e[i-1], e[i], 1);
        end
    endtask

    task automatic reset_all();
        rst_n = 0; repeat (5) @(posedge clk); #1 rst_n = 1; repeat (3) @(posedge clk);
        wr_ptr = 0; rd_ptr = 0; pkts = 0; holding = 0;
        foreach (link[i,j]) link[i][j] = 0;
        foreach (gate[i,j]) begin gate[i][j] = 0; step[i][j] = 0; rew[i][j] = 0; end
    endtask

    task automatic store_hvs();
        for (int c = 0; c < NC; c++) begin
            cx_hv[c] = {$urandom, $urandom, $urandom, $urandom};
            beat({4'h1, 28'(c)}, 0);
            for (int k = 0; k < 4; k++) beat(cx_hv[c][32*k +: 32], k == 3);
            ack(1);
        end
        for (int e = 0; e < NE; e++) begin
            ev_hv[e] = {$urandom, $urandom, $urandom, $urandom};
            beat({4'h2, 28'(e)}, 0);
            for (int k = 0; k < 4; k++) beat(ev_hv[e][32*k +: 32], k == 3);
            ack(2);
        end
    endtask

    // ------------------------------------------------------------------- model
    function automatic int find_step(input int c, s);
        for (int e = 0; e < NE; e++) if (gate[e][c] && step[e][c] == s) return e;
        return -1;
    endfunction

    function automatic void model_chain(input int c, input bit rev, output int q [$]);
        int s = -1, e;
        q = {};
        for (int i = 0; i < NE; i++)
            if (gate[i][c] && (s < 0 || (rev ? step[i][c] > s : step[i][c] < s))) s = step[i][c];
        if (s < 0) return;
        e = find_step(c, s);
        while (e >= 0) begin
            q.push_back(e);
            s = rev ? s - 1 : s + 1;
            e = find_step(c, s);
        end
    endfunction

    task automatic run_sleep(input bit rev, input string name, output int sent, output longint clocks);
        int left [NC], c, q [$], n;
        pkt_t p; longint t0; int f0 = fail; string s;
        sent = 0;
        for (c = 0; c < NC; c++) begin
            left[c] = 0;
            for (int e = 0; e < NE; e++) if (rew[e][c] > left[c]) left[c] = rew[e][c];
        end
        beat({4'h9, 27'd0, rev}, 1);
        t0 = $time;
        forever begin
            c = 0;
            for (int k = 1; k < NC; k++) if (left[k] > left[c]) c = k;
            if (left[c] == 0) break;
            model_chain(c, rev, q);
            if (q.size() == 0) begin left[c] = 0; continue; end
            left[c]--; sent++;
            get_pkt(p);
            n = q.size();
            check(p.size() == 1 + (n+3)/4, $sformatf("%s replay %0d: %0d beats", name, sent, p.size()));
            if (p.size() == 0) return;
            check(p[0] === {rev ? 8'hD3 : 8'hD1, 7'(c), 7'(n), 6'd0, 4'(left[c])},
                  $sformatf("%s replay %0d: header %08h, expected ctx %0d count %0d left %0d", name, sent, p[0], c, n, left[c]));
            for (int i = 0; i < 4*(p.size()-1); i++)
                check(p[1+i/4][8*(i%4) +: 8] === (i < n ? 8'(q[i]) : 8'hFF), $sformatf("%s replay %0d: event %0d", name, sent, i));
            if (sent <= 16 && n <= 8) begin
                s = ""; foreach (q[i]) s = {s, $sformatf(" %0d", p[1+i/4][8*(i%4) +: 8])};
                $display("    replay %2d: context %0d, events%s, left %0d", sent, p[0][23:17], s, p[0][3:0]);
            end
        end
        get_pkt(p);
        clocks = ($time - t0) / 8;
        check(p.size() == 1 && p[0] === {8'hD2, 8'd0, 16'(sent)}, $sformatf("%s: sleep done with %0d replays", name, sent));
        $display("  %s: %0d replays, %0d clocks, %s", name, sent, clocks, fail == f0 ? "ok" : "FAILED");
    endtask

    task automatic send_recall(input int e, c);
        beat({4'h6, 28'd0}, 0);
        for (int k = 0; k < 4; k++) beat(cx_hv[c][32*k +: 32], 0);
        for (int k = 0; k < 4; k++) beat(ev_hv[e][32*k +: 32], k == 3);
    endtask

    task automatic check_recall(input int e, c, input string name);
        pkt_t p; int n1, n2; logic [7:0] v;
        get_pkt(p);
        check(p.size() == 35 && p[0][31:24] === 8'hA1, {name, ": recall reply"});
        if (p.size() != 35) return;
        check(p[0][23:17] == c && p[0][16:10] == e, {name, ": context and event recognised"});
        n1 = find_step(c, step[e][c] + 1); n2 = find_step(c, step[e][c] + 2);
        for (int i = 0; i < NE; i++) begin
            v = p[1+i/4][8*(i%4) +: 8];
            check(v === (i == e ? 8'h40 : i == n1 ? 8'h80 : i == n2 ? 8'hC0 : 8'h00), $sformatf("%s: tag of event %0d is %02h", name, i, v));
        end
    endtask

    // ------------------------------------------------------------------- tests
    int     n, q [$], order [NE];
    longint t;
    pkt_t   p;
    bit     saw_ack, saw_recall;
    int     groups = 7;                    // +G=1: T1-T5, 2: T6-T7, 4: T8

    task automatic store_example();
        store(0, '{0, 1, 2});              // Red   A B C
        store(1, '{1});                    // Green B
        store(2, '{0, 1, 2, 3});           // Blue  A B C D
        wr_rew(0, 0, 12); wr_rew(1, 1, 1); wr_rew(2, 2, 3); wr_rew(3, 2, 1);
    endtask

    initial begin
        void'($value$plusargs("G=%d", groups));
        if (groups & 1) begin
        $display("T1 example, forward");
        reset_all(); store_hvs(); store_example();
        run_sleep(0, "forward", n, t);
        check(n == 16, "16 replays");

        $display("T2 example, reverse, receiver pauses");
        pause_pct = 60;
        run_sleep(1, "reverse", n, t);
        check(n == 16, "16 replays");

        $display("T3 awake recalls around a sleep");
        for (int k = 0; k < 2; k++) begin
            send_recall(0, 0); check_recall(0, 0, "Red A");
            send_recall(1, 2); check_recall(1, 2, "Blue B");
            send_recall(1, 1); check_recall(1, 1, "Green B");
            if (k == 0) run_sleep(0, "between", n, t);
        end

        $display("T4 no rewards");
        wr_rew(0, 0, 0); wr_rew(1, 1, 0); wr_rew(2, 2, 0); wr_rew(3, 2, 0);
        run_sleep(0, "no rewards", n, t);
        check(n == 0, "0 replays");

        $display("T5 corner cases");
        reset_all();
        store(3, '{10, 11, 12});                                  // then a gap: step 3 is missing
        wr_gate(13, 3, 1); wr_step(13, 3, 4); wr_link(12, 13, 1); wr_rew(10, 3, 2);
        store(4, '{20, 21, 22}, 1);        wr_rew(21, 4, 3);      // steps 1, 2, 3
        wr_rew(30, 5, 15);                                        // rewarded, nothing stored
        store(6, '{40}, 63);               wr_rew(40, 6, 1);      // one event at the last step
        run_sleep(0, "corners forward", n, t);
        check(n == 6, "2 + 3 + 0 + 1 replays");
        run_sleep(1, "corners reverse", n, t);

        end

        if (groups & 2) begin
        $display("T6 64 events");
        reset_all();
        for (int i = 0; i < NE; i++) order[i] = i;
        order.shuffle();
        q = {}; for (int i = 0; i < NE; i++) q.push_back(order[i]);
        store(15, q); wr_rew(order[9], 15, 2);
        run_sleep(0, "64 forward", n, t);
        run_sleep(1, "64 reverse", n, t);

        $display("T7 commands during sleep");
        reset_all(); store_hvs(); store_example();
        pause_pct = 0;
        beat({4'h9, 28'd0}, 1);
        beat({4'h7, 28'd0}, 1);                                   // status right behind it
        get_pkt(p); check(p.size() == 1 && p[0] === 32'hB1000000, "status says busy");
        fork
            begin send_recall(0, 0); beat({4'h8, 7'd0, 7'd0, 7'd0, 3'd0, 4'd5}, 1); end
            begin
                for (int i = 0; i < 16; i++) begin get_pkt(p); check(p.size() >= 2 && p[0][31:24] === 8'hD1, "replay not disturbed"); end
                get_pkt(p); check(p.size() == 1 && p[0] === 32'hD2000010, "sleep done");
            end
        join
        begin   // the recall and the reward follow once sleep is over, in either order
            saw_ack = 0; saw_recall = 0;
            repeat (2) begin
                get_pkt(p);
                if (p.size() == 1  && p[0] === 32'hC1000008) saw_ack = 1;
                if (p.size() == 35 && p[0][31:24] === 8'hA1) saw_recall = 1;
            end
            check(saw_ack && saw_recall, "recall and reward answered after sleep");
        end

        end

        if (groups & 4) begin
        $display("T8 random");
        for (int r = 0; r < 4; r++) begin
            reset_all();
            pause_pct = 25 * r;
            for (int c = 0; c < NC; c++) begin
                order.shuffle();
                q = {};
                for (int i = 0; i < $urandom_range(12); i++) q.push_back(order[i]);
                store(c, q, $urandom_range(3));
                if ($urandom_range(2) != 0) wr_rew($urandom_range(NE-1), c, $urandom_range(15));
            end
            run_sleep(r[0], $sformatf("random %0d", r), n, t);
        end
        end

        $display("RESULTS: %0d PASS | %0d FAIL", pass, fail);
        if (fail == 0) $display("ALL CHECKS PASSED");
        $finish;
    end

    initial begin #200ms; $display("TIMEOUT"); $finish; end

endmodule
