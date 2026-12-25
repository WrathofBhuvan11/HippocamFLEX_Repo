// replay_log: the cues of one replay in order, for the reply packet.
// Cleared when the first cue is loaded, one push per round.

module replay_log #(
    parameter EVENT_DEPTH = 64,
    parameter EVT_ADDR_W  = $clog2(EVENT_DEPTH)
)(
    input  logic                   clk,
    input  logic                   rst_n,

    input  logic                   i_clear,
    input  logic                   i_push,
    input  logic [EVENT_DEPTH-1:0] i_cue_onehot,

    output logic [EVT_ADDR_W-1:0]  o_events [EVENT_DEPTH],   // o_events[0] = first cue
    output logic [EVT_ADDR_W:0]    o_count
);

    logic [EVT_ADDR_W-1:0] cue_idx, idx_q;
    logic                  push_q;

    always_comb begin
        cue_idx = '0;
        for (int i = 0; i < EVENT_DEPTH; i++)
            if (i_cue_onehot[i]) cue_idx |= EVT_ADDR_W'(i);
    end

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            push_q  <= 1'b0;
            idx_q   <= '0;
            o_count <= '0;
        end else begin
            push_q <= i_push;
            idx_q  <= cue_idx;
            if (i_clear)
                o_count <= '0;
            else if (push_q && o_count != EVENT_DEPTH)
                o_count <= o_count + 1'b1;
        end
    end

    // entries at or above o_count are left over from an earlier replay
    always_ff @(posedge clk) begin
        if (push_q) o_events[o_count[EVT_ADDR_W-1:0]] <= idx_q;
    end

endmodule
