// seed_finder: first cue of a replay, among the events allowed in the context.
// Forward: the event with the lowest step. Reverse: the one with the highest.
// The gate matters: an MCAM cell that was never written also reads as step 0.
// Lowest rather than exactly 0, so sequences numbered from 1 work too.

module seed_finder #(
    parameter EVENT_DEPTH = 64,
    parameter CNTR_WIDTH  = 6
)(
    input  logic                   clk,
    input  logic                   rst_n,

    input  logic                   i_start,
    input  logic                   i_reverse,
    input  logic [EVENT_DEPTH-1:0] i_gate_column,                // of the chosen context
    input  logic [CNTR_WIDTH-1:0]  i_step_column [EVENT_DEPTH],

    output logic [EVENT_DEPTH-1:0] o_event_onehot,
    output logic                   o_found,
    output logic                   o_done
);

    // lowest step = largest inverted step
    logic [CNTR_WIDTH-1:0] key [EVENT_DEPTH];
    always_comb begin
        for (int i = 0; i < EVENT_DEPTH; i++)
            key[i] = i_reverse ? i_step_column[i] : ~i_step_column[i];
    end

    max_finder #(
        .DEPTH(EVENT_DEPTH),
        .WIDTH(CNTR_WIDTH)
    ) u_find (
        .clk(clk),
        .rst_n(rst_n),
        .i_start(i_start),
        .i_mask(i_gate_column),
        .i_key(key),
        .o_onehot(o_event_onehot),
        .o_found(o_found),
        .o_done(o_done)
    );

endmodule
