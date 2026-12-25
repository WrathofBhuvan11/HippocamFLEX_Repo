// replay_scheduler: decides which context replays next, longest queue first.
// TALLY: each context gets as many replays as its highest reward.
// PICK:  the context with the most replays left, lower number on a tie.
// Example, rewards Red 12, Green 1, Blue 3 (contexts 0, 1, 2):
//   R x10, B, R, B, R, G, B = 16 replays
// MIN_REPLAYS = 1 also replays contexts without a reward, once each.

module replay_scheduler #(
    parameter EVENT_DEPTH   = 64,
    parameter CONTEXT_DEPTH = 16,
    parameter REWARD_WIDTH  = 4,
    parameter MIN_REPLAYS   = 0
)(
    input  logic                           clk,
    input  logic                           rst_n,

    // tally: walk the reward memory
    input  logic                           i_tally_start,
    output logic [$clog2(EVENT_DEPTH)-1:0] o_reward_addr,
    input  logic [REWARD_WIDTH-1:0]        i_reward_row [CONTEXT_DEPTH],
    output logic                           o_tally_done,

    // pick
    input  logic                           i_pick_start,
    output logic [CONTEXT_DEPTH-1:0]       o_context_onehot,
    output logic                           o_pick_found,      // 0: nothing left to replay
    output logic                           o_pick_done,

    // end of a replay, for the picked context
    input  logic                           i_count_down,
    input  logic                           i_drop,            // nothing stored there: no more replays
    output logic [REWARD_WIDTH-1:0]        o_left             // replays left, this one included
);

    logic [REWARD_WIDTH-1:0] left [CONTEXT_DEPTH];   // replays left

    // address goes out in one cycle, the row comes back in the next
    logic addr_active, row_valid, row_last;

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            addr_active   <= 1'b0;
            o_reward_addr <= '0;
            row_valid     <= 1'b0;
            row_last      <= 1'b0;
            o_tally_done  <= 1'b0;
        end else begin
            if (i_tally_start) begin
                addr_active   <= 1'b1;
                o_reward_addr <= '0;
            end else if (addr_active) begin
                o_reward_addr <= o_reward_addr + 1'b1;
                if (o_reward_addr == EVENT_DEPTH-1) addr_active <= 1'b0;
            end
            row_valid    <= addr_active;
            row_last     <= addr_active && (o_reward_addr == EVENT_DEPTH-1);
            o_tally_done <= row_last;
        end
    end

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            for (int c = 0; c < CONTEXT_DEPTH; c++) left[c] <= '0;
        end else begin
            for (int c = 0; c < CONTEXT_DEPTH; c++) begin
                if (i_tally_start)
                    left[c] <= REWARD_WIDTH'(MIN_REPLAYS);
                else if (row_valid && i_reward_row[c] > left[c])
                    left[c] <= i_reward_row[c];
                else if (i_drop && o_context_onehot[c])
                    left[c] <= '0;
                else if (i_count_down && o_context_onehot[c])
                    left[c] <= left[c] - 1'b1;
            end
        end
    end

    logic [CONTEXT_DEPTH-1:0] waiting;               // contexts with replays left
    always_comb begin
        o_left = '0;
        for (int c = 0; c < CONTEXT_DEPTH; c++) begin
            waiting[c] = (left[c] != '0);
            if (o_context_onehot[c]) o_left |= left[c];
        end
    end

    max_finder #(
        .DEPTH(CONTEXT_DEPTH),
        .WIDTH(REWARD_WIDTH)
    ) u_pick (
        .clk(clk),
        .rst_n(rst_n),
        .i_start(i_pick_start),
        .i_mask(waiting),
        .i_key(left),
        .o_onehot(o_context_onehot),
        .o_found(o_pick_found),
        .o_done(o_pick_done)
    );

endmodule
