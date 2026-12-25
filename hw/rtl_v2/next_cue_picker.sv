// next_cue_picker: takes the event CA1 ranked one ahead of the cue.
// CA1 ranks the furthest future as 0, so "one ahead" is the cue's rank minus 1.
// The event must also carry CA3's "next" tag (VF1). Without this check a missing
// step would be skipped, because the event after next would rank one ahead.
// o_done comes 3 cycles after i_start.

module next_cue_picker #(
    parameter EVENT_DEPTH   = 64,
    parameter CNTR_WIDTH    = 6,
    parameter VOLTAGE_WIDTH = 8
)(
    input  logic                     clk,
    input  logic                     rst_n,

    input  logic                     i_start,
    input  logic [EVENT_DEPTH-1:0]   i_cue_onehot,
    input  logic [CNTR_WIDTH-1:0]    i_timestamps [EVENT_DEPTH],   // CA1 ranks, 0 = furthest ahead
    input  logic [VOLTAGE_WIDTH-1:0] i_event_voltages [EVENT_DEPTH],

    output logic [EVENT_DEPTH-1:0]   o_next_onehot,
    output logic                     o_found,        // 0: end of the sequence
    output logic                     o_done
);

    localparam logic [VOLTAGE_WIDTH-1:0] VF1 = 8'h80;

    logic [CNTR_WIDTH-1:0]  cue_rank_comb, target_rank;
    logic [EVENT_DEPTH-1:0] is_next, match;
    logic                   target_ok;
    logic [1:0]             pipe;

    always_comb begin
        cue_rank_comb = '0;
        for (int i = 0; i < EVENT_DEPTH; i++)
            if (i_cue_onehot[i]) cue_rank_comb |= i_timestamps[i];
    end

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            target_rank   <= '0;
            target_ok     <= 1'b0;
            is_next       <= '0;
            match         <= '0;
            pipe          <= '0;
            o_next_onehot <= '0;
            o_found       <= 1'b0;
            o_done        <= 1'b0;
        end else begin
            pipe   <= {pipe[0], i_start};
            o_done <= pipe[1];

            // 1: rank to look for, and the events tagged "next"
            target_rank <= cue_rank_comb - 1'b1;
            target_ok   <= (cue_rank_comb != '0);
            for (int i = 0; i < EVENT_DEPTH; i++)
                is_next[i] <= (i_event_voltages[i] == VF1);

            // 2: compare
            for (int i = 0; i < EVENT_DEPTH; i++)
                match[i] <= target_ok && is_next[i] && (i_timestamps[i] == target_rank);

            // 3: result, held until the next start
            if (pipe[1]) begin
                o_next_onehot <= match;
                o_found       <= |match;
            end
        end
    end

endmodule
