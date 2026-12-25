// reward_memory: reward (0..15) of each event in each context.
// Written by command 0x8 while awake, read one event per cycle during TALLY.
// Sleep does not change it: the host clears a reward by writing 0.

module reward_memory #(
    parameter EVENT_DEPTH   = 64,
    parameter CONTEXT_DEPTH = 16,
    parameter REWARD_WIDTH  = 4
)(
    input  logic                             clk,
    input  logic                             rst_n,

    input  logic                             i_we,
    input  logic [$clog2(EVENT_DEPTH)-1:0]   i_waddr_event,
    input  logic [$clog2(CONTEXT_DEPTH)-1:0] i_waddr_context,
    input  logic [REWARD_WIDTH-1:0]          i_wdata,

    input  logic [$clog2(EVENT_DEPTH)-1:0]   i_raddr_event,
    output logic [REWARD_WIDTH-1:0]          o_rdata [CONTEXT_DEPTH]   // one cycle later
);

    logic [CONTEXT_DEPTH-1:0][REWARD_WIDTH-1:0] mem [EVENT_DEPTH];

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            for (int e = 0; e < EVENT_DEPTH; e++) mem[e] <= '0;
        end else if (i_we) begin
            mem[i_waddr_event][i_waddr_context] <= i_wdata;
        end
    end

    always_ff @(posedge clk) begin
        for (int c = 0; c < CONTEXT_DEPTH; c++)
            o_rdata[c] <= mem[i_raddr_event][c];
    end

endmodule
