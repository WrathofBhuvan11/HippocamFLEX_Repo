// max_finder: largest key among the masked entries, lowest index on a tie.
// Works on one key bit per cycle, top bit first: if any candidate has a 1 there,
// the ones with a 0 drop out. No wide comparator tree, so it meets timing easily.
// Latency: WIDTH + 2 cycles from i_start to o_done.
// Used by replay_scheduler (16 x 4 bits) and seed_finder (64 x 6 bits).

module max_finder #(
    parameter DEPTH = 64,
    parameter WIDTH = 6
)(
    input  logic             clk,
    input  logic             rst_n,

    input  logic             i_start,
    input  logic [DEPTH-1:0] i_mask,          // entries that take part
    input  logic [WIDTH-1:0] i_key [DEPTH],

    output logic [DEPTH-1:0] o_onehot,        // held until the next search
    output logic             o_found,         // 0 if the mask was empty
    output logic             o_done
);

    logic [DEPTH-1:0]           cand;         // entries still in the race
    logic [WIDTH-1:0]           key [DEPTH];  // shifted left, tested bit on top
    logic [$clog2(WIDTH+1)-1:0] bits_left;
    logic                       busy;

    logic [DEPTH-1:0] cand_one;               // candidates with a 1 in the tested bit
    always_comb begin
        for (int i = 0; i < DEPTH; i++)
            cand_one[i] = cand[i] & key[i][WIDTH-1];
    end

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            busy      <= 1'b0;
            bits_left <= '0;
            cand      <= '0;
            o_onehot  <= '0;
            o_found   <= 1'b0;
            o_done    <= 1'b0;
        end else begin
            o_done <= 1'b0;
            if (i_start) begin
                cand      <= i_mask;
                bits_left <= WIDTH;
                busy      <= 1'b1;
            end else if (busy && bits_left != 0) begin
                if (|cand_one) cand <= cand_one;     // all 0 in this bit: nobody drops out
                bits_left <= bits_left - 1'b1;
            end else if (busy) begin
                o_onehot <= cand & (~cand + 1'b1);   // lowest set bit
                o_found  <= |cand;
                o_done   <= 1'b1;
                busy     <= 1'b0;
            end
        end
    end

    always_ff @(posedge clk) begin
        for (int i = 0; i < DEPTH; i++) begin
            if (i_start) key[i] <= i_key[i];
            else         key[i] <= key[i] << 1;
        end
    end

endmodule
