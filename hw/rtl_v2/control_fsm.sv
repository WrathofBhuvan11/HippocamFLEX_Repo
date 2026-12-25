// control_fsm: runs one recall through DG/EC -> CA3 -> CA1, or a whole sleep.
// Each stage gets a one-cycle start when the previous stage reports done.
// TRAIN keeps the pipeline idle while the wrapper writes the memories.
// o_valid pulses for one cycle in DONE; o_ready is high only in IDLE.
//
// Sleep, started from IDLE:
//   TALLY  count the replays of every context
//   PICK   choose a context; none left -> SLP_DONE -> IDLE
//   SEED   first event of its sequence; none stored -> drop the context, PICK
//   CUE -> CA3 -> CA1 -> NEXT   one round per event, repeated until no next cue
//   SEND   wait until the wrapper has sent the sequence, count down, PICK

`timescale 1ns/1ps

module control_fsm (
    input logic clk,
    input logic rst_n,

    input logic i_train_mode,
    input logic i_infer_start,
    input logic i_sleep_start = 1'b0,    // level, held until o_sleeping

    // stage status
    input logic i_dgec_ready,
    input logic i_dgec_done,
    input logic i_ca3_ready,
    input logic i_ca3_done,
    input logic i_ca1_ready,
    input logic i_ca1_done,

    // sleep block status
    input logic i_tally_done   = 1'b0,
    input logic i_pick_done    = 1'b0,
    input logic i_pick_found   = 1'b0,
    input logic i_seed_done    = 1'b0,
    input logic i_seed_found   = 1'b0,
    input logic i_next_done    = 1'b0,
    input logic i_next_found   = 1'b0,
    input logic i_replay_ready = 1'b0,   // reply packet sent
    input logic i_done_ready   = 1'b0,   // "sleep done" reply taken

    // stage starts
    output logic o_dgec_start,
    output logic o_ca3_start,
    output logic o_ca1_start,
    output logic o_valid,
    output logic o_ready,

    // sleep block controls
    output logic o_sleeping,
    output logic o_tally_start,
    output logic o_pick_start,
    output logic o_load_context,         // picked context -> CA3
    output logic o_seed_start,
    output logic o_load_seed,            // first cue -> cue register
    output logic o_log_push,
    output logic o_next_start,
    output logic o_load_next,            // next cue -> cue register
    output logic o_replay_valid,         // sequence complete, held until i_replay_ready
    output logic o_count_down,
    output logic o_drop,                 // picked context holds no sequence
    output logic o_sleep_done            // held until i_done_ready
);

    typedef enum logic [3:0] {
        IDLE,
        TRAIN,
        DG_EC_INFER,
        CA3_INFER,
        CA1_INFER,
        DONE,
        SLP_TALLY,
        SLP_PICK,
        SLP_COLUMNS,     // gate and step columns of the picked context settle
        SLP_SEED,        // find the first event
        SLP_CUE,         // start a round
        SLP_CA3,
        SLP_CA1,
        SLP_NEXT,        // next cue, or end of the sequence
        SLP_SEND,        // also holds the log while the DMA is re-armed
        SLP_DONE
    } state_t;

    state_t state, next_state;
    logic   ca1_done_q;      // ranks are readable one cycle after CA1's done
    logic   counted_q;       // counter updated, pick again

    always_ff @(posedge clk ) begin
        if (!rst_n) begin
            state      <= IDLE;
            ca1_done_q <= 1'b0;
            counted_q  <= 1'b0;
        end else begin
            state      <= next_state;
            ca1_done_q <= i_ca1_done;
            counted_q  <= o_count_down || o_drop;
        end
    end

    always_comb begin
        next_state = state;
        case (state)
            IDLE: begin
                if (i_train_mode)           next_state = TRAIN;
                else if (i_infer_start)     next_state = DG_EC_INFER;
                else if (i_sleep_start)     next_state = SLP_TALLY;
            end
            TRAIN: begin
                if (!i_train_mode)          next_state = IDLE;
            end
            DG_EC_INFER: begin
                if (i_dgec_done)            next_state = CA3_INFER;
            end
            CA3_INFER: begin
                if (i_ca3_done)             next_state = CA1_INFER;
            end
            CA1_INFER: begin
                if (i_ca1_done)             next_state = DONE;
            end
            DONE: begin
                next_state = IDLE;
            end

            SLP_TALLY: begin
                if (i_tally_done)           next_state = SLP_PICK;
            end
            SLP_PICK: begin
                if (i_pick_done)            next_state = i_pick_found ? SLP_COLUMNS : SLP_DONE;
            end
            SLP_COLUMNS: begin
                next_state = SLP_SEED;
            end
            SLP_SEED: begin
                if (i_seed_done)            next_state = i_seed_found ? SLP_CUE : SLP_PICK;
            end
            SLP_CUE: begin
                if (i_ca3_ready)            next_state = SLP_CA3;
            end
            SLP_CA3: begin
                if (i_ca3_done)             next_state = SLP_CA1;
            end
            SLP_CA1: begin
                if (i_ca1_done)             next_state = SLP_NEXT;
            end
            SLP_NEXT: begin
                if (i_next_done)            next_state = i_next_found ? SLP_CUE : SLP_SEND;
            end
            SLP_SEND: begin
                if (i_replay_ready)         next_state = SLP_PICK;
            end
            SLP_DONE: begin
                if (i_done_ready)           next_state = IDLE;
            end
            default: next_state = IDLE;
        endcase
    end

    always_comb begin
        o_dgec_start   = 1'b0;
        o_ca3_start    = 1'b0;
        o_ca1_start    = 1'b0;
        o_valid        = 1'b0;
        o_ready        = (state == IDLE);

        o_sleeping     = 1'b0;
        o_tally_start  = 1'b0;
        o_pick_start   = 1'b0;
        o_load_context = 1'b0;
        o_seed_start   = 1'b0;
        o_load_seed    = 1'b0;
        o_log_push     = 1'b0;
        o_next_start   = 1'b0;
        o_load_next    = 1'b0;
        o_replay_valid = 1'b0;
        o_count_down   = 1'b0;
        o_drop         = 1'b0;
        o_sleep_done   = 1'b0;

        case (state)
            IDLE: begin
                if (i_infer_start && !i_train_mode && i_dgec_ready) begin
                    o_dgec_start = 1'b1;
                end else if (i_sleep_start && !i_train_mode && !i_infer_start) begin
                    o_tally_start = 1'b1;
                end
            end

            DG_EC_INFER: begin
                if (i_dgec_done && i_ca3_ready) begin
                    o_ca3_start = 1'b1;
                end
            end

            CA3_INFER: begin
                if (i_ca3_done && i_ca1_ready) begin
                    o_ca1_start = 1'b1;
                end
            end

            DONE: begin
                o_valid = 1'b1;
            end

            SLP_TALLY: begin
                o_sleeping   = 1'b1;
                o_pick_start = i_tally_done;
            end

            SLP_PICK: begin
                o_sleeping     = 1'b1;
                o_pick_start   = counted_q;
                o_load_context = i_pick_done && i_pick_found;
            end

            SLP_COLUMNS: begin
                o_sleeping   = 1'b1;
                o_seed_start = 1'b1;
            end

            SLP_SEED: begin
                o_sleeping  = 1'b1;
                o_load_seed = i_seed_done && i_seed_found;
                o_drop      = i_seed_done && !i_seed_found;
            end

            SLP_CUE: begin
                o_sleeping  = 1'b1;
                o_ca3_start = i_ca3_ready;
                o_log_push  = i_ca3_ready;
            end

            SLP_CA3: begin
                o_sleeping  = 1'b1;
                o_ca1_start = i_ca3_done && i_ca1_ready;
            end

            SLP_CA1: begin
                o_sleeping = 1'b1;
            end

            SLP_NEXT: begin
                o_sleeping   = 1'b1;
                o_next_start = ca1_done_q;
                o_load_next  = i_next_done && i_next_found;
            end

            SLP_SEND: begin
                o_sleeping     = 1'b1;
                o_replay_valid = 1'b1;
                o_count_down   = i_replay_ready;
            end

            SLP_DONE: begin
                o_sleeping   = 1'b1;
                o_sleep_done = 1'b1;
            end
        endcase
    end

    // simulation-only state trace
    // synthesis translate_off
    always @(posedge clk) begin
        if (state != next_state)
            $display("[DUT Control FSM %0t] -> %s", $time, next_state.name());
    end
    // synthesis translate_on

endmodule
