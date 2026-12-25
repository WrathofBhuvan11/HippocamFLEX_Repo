// hippocampex_top: HippocamFLEX core.
// control_fsm plus the three stages:
//   dg_ec_stage - recognise the context and the event (top-1 each)
//   ca3_stage   - predict: context-gated expansion + present/next/next tags
//   ca1_stage   - order: rank every event into a timestamp
// Training writes go straight to each stage's memories. A recall runs the
// stages one after another.
//
// Sleep (i_sleep_start): contexts with a reward are replayed, most replays left
// first. A replay starts at the first event of the sequence and feeds CA1's next
// event back as the cue until the sequence ends. CA3 and CA1 run as in a recall;
// DG/EC is idle, because the cue is already a stored event.
//   reward_memory -> replay_scheduler -> seed_finder -> cue register -> CA3 -> CA1
//                                                           ^--- next_cue_picker <-'

`timescale 1ns/1ps

module hippocampex_top #(
    parameter HV_WIDTH = 128,
    parameter NUM_CONTEXTS = 16,
    parameter NUM_EVENTS = 64,
    parameter DIST_WIDTH = 8,
    parameter MAX_MISMATCH = 13,

    parameter MAX_STEPS = 8,
    parameter CNTR_WIDTH = 6,
    parameter VOLTAGE_WIDTH = 8,
    parameter DECAY_STEP = 4,
    parameter REWARD_WIDTH = 4
)(
    input logic clk,
    input logic rst_n,

    // recall query
    input logic                  i_valid,
    input logic [HV_WIDTH-1:0]   i_context_hv,
    input logic [HV_WIDTH-1:0]   i_event_hv,

    // training
    input logic i_train_mode,

    // DG/EC CAM writes
    input logic                             i_train_wr_context,
    input logic [$clog2(NUM_CONTEXTS)-1:0]  i_train_context_addr,
    input logic [HV_WIDTH-1:0]              i_train_context_data,
    input logic                             i_train_wr_event,
    input logic [$clog2(NUM_EVENTS)-1:0]    i_train_event_addr,
    input logic [HV_WIDTH-1:0]              i_train_event_data,

    // CA3 crossbar writes (links and context gates)
    input logic                             i_crossbar_we,
    input logic                             i_crossbar_wtype,
    input logic [$clog2(NUM_EVENTS)-1:0]    i_crossbar_waddr1,
    input logic [$clog2(NUM_EVENTS)-1:0]    i_crossbar_waddr2_assoc,
    input logic [$clog2(NUM_CONTEXTS)-1:0]  i_crossbar_waddr2_gate,
    input logic                             i_crossbar_wdata,

    // CA3 MCAM writes (time codes)
    input logic                             i_mcam_we,
    input logic [$clog2(NUM_EVENTS)-1:0]    i_mcam_event_addr,
    input logic [$clog2(NUM_CONTEXTS)-1:0]  i_mcam_context_addr,
    input logic [CNTR_WIDTH-1:0]            i_mcam_data,

    // reward writes
    input logic                             i_reward_we = 1'b0,
    input logic [$clog2(NUM_EVENTS)-1:0]    i_reward_event_addr = '0,
    input logic [$clog2(NUM_CONTEXTS)-1:0]  i_reward_context_addr = '0,
    input logic [REWARD_WIDTH-1:0]          i_reward_data = '0,

    // sleep
    input logic                             i_sleep_start = 1'b0,    // level, hold until o_sleeping
    input logic                             i_sleep_reverse = 1'b0,  // sampled at the start
    input logic                             i_replay_ready = 1'b0,
    input logic                             i_sleep_done_ready = 1'b0,

    // CA3 outputs
    output logic [VOLTAGE_WIDTH-1:0] o_event_voltages [NUM_EVENTS],
    output logic [VOLTAGE_WIDTH-1:0] o_past_voltages [NUM_EVENTS],
    output logic [VOLTAGE_WIDTH-1:0] o_merged_voltages [NUM_EVENTS],

    // CA1 outputs
    output logic [NUM_EVENTS-1:0]         o_ordered_onehot,
    output logic [CNTR_WIDTH-1:0]         o_timestamps [NUM_EVENTS],  // 0 = furthest future

    // DG/EC result
    output logic [NUM_CONTEXTS-1:0]         o_context_onehot,
    output logic [NUM_EVENTS-1:0]           o_event_onehot,
    output logic [$clog2(NUM_CONTEXTS)-1:0] o_context_idx,
    output logic [$clog2(NUM_EVENTS)-1:0]   o_event_idx,

    // one replayed sequence, held from o_replay_valid until i_replay_ready
    output logic                            o_sleeping,
    output logic                            o_replay_valid,
    output logic                            o_replay_reverse,
    output logic [$clog2(NUM_CONTEXTS)-1:0] o_replay_context_idx,
    output logic [REWARD_WIDTH-1:0]         o_replay_left,           // after this one
    output logic [$clog2(NUM_EVENTS):0]     o_replay_count,
    output logic [$clog2(NUM_EVENTS)-1:0]   o_replay_events [NUM_EVENTS],
    output logic                            o_sleep_done,            // held until i_sleep_done_ready

    output logic o_valid,
    output logic o_ready
);

    // control
    logic fsm_dgec_start;
    logic fsm_ca3_start;
    logic fsm_ca1_start;
    logic fsm_ready;
    logic fsm_valid;

    // DG/EC
    logic [NUM_CONTEXTS-1:0] dgec_context_onehot;
    logic [NUM_EVENTS-1:0] dgec_event_onehot;
    logic [$clog2(NUM_CONTEXTS)-1:0] dgec_context_idx;
    logic [$clog2(NUM_EVENTS)-1:0] dgec_event_idx;
    logic dgec_valid;
    logic dgec_ready;

    // CA3
    logic [VOLTAGE_WIDTH-1:0] ca3_event_voltages [NUM_EVENTS];
    logic [VOLTAGE_WIDTH-1:0] ca3_past_voltages [NUM_EVENTS];
    logic [VOLTAGE_WIDTH-1:0] ca3_merged_voltages [NUM_EVENTS];
    logic ca3_valid;
    logic ca3_ready;

    // CA1
    logic ca1_valid;
    logic ca1_ready;
    logic [NUM_EVENTS-1:0] ca1_ordered_onehot;
    logic [CNTR_WIDTH-1:0] ca1_timestamps [NUM_EVENTS];

    // cue and context into CA3 and CA1: DG/EC when awake, the replay in sleep
    logic [NUM_EVENTS-1:0]   cue_onehot;
    logic [NUM_CONTEXTS-1:0] cue_context_onehot;

    // sleep
    logic slp_active, slp_reverse;
    logic slp_tally_start, slp_tally_done;
    logic slp_pick_start, slp_pick_done, slp_pick_found;
    logic slp_load_context;
    logic slp_seed_start, slp_seed_done, slp_seed_found, slp_load_seed;
    logic slp_log_push;
    logic slp_next_start, slp_next_done, slp_next_found, slp_load_next;
    logic slp_count_down, slp_drop;
    logic [NUM_CONTEXTS-1:0]         slp_context_onehot;
    logic [NUM_EVENTS-1:0]           slp_seed_onehot, slp_next_onehot;
    logic [NUM_EVENTS-1:0]           gate_column;
    logic [CNTR_WIDTH-1:0]           step_column [NUM_EVENTS];
    logic [$clog2(NUM_EVENTS)-1:0]   reward_raddr;
    logic [REWARD_WIDTH-1:0]         reward_row [NUM_CONTEXTS];
    logic [REWARD_WIDTH-1:0]         slp_left;

    control_fsm u_control_fsm (
        .clk(clk),
        .rst_n(rst_n),

        .i_train_mode(i_train_mode),
        .i_infer_start(i_valid),
        .i_sleep_start(i_sleep_start),

        .i_dgec_ready(dgec_ready),
        .i_dgec_done(dgec_valid),
        .i_ca3_ready(ca3_ready),
        .i_ca3_done(ca3_valid),
        .i_ca1_ready(ca1_ready),
        .i_ca1_done(ca1_valid),

        .o_dgec_start(fsm_dgec_start),
        .o_ca3_start(fsm_ca3_start),
        .o_ca1_start(fsm_ca1_start),

        .o_ready(fsm_ready),
        .o_valid(fsm_valid),

        .i_tally_done(slp_tally_done),
        .i_pick_done(slp_pick_done),
        .i_pick_found(slp_pick_found),
        .i_seed_done(slp_seed_done),
        .i_seed_found(slp_seed_found),
        .i_next_done(slp_next_done),
        .i_next_found(slp_next_found),
        .i_replay_ready(i_replay_ready),
        .i_done_ready(i_sleep_done_ready),

        .o_sleeping(slp_active),
        .o_tally_start(slp_tally_start),
        .o_pick_start(slp_pick_start),
        .o_load_context(slp_load_context),
        .o_seed_start(slp_seed_start),
        .o_load_seed(slp_load_seed),
        .o_log_push(slp_log_push),
        .o_next_start(slp_next_start),
        .o_load_next(slp_load_next),
        .o_replay_valid(o_replay_valid),
        .o_count_down(slp_count_down),
        .o_drop(slp_drop),
        .o_sleep_done(o_sleep_done)
    );

    // cue switch and hold register in one: DG/EC when awake, seed or next cue in
    // sleep. The mux sits in front of the register, so it adds nothing to the
    // long path into the MCAM.
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            cue_onehot         <= '0;
            cue_context_onehot <= '0;
            slp_reverse        <= 1'b0;
        end else if (!slp_active) begin
            cue_onehot         <= dgec_event_onehot;
            cue_context_onehot <= dgec_context_onehot;
            slp_reverse        <= slp_tally_start && i_sleep_reverse;
        end else begin
            if (slp_load_context)   cue_context_onehot <= slp_context_onehot;
            if (slp_load_seed)      cue_onehot <= slp_seed_onehot;
            else if (slp_load_next) cue_onehot <= slp_next_onehot;
        end
    end


    // DG/EC: what am I seeing, and where?
    dg_ec_stage #(
        .HV_WIDTH(HV_WIDTH),
        .NUM_CONTEXTS(NUM_CONTEXTS),
        .NUM_EVENTS(NUM_EVENTS),
        .DIST_WIDTH(DIST_WIDTH),
        .MAX_MISMATCH(MAX_MISMATCH)
    ) u_dg_ec_stage (
        .clk(clk),
        .rst_n(rst_n),

        .i_valid(fsm_dgec_start),
        .i_context_hv(i_context_hv),
        .i_event_hv(i_event_hv),

        .i_train_mode(i_train_mode),
        .i_train_wr_context(i_train_wr_context),
        .i_train_context_addr(i_train_context_addr),
        .i_train_context_data(i_train_context_data),
        .i_train_wr_event(i_train_wr_event),
        .i_train_event_addr(i_train_event_addr),
        .i_train_event_data(i_train_event_data),

        .o_context_onehot(dgec_context_onehot),
        .o_event_onehot(dgec_event_onehot),
        .o_context_idx(dgec_context_idx),
        .o_event_idx(dgec_event_idx),
        .o_valid(dgec_valid),
        .o_ready(dgec_ready)
    );

    // CA3: what comes next?
    ca3_stage #(
        .EVENT_DEPTH(NUM_EVENTS),
        .CONTEXT_DEPTH(NUM_CONTEXTS),
        .HV_WIDTH(HV_WIDTH),
        .MAX_STEPS(MAX_STEPS),
        .CNTR_WIDTH(CNTR_WIDTH),
        .VOLTAGE_WIDTH(VOLTAGE_WIDTH),
        .DECAY_STEP(DECAY_STEP)
    ) u_ca3_stage (
        .clk(clk),
        .rst_n(rst_n),

        .i_event_onehot(cue_onehot),
        .i_context_onehot(cue_context_onehot),
        .i_valid(fsm_ca3_start),
        .i_reverse(slp_reverse),

        .i_train_mode(i_train_mode),
        .i_crossbar_we(i_crossbar_we),
        .i_crossbar_wtype(i_crossbar_wtype),
        .i_crossbar_waddr1(i_crossbar_waddr1),
        .i_crossbar_waddr2_assoc(i_crossbar_waddr2_assoc),
        .i_crossbar_waddr2_gate(i_crossbar_waddr2_gate),
        .i_crossbar_wdata(i_crossbar_wdata),
        .i_mcam_we(i_mcam_we),
        .i_mcam_event_addr(i_mcam_event_addr),
        .i_mcam_context_addr(i_mcam_context_addr),
        .i_mcam_data(i_mcam_data),

        .o_event_voltages(ca3_event_voltages),
        .o_past_voltages(ca3_past_voltages),
        .o_merged_voltages(ca3_merged_voltages),
        .o_valid(ca3_valid),
        .o_ready(ca3_ready),
        .o_gate_column(gate_column),
        .o_step_column(step_column)
    );

    // CA1: when did it happen?
    ca1_stage #(
        .EVENT_DEPTH(NUM_EVENTS),
        .CONTEXT_DEPTH(NUM_CONTEXTS),
        .VOLTAGE_WIDTH(VOLTAGE_WIDTH),
        .CNTR_WIDTH(CNTR_WIDTH)
    ) u_ca1_stage (
        .clk(clk),
        .rst_n(rst_n),

        .i_merged_voltages(ca3_merged_voltages),
        .i_valid(fsm_ca1_start),

        // the cue goes straight to CA1 as well
        .i_ec_event_onehot(cue_onehot),
        .i_ec_context_onehot(cue_context_onehot),

        .o_ordered_onehot(ca1_ordered_onehot),
        .o_timestamps(ca1_timestamps),
        .o_mismatch_detected(),  // not used
        .o_valid(ca1_valid),
        .o_ready(ca1_ready)
    );

    // sleep: what to replay
    reward_memory #(
        .EVENT_DEPTH(NUM_EVENTS),
        .CONTEXT_DEPTH(NUM_CONTEXTS),
        .REWARD_WIDTH(REWARD_WIDTH)
    ) u_reward_memory (
        .clk(clk),
        .rst_n(rst_n),
        .i_we(i_train_mode && i_reward_we),
        .i_waddr_event(i_reward_event_addr),
        .i_waddr_context(i_reward_context_addr),
        .i_wdata(i_reward_data),
        .i_raddr_event(reward_raddr),
        .o_rdata(reward_row)
    );

    replay_scheduler #(
        .EVENT_DEPTH(NUM_EVENTS),
        .CONTEXT_DEPTH(NUM_CONTEXTS),
        .REWARD_WIDTH(REWARD_WIDTH)
    ) u_replay_scheduler (
        .clk(clk),
        .rst_n(rst_n),
        .i_tally_start(slp_tally_start),
        .o_reward_addr(reward_raddr),
        .i_reward_row(reward_row),
        .o_tally_done(slp_tally_done),
        .i_pick_start(slp_pick_start),
        .o_context_onehot(slp_context_onehot),
        .o_pick_found(slp_pick_found),
        .o_pick_done(slp_pick_done),
        .i_count_down(slp_count_down),
        .i_drop(slp_drop),
        .o_left(slp_left)
    );

    seed_finder #(
        .EVENT_DEPTH(NUM_EVENTS),
        .CNTR_WIDTH(CNTR_WIDTH)
    ) u_seed_finder (
        .clk(clk),
        .rst_n(rst_n),
        .i_start(slp_seed_start),
        .i_reverse(slp_reverse),
        .i_gate_column(gate_column),
        .i_step_column(step_column),
        .o_event_onehot(slp_seed_onehot),
        .o_found(slp_seed_found),
        .o_done(slp_seed_done)
    );

    // sleep: the loop back from CA1
    next_cue_picker #(
        .EVENT_DEPTH(NUM_EVENTS),
        .CNTR_WIDTH(CNTR_WIDTH),
        .VOLTAGE_WIDTH(VOLTAGE_WIDTH)
    ) u_next_cue_picker (
        .clk(clk),
        .rst_n(rst_n),
        .i_start(slp_next_start),
        .i_cue_onehot(cue_onehot),
        .i_timestamps(ca1_timestamps),
        .i_event_voltages(ca3_event_voltages),
        .o_next_onehot(slp_next_onehot),
        .o_found(slp_next_found),
        .o_done(slp_next_done)
    );

    replay_log #(
        .EVENT_DEPTH(NUM_EVENTS)
    ) u_replay_log (
        .clk(clk),
        .rst_n(rst_n),
        .i_clear(slp_load_seed),
        .i_push(slp_log_push),
        .i_cue_onehot(cue_onehot),
        .o_events(o_replay_events),
        .o_count(o_replay_count)
    );

    always_comb begin
        o_replay_context_idx = '0;
        for (int c = 0; c < NUM_CONTEXTS; c++)
            if (cue_context_onehot[c]) o_replay_context_idx |= c[$clog2(NUM_CONTEXTS)-1:0];
    end

    assign o_replay_left    = slp_left - 1'b1;
    assign o_replay_reverse = slp_reverse;
    assign o_sleeping       = slp_active;

    assign o_event_voltages = ca3_event_voltages;
    assign o_past_voltages = ca3_past_voltages;
    assign o_merged_voltages = ca3_merged_voltages;

    assign o_ordered_onehot = ca1_ordered_onehot;
    assign o_timestamps = ca1_timestamps;

    assign o_context_onehot = dgec_context_onehot;
    assign o_event_onehot = dgec_event_onehot;
    assign o_context_idx = dgec_context_idx;
    assign o_event_idx = dgec_event_idx;

    assign o_valid = fsm_valid;
    assign o_ready = fsm_ready;

endmodule : hippocampex_top
