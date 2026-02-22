// =============================================================================
// File: physics_engine.sv
// Description: Shallow Water Height-Field Cellular Automaton for 8x8 LED Grid
// =============================================================================
//
// This module implements a tilt-responsive fluid simulation using a height-field
// cellular automaton.  Each cell in the 8x8 grid stores a water height value.
// Every physics step, water flows between neighboring cells based on:
//
//   1. Height difference between adjacent cells (water flows downhill)
//   2. Gravity bias from the accelerometer (tilt shifts the "downhill" direction)
//
// The algorithm is fully parallel: all 112 inter-cell flows are computed in one
// clock cycle, and all 64 cell heights are updated in the next.  Total latency
// per physics step is 3 clock cycles.
//
// Water Conservation:
//   Every flow is a signed transfer between exactly two cells.  The sum of all
//   heights across the grid is invariant (modulo clamping at 0 / MAX_HEIGHT).
//
// Stability:
//   Each directional flow is clamped to at most 1/4 of the source cell's
//   height.  With 4 possible outflow directions, total drain per cell per
//   step <= 100% of its height, so heights can never go negative.
//
// Framebuffer:
//   A combinational output where each LED is ON if the corresponding cell's
//   height exceeds DISPLAY_THRESHOLD.
//
// Pipeline:
//   IDLE ──(update_tick)──> COMPUTE_FLOW ──> UPDATE_HEIGHT ──> DONE ──> IDLE
//                               1 cycle         1 cycle       1 cycle
//
// Resource Estimate (MAX 10 / Cyclone V):
//   ~1,200 flip-flops, ~2,500 LUTs, 0 DSP blocks, 0 memory bits
//
// =============================================================================

module physics_engine #(
    parameter int GRID_WIDTH        = 8,
    parameter int GRID_HEIGHT       = 8,
    parameter int HEIGHT_BITS       = 16,       // Bits per cell height (unsigned)
    parameter int DIFFUSION_SHIFT   = 2,        // Flow = delta >> shift (2 = 25%)
    parameter int GRAVITY_SHIFT     = 2,        // Bias = accel >> shift
    parameter int DISPLAY_THRESHOLD = 1024,     // LED ON if height > this
    parameter int INITIAL_HEIGHT    = 2048      // Height of initial blob cells
) (
    // Clock and reset
    input  logic clk,
    input  logic reset_n,

    // Control
    input  logic enable,
    input  logic update_tick,       // Pulse to trigger one physics step
    input  logic reset_fluid,       // Pulse to reset water to initial blob

    // Gravity input from accelerometer (signed Q8.8)
    input  logic signed [15:0] gravity_x,   // Positive = tilt right
    input  logic signed [15:0] gravity_y,   // Positive = tilt down

    // Framebuffer output (directly feeds MAX7219 display)
    output logic [(GRID_WIDTH * GRID_HEIGHT) - 1:0] framebuffer,

    // Status
    output logic update_done,       // Single-cycle pulse when step completes
    output logic busy               // High while computing
);

    // =========================================================================
    // Constants
    // =========================================================================
    localparam int MAX_HEIGHT = (1 << HEIGHT_BITS) - 1;

    // Initial blob boundaries (center 4x4)
    localparam int BLOB_R_LO = (GRID_HEIGHT / 2) - 2;  // 2
    localparam int BLOB_R_HI = (GRID_HEIGHT / 2) + 1;  // 5
    localparam int BLOB_C_LO = (GRID_WIDTH  / 2) - 2;  // 2
    localparam int BLOB_C_HI = (GRID_WIDTH  / 2) + 1;  // 5

    // =========================================================================
    // State Machine
    // =========================================================================
    typedef enum logic [1:0] {
        IDLE         = 2'b00,
        COMPUTE_FLOW = 2'b01,
        UPDATE_HEIGHT = 2'b10,
        DONE_STATE   = 2'b11
    } state_t;

    state_t state;

    // =========================================================================
    // Grid Storage
    // =========================================================================
    // height[r][c] : unsigned water height per cell
    logic [HEIGHT_BITS-1:0] height [0:GRID_HEIGHT-1][0:GRID_WIDTH-1];

    // =========================================================================
    // Flow Arrays (registered in COMPUTE_FLOW, consumed in UPDATE_HEIGHT)
    // =========================================================================
    // Vertical flows: vflow[r][c] = flow from cell (r,c) to cell (r+1,c)
    //   Positive = water moves downward; negative = water moves upward.
    //   r ranges 0..GRID_HEIGHT-2 (7 rows of edges for 8 rows of cells)
    logic signed [HEIGHT_BITS:0] vflow [0:GRID_HEIGHT-2][0:GRID_WIDTH-1];

    // Horizontal flows: hflow[r][c] = flow from cell (r,c) to cell (r,c+1)
    //   Positive = water moves rightward; negative = water moves leftward.
    //   c ranges 0..GRID_WIDTH-2 (7 columns of edges for 8 columns of cells)
    logic signed [HEIGHT_BITS:0] hflow [0:GRID_HEIGHT-1][0:GRID_WIDTH-2];

    // =========================================================================
    // Gravity Bias (scaled from accelerometer input)
    // =========================================================================
    // Arithmetic right shift preserves sign.
    // At 1g (accel = 256 Q8.8), GRAVITY_SHIFT=2 gives bias = 64 height units.
    logic signed [HEIGHT_BITS:0] x_bias;
    logic signed [HEIGHT_BITS:0] y_bias;

    assign x_bias = {{(HEIGHT_BITS - 15){gravity_x[15]}}, gravity_x} >>> GRAVITY_SHIFT;
    assign y_bias = {{(HEIGHT_BITS - 15){gravity_y[15]}}, gravity_y} >>> GRAVITY_SHIFT;

    // =========================================================================
    // Combinational Flow Computation
    // =========================================================================
    // For each edge between adjacent cells, compute the desired flow.
    //
    // Formula:
    //   delta    = h[source] - h[dest] + gravity_bias
    //   raw_flow = delta >>> DIFFUSION_SHIFT
    //   flow     = clamp(raw_flow, -(h[dest] >> 2), h[source] >> 2)
    //
    // The clamp ensures:
    //   - Positive flow doesn't drain more than 25% of source cell
    //   - Negative flow doesn't drain more than 25% of dest cell

    // Combinational flow results (before registration)
    logic signed [HEIGHT_BITS:0] vflow_comb [0:GRID_HEIGHT-2][0:GRID_WIDTH-1];
    logic signed [HEIGHT_BITS:0] hflow_comb [0:GRID_HEIGHT-1][0:GRID_WIDTH-2];

    // -- Vertical flows (56 edges) --
    genvar vr, vc;
    generate
        for (vr = 0; vr < GRID_HEIGHT - 1; vr = vr + 1) begin : gen_vflow_row
            for (vc = 0; vc < GRID_WIDTH; vc = vc + 1) begin : gen_vflow_col
                // Widen heights to signed (HEIGHT_BITS+1) for safe subtraction
                wire signed [HEIGHT_BITS:0] h_top    = {1'b0, height[vr][vc]};
                wire signed [HEIGHT_BITS:0] h_bottom = {1'b0, height[vr+1][vc]};

                // Delta with gravity bias
                wire signed [HEIGHT_BITS:0] delta = h_top - h_bottom + y_bias;

                // Raw flow (diffusion-scaled)
                wire signed [HEIGHT_BITS:0] raw = delta >>> DIFFUSION_SHIFT;

                // Clamp bounds (unsigned quarter-heights, widened to signed)
                wire signed [HEIGHT_BITS:0] max_pos = {1'b0, height[vr][vc]   >> 2};
                wire signed [HEIGHT_BITS:0] max_neg = {1'b0, height[vr+1][vc] >> 2};

                // Clamp: flow in [-max_neg, +max_pos]
                assign vflow_comb[vr][vc] = (raw > max_pos) ? max_pos :
                                            (raw < -max_neg) ? -max_neg :
                                            raw;
            end
        end
    endgenerate

    // -- Horizontal flows (56 edges) --
    genvar hr, hc;
    generate
        for (hr = 0; hr < GRID_HEIGHT; hr = hr + 1) begin : gen_hflow_row
            for (hc = 0; hc < GRID_WIDTH - 1; hc = hc + 1) begin : gen_hflow_col
                wire signed [HEIGHT_BITS:0] h_left  = {1'b0, height[hr][hc]};
                wire signed [HEIGHT_BITS:0] h_right = {1'b0, height[hr][hc+1]};

                wire signed [HEIGHT_BITS:0] delta = h_left - h_right + x_bias;
                wire signed [HEIGHT_BITS:0] raw   = delta >>> DIFFUSION_SHIFT;

                wire signed [HEIGHT_BITS:0] max_pos = {1'b0, height[hr][hc]   >> 2};
                wire signed [HEIGHT_BITS:0] max_neg = {1'b0, height[hr][hc+1] >> 2};

                assign hflow_comb[hr][hc] = (raw > max_pos) ? max_pos :
                                            (raw < -max_neg) ? -max_neg :
                                            raw;
            end
        end
    endgenerate

    // =========================================================================
    // Combinational Net-Flow per Cell
    // =========================================================================
    // net_flow[r][c] = (inflows) - (outflows) for cell (r,c).
    //
    // Sign convention:
    //   vflow[r][c] positive = water flows from (r,c) down to (r+1,c)
    //     → cell (r,c) loses vflow[r][c], cell (r+1,c) gains vflow[r][c]
    //   hflow[r][c] positive = water flows from (r,c) right to (r,c+1)
    //     → cell (r,c) loses hflow[r][c], cell (r,c+1) gains hflow[r][c]

    logic signed [HEIGHT_BITS+2:0] net_flow [0:GRID_HEIGHT-1][0:GRID_WIDTH-1];

    genvar nr, nc;
    generate
        for (nr = 0; nr < GRID_HEIGHT; nr = nr + 1) begin : gen_net_row
            for (nc = 0; nc < GRID_WIDTH; nc = nc + 1) begin : gen_net_col

                // Accumulate flows from each direction.
                // Boundary edges contribute zero.
                wire signed [HEIGHT_BITS:0] from_above =
                    (nr > 0)              ? vflow[nr-1][nc] : {(HEIGHT_BITS+1){1'b0}};
                wire signed [HEIGHT_BITS:0] to_below =
                    (nr < GRID_HEIGHT-1)  ? vflow[nr][nc]   : {(HEIGHT_BITS+1){1'b0}};
                wire signed [HEIGHT_BITS:0] from_left =
                    (nc > 0)              ? hflow[nr][nc-1]  : {(HEIGHT_BITS+1){1'b0}};
                wire signed [HEIGHT_BITS:0] to_right =
                    (nc < GRID_WIDTH-1)   ? hflow[nr][nc]    : {(HEIGHT_BITS+1){1'b0}};

                // Net = inflows - outflows
                // from_above: positive vflow means water came down INTO this cell
                // to_below:   positive vflow means water leaves this cell downward
                assign net_flow[nr][nc] = (from_above - to_below) +
                                          (from_left  - to_right);
            end
        end
    endgenerate

    // =========================================================================
    // State Machine & Sequential Logic
    // =========================================================================
    integer r_idx, c_idx;

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            // ---- Reset: initialize grid to center 4x4 blob ----
            state       <= IDLE;
            update_done <= 1'b0;

            for (r_idx = 0; r_idx < GRID_HEIGHT; r_idx = r_idx + 1) begin
                for (c_idx = 0; c_idx < GRID_WIDTH; c_idx = c_idx + 1) begin
                    if (r_idx >= BLOB_R_LO && r_idx <= BLOB_R_HI &&
                        c_idx >= BLOB_C_LO && c_idx <= BLOB_C_HI)
                        height[r_idx][c_idx] <= INITIAL_HEIGHT[HEIGHT_BITS-1:0];
                    else
                        height[r_idx][c_idx] <= {HEIGHT_BITS{1'b0}};
                end
            end

            // Clear flow registers
            for (r_idx = 0; r_idx < GRID_HEIGHT - 1; r_idx = r_idx + 1) begin
                for (c_idx = 0; c_idx < GRID_WIDTH; c_idx = c_idx + 1) begin
                    vflow[r_idx][c_idx] <= {(HEIGHT_BITS+1){1'b0}};
                end
            end
            for (r_idx = 0; r_idx < GRID_HEIGHT; r_idx = r_idx + 1) begin
                for (c_idx = 0; c_idx < GRID_WIDTH - 1; c_idx = c_idx + 1) begin
                    hflow[r_idx][c_idx] <= {(HEIGHT_BITS+1){1'b0}};
                end
            end

        end else if (reset_fluid) begin
            // ---- Reinitialize water to center blob ----
            state       <= IDLE;
            update_done <= 1'b0;

            for (r_idx = 0; r_idx < GRID_HEIGHT; r_idx = r_idx + 1) begin
                for (c_idx = 0; c_idx < GRID_WIDTH; c_idx = c_idx + 1) begin
                    if (r_idx >= BLOB_R_LO && r_idx <= BLOB_R_HI &&
                        c_idx >= BLOB_C_LO && c_idx <= BLOB_C_HI)
                        height[r_idx][c_idx] <= INITIAL_HEIGHT[HEIGHT_BITS-1:0];
                    else
                        height[r_idx][c_idx] <= {HEIGHT_BITS{1'b0}};
                end
            end

        end else begin

            // Default: deassert single-cycle pulse
            update_done <= 1'b0;

            case (state)

                // =============================================================
                // IDLE: Wait for update_tick
                // =============================================================
                IDLE: begin
                    if (enable && update_tick) begin
                        state <= COMPUTE_FLOW;
                    end
                end

                // =============================================================
                // COMPUTE_FLOW: Register all combinational flow values
                // =============================================================
                COMPUTE_FLOW: begin
                    for (r_idx = 0; r_idx < GRID_HEIGHT - 1; r_idx = r_idx + 1) begin
                        for (c_idx = 0; c_idx < GRID_WIDTH; c_idx = c_idx + 1) begin
                            vflow[r_idx][c_idx] <= vflow_comb[r_idx][c_idx];
                        end
                    end
                    for (r_idx = 0; r_idx < GRID_HEIGHT; r_idx = r_idx + 1) begin
                        for (c_idx = 0; c_idx < GRID_WIDTH - 1; c_idx = c_idx + 1) begin
                            hflow[r_idx][c_idx] <= hflow_comb[r_idx][c_idx];
                        end
                    end
                    state <= UPDATE_HEIGHT;
                end

                // =============================================================
                // UPDATE_HEIGHT: Apply registered flows to all cell heights
                // =============================================================
                UPDATE_HEIGHT: begin
                    for (r_idx = 0; r_idx < GRID_HEIGHT; r_idx = r_idx + 1) begin
                        for (c_idx = 0; c_idx < GRID_WIDTH; c_idx = c_idx + 1) begin
                            // Compute new height with net flow applied
                            // Widen current height to signed for safe addition
                            // net_flow is already signed and wide enough
                            if (($signed({1'b0, height[r_idx][c_idx]}) +
                                 net_flow[r_idx][c_idx]) < 0)
                                height[r_idx][c_idx] <= {HEIGHT_BITS{1'b0}};
                            else if (($signed({1'b0, height[r_idx][c_idx]}) +
                                      net_flow[r_idx][c_idx]) > MAX_HEIGHT)
                                height[r_idx][c_idx] <= MAX_HEIGHT[HEIGHT_BITS-1:0];
                            else
                                height[r_idx][c_idx] <=
                                    ($signed({1'b0, height[r_idx][c_idx]}) +
                                     net_flow[r_idx][c_idx]);
                        end
                    end
                    state <= DONE_STATE;
                end

                // =============================================================
                // DONE: Pulse update_done, return to IDLE
                // =============================================================
                DONE_STATE: begin
                    update_done <= 1'b1;
                    state       <= IDLE;
                end

                default: state <= IDLE;

            endcase
        end
    end

    // =========================================================================
    // Busy Flag
    // =========================================================================
    assign busy = (state != IDLE);

    // =========================================================================
    // Framebuffer Generation (combinational)
    // =========================================================================
    // Each LED is ON if the corresponding cell's height exceeds the threshold.

    genvar fr, fc;
    generate
        for (fr = 0; fr < GRID_HEIGHT; fr = fr + 1) begin : gen_fb_row
            for (fc = 0; fc < GRID_WIDTH; fc = fc + 1) begin : gen_fb_col
                assign framebuffer[fr * GRID_WIDTH + fc] =
                    (height[fr][fc] > DISPLAY_THRESHOLD[HEIGHT_BITS-1:0]);
            end
        end
    endgenerate

endmodule
