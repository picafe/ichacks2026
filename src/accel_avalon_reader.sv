// =============================================================================
// File: accel_avalon_reader.sv
// Description: Avalon Bus Reader for Altera UP Accelerometer SPI IP Core
// =============================================================================
//
// This module drives the Avalon MM slave interface of the Altera University
// Program's Accelerometer SPI Mode Core to periodically read ADXL345
// acceleration data (X, Y, Z axes).
//
// The UP Accelerometer IP core handles:
//   - SPI bus timing and protocol (3-wire SPI Mode 3)
//   - Auto-initialization of the ADXL345 on reset (±2g, measurement mode)
//   - Serialization/deserialization of register read/write transactions
//
// This module handles:
//   - Periodic readout of DATAX0..DATAZ1 (registers 0x32–0x37)
//   - Assembly of byte pairs into signed 16-bit acceleration values
//   - Zero-point calibration (offset subtraction on calibrate pulse)
//
// UP Accelerometer IP Register Map (Avalon side):
//   Offset 0: Address register (W)   — bits [5:0] = ADXL345 register address
//   Offset 1: Data register    (R/W) — initiates SPI transfer, returns result
//
// Reading an ADXL345 register via the IP core:
//   1. Write target register address to Avalon offset 0
//   2. Read from Avalon offset 1 → triggers SPI read, returns data byte
//
// =============================================================================

module accel_avalon_reader #(
    parameter int CLOCK_FREQ_HZ  = 50_000_000,
    parameter int SAMPLE_RATE_HZ = 100
) (
    // Clock and reset
    input  logic clk,
    input  logic reset_n,

    // Control
    input  logic enable,
    input  logic calibrate,     // Pulse: store current reading as zero offset

    // Avalon MM master interface (directly wired to UP Accelerometer IP slave)
    output logic        av_address,     // 1-bit: 0 = address reg, 1 = data reg
    output logic        av_read,
    output logic        av_write,
    output logic        av_chipselect,
    output logic [7:0]  av_writedata,
    input  logic [7:0]  av_readdata,
    input  logic        av_waitrequest,

    // Acceleration output (signed, 13-bit effective in 16-bit container)
    output logic signed [15:0] accel_x,
    output logic signed [15:0] accel_y,
    output logic signed [15:0] accel_z,
    output logic               data_valid,  // Single-cycle pulse when new data ready

    // Status
    output logic ready,         // High after first successful read
    output logic error          // Reserved for future use
);

    // =========================================================================
    // Constants
    // =========================================================================

    // ADXL345 data register addresses (6 consecutive bytes)
    localparam logic [5:0] DATAX0_ADDR = 6'h32;
    localparam logic [5:0] DATAX1_ADDR = 6'h33;
    localparam logic [5:0] DATAY0_ADDR = 6'h34;
    localparam logic [5:0] DATAY1_ADDR = 6'h35;
    localparam logic [5:0] DATAZ0_ADDR = 6'h36;
    localparam logic [5:0] DATAZ1_ADDR = 6'h37;

    // Number of registers to read per sample
    localparam int NUM_REGS = 6;

    // Sample tick divider
    localparam int SAMPLE_TICK_COUNT = CLOCK_FREQ_HZ / SAMPLE_RATE_HZ;

    // Startup delay: allow UP IP core's auto-init to complete (~50 ms)
    localparam int INIT_DELAY_CYCLES = CLOCK_FREQ_HZ / 20;  // 50 ms

    // =========================================================================
    // State Machine
    // =========================================================================

    typedef enum logic [3:0] {
        S_INIT_WAIT,    // Wait for UP IP auto-initialization to finish
        S_IDLE,         // Wait for sample tick
        S_SET_ADDR,     // Write ADXL345 register address to Avalon offset 0
        S_WAIT_ADDR,    // Wait for address write to complete (waitrequest)
        S_READ_DATA,    // Read data from Avalon offset 1
        S_WAIT_DATA,    // Wait for data read to complete (waitrequest)
        S_STORE_BYTE,   // Store the received byte, advance to next register
        S_ASSEMBLE,     // Combine byte pairs, apply calibration, output results
        S_ERROR         // Reserved
    } state_t;

    state_t state;

    // =========================================================================
    // Registers
    // =========================================================================

    // Sample tick generator
    logic [$clog2(SAMPLE_TICK_COUNT)-1:0] sample_ctr;
    logic sample_tick;

    // Init delay counter
    logic [$clog2(INIT_DELAY_CYCLES)-1:0] init_ctr;

    // Register read sequencing
    logic [2:0] reg_index;  // 0–5: which of the 6 data registers we're reading
    logic [5:0] target_addr;

    // Raw byte storage for current read cycle
    logic [7:0] raw_bytes [NUM_REGS-1:0];  // [0]=X0, [1]=X1, [2]=Y0, [3]=Y1, [4]=Z0, [5]=Z1

    // Assembled raw values (before calibration)
    logic signed [15:0] raw_x, raw_y, raw_z;

    // Calibration offsets
    logic signed [15:0] offset_x, offset_y, offset_z;
    logic                calibration_stored;

    // First-read flag
    logic first_read_done;

    // =========================================================================
    // Register Address LUT
    // =========================================================================

    // Map reg_index (0–5) to ADXL345 register address
    always_comb begin
        case (reg_index)
            3'd0:    target_addr = DATAX0_ADDR;
            3'd1:    target_addr = DATAX1_ADDR;
            3'd2:    target_addr = DATAY0_ADDR;
            3'd3:    target_addr = DATAY1_ADDR;
            3'd4:    target_addr = DATAZ0_ADDR;
            3'd5:    target_addr = DATAZ1_ADDR;
            default: target_addr = DATAX0_ADDR;
        endcase
    end

    // =========================================================================
    // Sample Tick Generator
    // =========================================================================

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            sample_ctr  <= '0;
            sample_tick <= 1'b0;
        end else begin
            if (sample_ctr >= SAMPLE_TICK_COUNT[$clog2(SAMPLE_TICK_COUNT)-1:0] - 1) begin
                sample_ctr  <= '0;
                sample_tick <= 1'b1;
            end else begin
                sample_ctr  <= sample_ctr + 1;
                sample_tick <= 1'b0;
            end
        end
    end

    // =========================================================================
    // Main State Machine
    // =========================================================================

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            state              <= S_INIT_WAIT;
            init_ctr           <= '0;
            reg_index          <= 3'd0;
            av_address         <= 1'b0;
            av_read            <= 1'b0;
            av_write           <= 1'b0;
            av_chipselect      <= 1'b0;
            av_writedata       <= 8'h00;
            accel_x            <= 16'sd0;
            accel_y            <= 16'sd0;
            accel_z            <= 16'sd0;
            data_valid         <= 1'b0;
            raw_x              <= 16'sd0;
            raw_y              <= 16'sd0;
            raw_z              <= 16'sd0;
            offset_x           <= 16'sd0;
            offset_y           <= 16'sd0;
            offset_z           <= 16'sd0;
            calibration_stored <= 1'b0;
            first_read_done    <= 1'b0;
            for (int i = 0; i < NUM_REGS; i++) begin
                raw_bytes[i] <= 8'h00;
            end
        end else begin
            // Default: deassert single-cycle signals
            data_valid    <= 1'b0;
            av_read       <= 1'b0;
            av_write      <= 1'b0;
            av_chipselect <= 1'b0;

            case (state)

                // ---------------------------------------------------------
                // Wait for UP IP core auto-initialization (~50 ms)
                // ---------------------------------------------------------
                S_INIT_WAIT: begin
                    if (init_ctr >= INIT_DELAY_CYCLES[$clog2(INIT_DELAY_CYCLES)-1:0] - 1) begin
                        state <= S_IDLE;
                    end else begin
                        init_ctr <= init_ctr + 1;
                    end
                end

                // ---------------------------------------------------------
                // Wait for sample tick
                // ---------------------------------------------------------
                S_IDLE: begin
                    if (enable && sample_tick) begin
                        reg_index <= 3'd0;
                        state     <= S_SET_ADDR;
                    end
                end

                // ---------------------------------------------------------
                // Write ADXL345 register address to IP address register
                // Avalon: address=0 (address reg), write=1
                // ---------------------------------------------------------
                S_SET_ADDR: begin
                    av_address    <= 1'b0;          // Offset 0 = address register
                    av_chipselect <= 1'b1;
                    av_write      <= 1'b1;
                    av_writedata  <= {2'b00, target_addr};  // Bits [5:0] = register address
                    state         <= S_WAIT_ADDR;
                end

                // ---------------------------------------------------------
                // Hold write until waitrequest deasserts
                // ---------------------------------------------------------
                S_WAIT_ADDR: begin
                    av_address    <= 1'b0;
                    av_chipselect <= 1'b1;
                    av_write      <= 1'b1;
                    av_writedata  <= {2'b00, target_addr};

                    if (!av_waitrequest) begin
                        // Write accepted — move to read phase
                        av_write      <= 1'b0;
                        av_chipselect <= 1'b0;
                        state         <= S_READ_DATA;
                    end
                end

                // ---------------------------------------------------------
                // Read data from IP data register
                // Avalon: address=1 (data reg), read=1
                // This triggers an SPI transfer to the ADXL345
                // ---------------------------------------------------------
                S_READ_DATA: begin
                    av_address    <= 1'b1;          // Offset 1 = data register
                    av_chipselect <= 1'b1;
                    av_read       <= 1'b1;
                    state         <= S_WAIT_DATA;
                end

                // ---------------------------------------------------------
                // Hold read until waitrequest deasserts, then capture data
                // ---------------------------------------------------------
                S_WAIT_DATA: begin
                    av_address    <= 1'b1;
                    av_chipselect <= 1'b1;
                    av_read       <= 1'b1;

                    if (!av_waitrequest) begin
                        // Data is valid on readdata when waitrequest deasserts
                        raw_bytes[reg_index] <= av_readdata;
                        av_read              <= 1'b0;
                        av_chipselect        <= 1'b0;
                        state                <= S_STORE_BYTE;
                    end
                end

                // ---------------------------------------------------------
                // Advance to next register or finish
                // ---------------------------------------------------------
                S_STORE_BYTE: begin
                    if (reg_index < 3'd5) begin
                        reg_index <= reg_index + 3'd1;
                        state     <= S_SET_ADDR;
                    end else begin
                        state <= S_ASSEMBLE;
                    end
                end

                // ---------------------------------------------------------
                // Assemble byte pairs into 16-bit values, apply calibration
                // ---------------------------------------------------------
                S_ASSEMBLE: begin
                    // Combine LSB/MSB pairs (little-endian: [1] is high byte)
                    raw_x <= $signed({raw_bytes[1], raw_bytes[0]});
                    raw_y <= $signed({raw_bytes[3], raw_bytes[2]});
                    raw_z <= $signed({raw_bytes[5], raw_bytes[4]});

                    // Apply calibration offset
                    accel_x <= $signed({raw_bytes[1], raw_bytes[0]}) - offset_x;
                    accel_y <= $signed({raw_bytes[3], raw_bytes[2]}) - offset_y;
                    accel_z <= $signed({raw_bytes[5], raw_bytes[4]}) - offset_z;

                    data_valid      <= 1'b1;
                    first_read_done <= 1'b1;
                    state           <= S_IDLE;
                end

                // ---------------------------------------------------------
                // Error state (reserved — returns to idle on next tick)
                // ---------------------------------------------------------
                S_ERROR: begin
                    state <= S_IDLE;
                end

                default: state <= S_IDLE;

            endcase

            // =================================================================
            // Calibration: store current raw reading as zero offset
            // Handled outside the state case to allow capture from any state
            // =================================================================
            if (calibrate && first_read_done) begin
                offset_x           <= raw_x;
                offset_y           <= raw_y;
                offset_z           <= raw_z;
                calibration_stored <= 1'b1;
            end
        end
    end

    // =========================================================================
    // Status Outputs
    // =========================================================================

    assign ready = first_read_done;
    assign error = (state == S_ERROR);

endmodule
