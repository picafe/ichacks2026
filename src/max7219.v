// SPDX-License-Identifier: MIT

`default_nettype none
`timescale 1ns / 1ps

/**
 * Generic MAX7219 LED Matrix Display Driver
 *
 * Drives NUM_MATRICES daisy-chained MAX7219 8x8 LED matrix controllers via SPI.
 * Default configuration: 4 matrices forming a 32x8 (W x H) display.
 *
 * The display is controlled via a flat framebuffer input where each bit maps
 * directly to one LED. The driver continuously refreshes the display from this
 * input, so external changes take effect on the next refresh cycle with zero
 * latency overhead.
 *
 * Framebuffer bit mapping:
 *
 *   i_framebuffer[ row * TOTAL_COLS + col ]
 *
 *     row in [0, 7]                       -- Y coordinate (vertical)
 *     col in [0, NUM_MATRICES * 8 - 1]    -- X coordinate (horizontal)
 *
 *   Matrix assignment (daisy-chain order):
 *     col  0-7  : Matrix 0  (first SPI word sent -- farthest from FPGA)
 *     col  8-15 : Matrix 1
 *     col 16-23 : Matrix 2
 *     col 24-31 : Matrix 3  (last SPI word sent -- closest to FPGA)
 *
 *   Example: light LED at (x=5, y=3) --> set i_framebuffer[3*32 + 5] = 1'b1
 *
 * State machine overview:
 *
 *   IDLE ---(i_enable)---> SEND <---> NEXT ---> SEND ---> ...
 *                           |                    |
 *                           | (CS cycle:         | (CS latch, advance
 *                           |  send N words)     |  to next cmd/row)
 *
 *   Commands are issued in order:
 *     1. INIT  (x4 cmds: test off, scan limit, decode off, brightness)
 *     2. ENABLE (display on)
 *     3. ROW   (rows 0-7, continuous loop)
 *
 * Dependencies:
 *   Requires silife_spi_master from src/spi_master.v
 */
module max7219_display #(
    parameter NUM_MATRICES = 4,  // Number of daisy-chained MAX7219 modules
    parameter SPI_CLK_DIV  = 2   // SPI half-bit clock cycles (controls SPI speed)
) (
    input wire clk,
    input wire reset,                                      // Active-high synchronous reset
    input wire i_enable,                                   // Enable display refresh
    input wire [(NUM_MATRICES * 64) - 1:0] i_framebuffer,  // One bit per LED
    input wire [3:0] i_brightness,                         // Global brightness 0-15

    // MAX7219 SPI interface
    output reg  o_cs,    // Directly drives MAX7219 CS/LOAD pin
    output wire o_sck,   // SPI clock
    output wire o_mosi,  // SPI data out
    output wire o_busy   // High while driver is active (not idle)
);

    // =========================================================================
    // Constants
    // =========================================================================
    localparam COLS_PER_MATRIX = 8;
    localparam TOTAL_COLS      = NUM_MATRICES * COLS_PER_MATRIX;

    // matrix_index counts from 0 to NUM_MATRICES (inclusive),
    // so it needs enough bits to represent the value NUM_MATRICES itself
    localparam MIDX_BITS = $clog2(NUM_MATRICES + 1);

    // Framebuffer offset width: must hold values up to
    // (7 * TOTAL_COLS + (NUM_MATRICES-1) * 8) = NUM_MATRICES*64 - 8
    localparam FB_IDX_BITS = $clog2(NUM_MATRICES * 64);

    // Sized constant for the matrix_index comparison
    localparam [MIDX_BITS-1:0] NUM_MATRICES_U = NUM_MATRICES[MIDX_BITS-1:0];

    // States
    localparam [1:0] STATE_IDLE = 2'd0;  // Waiting for i_enable
    localparam [1:0] STATE_SEND = 2'd1;  // Sending SPI words in a CS cycle
    localparam [1:0] STATE_NEXT = 2'd2;  // CS latch, advance to next command

    // Command types (what kind of SPI word to send)
    localparam [1:0] CMD_INIT   = 2'd0;  // Initialization registers
    localparam [1:0] CMD_ENABLE = 2'd1;  // Display enable register
    localparam [1:0] CMD_ROW    = 2'd2;  // Row pixel data

    // =========================================================================
    // Registers
    // =========================================================================
    reg [1:0]           state;
    reg [1:0]           cmd_type;
    reg [MIDX_BITS-1:0] matrix_index;
    reg [1:0]           init_index;    // Which init command (0-3)
    reg [2:0]           row_index;     // Which display row (0-7)

    // SPI control
    reg [15:0] spi_word;
    reg [15:0] spi_word_latched;
    reg        spi_start;
    wire       spi_busy;

    assign o_busy = (state != STATE_IDLE);

    // =========================================================================
    // Framebuffer data extraction
    // =========================================================================
    // Extracts 8 bits for the current matrix_index and row_index.
    // Pre-compute offset as a uniformly-sized wire to avoid mixed-width
    // arithmetic warnings. The variable part-select width (8) is constant.
    wire [7:0] fb_data;
    wire [FB_IDX_BITS-1:0] fb_offset;
    assign fb_offset = ({{(FB_IDX_BITS-3){1'b0}}, row_index} * TOTAL_COLS[FB_IDX_BITS-1:0])
                     + ({{(FB_IDX_BITS-MIDX_BITS){1'b0}}, matrix_index} * COLS_PER_MATRIX[FB_IDX_BITS-1:0]);
    assign fb_data = i_framebuffer[fb_offset +: COLS_PER_MATRIX];

    // Row register address (1-indexed: 0x01 = row 0, 0x08 = row 7)
    // Widen to 4 bits to avoid truncation on row_index=7 (+1 = 8)
    wire [3:0] row_addr;
    assign row_addr = {1'b0, row_index} + 4'd1;

    // =========================================================================
    // SPI word selection (combinational)
    // =========================================================================
    always @(*) begin
        spi_word = 16'h0000;  // Default: NOP
        case (cmd_type)
            CMD_INIT: begin
                case (init_index)
                    2'd0: spi_word = {8'h0F, 8'h00};               // Disable test mode
                    2'd1: spi_word = {8'h0B, 8'h07};               // Scan limit = 8
                    2'd2: spi_word = {8'h09, 8'h00};               // Disable decode mode
                    2'd3: spi_word = {8'h0A, 4'h0, i_brightness};  // Set brightness
                    default: spi_word = {8'h0F, 8'h00};
                endcase
            end
            CMD_ENABLE: spi_word = {8'h0C, 8'h01};                 // Enable display
            CMD_ROW:    spi_word = {4'b0, row_addr, fb_data};      // Row data
            default:    spi_word = 16'h0000;
        endcase
    end

    // =========================================================================
    // SPI word latch
    // =========================================================================
    // The SPI master reads i_word continuously during transmission (not just at
    // start). Since matrix_index advances in the same cycle as spi_start, the
    // combinational spi_word would change mid-transmission for CMD_ROW.
    //
    // This latch captures spi_word when no SPI activity is pending, then holds
    // it stable for the entire transmission duration.
    //
    // Timing guarantee:
    //   - Capture happens on guard-pass cycles (!spi_busy && !spi_start)
    //   - At that moment, spi_word reflects the CURRENT indices (pre-advance)
    //   - On the next cycle, spi_start=1 blocks the latch from re-capturing
    //   - On the cycle after, spi_busy=1 continues blocking
    //   - The SPI master sees the correct, stable word throughout
    always @(posedge clk) begin
        if (reset)
            spi_word_latched <= 16'h0000;
        else if (!spi_busy && !spi_start)
            spi_word_latched <= spi_word;
    end

    // =========================================================================
    // SPI master instance
    // =========================================================================
    silife_spi_master #(
        .HALF_BIT_CYCLES(SPI_CLK_DIV)
    ) spi_master (
        .reset  (reset),
        .clk    (clk),
        .i_word (spi_word_latched),
        .i_start(spi_start),
        .o_sck  (o_sck),
        .o_mosi (o_mosi),
        .o_busy (spi_busy)
    );

    // =========================================================================
    // Main state machine
    // =========================================================================
    //
    // CS cycle protocol (one cycle per init command, enable, or row):
    //
    //   STATE_SEND: CS is low. Send NUM_MATRICES SPI words (one per matrix).
    //               matrix_index counts 0 to NUM_MATRICES-1, starting SPI
    //               for each. When matrix_index reaches NUM_MATRICES, all
    //               words have been sent: pull CS high and go to STATE_NEXT.
    //
    //   STATE_NEXT: CS is high (one-cycle latch pulse). Advance init_index,
    //               row_index, or cmd_type as needed. Reset matrix_index to 0,
    //               pull CS low, and return to STATE_SEND. The one-cycle gap
    //               ensures all index updates settle before spi_word is
    //               computed in the next STATE_SEND cycle.
    //
    always @(posedge clk) begin
        if (reset) begin
            state        <= STATE_IDLE;
            cmd_type     <= CMD_INIT;
            init_index   <= 2'd0;
            row_index    <= 3'd0;
            matrix_index <= {MIDX_BITS{1'b0}};
            o_cs         <= 1'b1;
            spi_start    <= 1'b0;
        end else begin
            spi_start <= 1'b0;

            if (!i_enable && state != STATE_IDLE) begin
                // Driver disabled: return to idle immediately
                state <= STATE_IDLE;
                o_cs  <= 1'b1;
            end else begin
                case (state)
                    // ---------------------------------------------------------
                    // IDLE: Wait for enable, then set up for first init command
                    // ---------------------------------------------------------
                    STATE_IDLE: begin
                        if (i_enable) begin
                            cmd_type     <= CMD_INIT;
                            init_index   <= 2'd0;
                            row_index    <= 3'd0;
                            matrix_index <= {MIDX_BITS{1'b0}};
                            o_cs         <= 1'b0;  // Pull CS low
                            state        <= STATE_SEND;
                            // Don't set spi_start here -- let indices settle
                            // for one cycle so spi_word is correct on first
                            // STATE_SEND entry.
                        end
                    end

                    // ---------------------------------------------------------
                    // SEND: Send the current command to all matrices
                    // ---------------------------------------------------------
                    STATE_SEND: begin
                        if (!spi_start && !spi_busy) begin
                            if (matrix_index < NUM_MATRICES_U) begin
                                // Start SPI for current matrix_index.
                                // The latch captures spi_word (with current
                                // indices) this cycle, before the non-blocking
                                // advance takes effect.
                                spi_start    <= 1'b1;
                                matrix_index <= matrix_index + 1'b1;
                            end else begin
                                // All matrices have been sent to -- latch CS
                                o_cs  <= 1'b1;
                                state <= STATE_NEXT;
                            end
                        end
                    end

                    // ---------------------------------------------------------
                    // NEXT: CS high (latch pulse). Advance to next command.
                    // ---------------------------------------------------------
                    STATE_NEXT: begin
                        // Reset matrix counter and pull CS low for next cycle
                        matrix_index <= {MIDX_BITS{1'b0}};
                        o_cs         <= 1'b0;
                        state        <= STATE_SEND;

                        case (cmd_type)
                            CMD_INIT: begin
                                if (init_index < 2'd3) begin
                                    init_index <= init_index + 2'd1;
                                end else begin
                                    cmd_type <= CMD_ENABLE;
                                end
                            end

                            CMD_ENABLE: begin
                                cmd_type  <= CMD_ROW;
                                row_index <= 3'd0;
                            end

                            CMD_ROW: begin
                                // row_index wraps 7 -> 0 naturally (3-bit)
                                row_index <= row_index + 3'd1;
                            end

                            default: begin
                                state <= STATE_IDLE;
                                o_cs  <= 1'b1;
                            end
                        endcase
                    end

                    default: begin
                        state <= STATE_IDLE;
                        o_cs  <= 1'b1;
                    end
                endcase
            end
        end
    end

endmodule
