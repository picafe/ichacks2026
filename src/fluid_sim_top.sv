// =============================================================================
// File: fluid_sim_top.sv
// Description: Top-Level Module for LED Matrix Fluid Simulation on DE10-Lite
// =============================================================================
//
// This is the top-level integration module for the tilt-controlled fluid
// simulation system targeting the DE10-Lite FPGA board (MAX 10 10M50DAF484C7G).
//
// It instantiates and connects all subsystems:
//   1. Altera UP Accelerometer SPI Mode Core (Quartus IP — black-box)
//   2. Avalon bus reader FSM (drives IP to read X/Y/Z data)
//   3. Physics engine (shallow water height-field automaton, 8x8 grid)
//   4. MAX7219 LED matrix driver (single 8x8 matrix via SPI on GPIO)
//
// Accelerometer:
//   The DE10-Lite has an onboard ADXL345 connected via 3-wire SPI.
//   The Altera UP Accelerometer SPI IP core manages all SPI communication
//   and auto-initializes the ADXL345 on reset (±16g, full resolution, measurement mode).
//   Our accel_avalon_reader FSM periodically reads X/Y/Z data through the
//   IP core's Avalon MM interface — no custom SPI logic needed.
//
// LED Matrix:
//   A single MAX7219 8×8 LED matrix is connected externally via the GPIO
//   expansion header: GPIO[0]=MOSI, GPIO[1]=SCLK, GPIO[2]=CS.
//
// Controls:
//   KEY[0] — Active-low system reset
//   KEY[1] — Reset fluid to initial blob + recalibrate accelerometer
//   LEDR[9:0] — Status LEDs
//
// ---- Generating the UP Accelerometer IP Core in Quartus ---------------------
//
//   1. Tools > Platform Designer (QSys)
//   2. Search: "Accelerometer" under University Program > Input
//   3. Select "Altera UP Accelerometer SPI Mode Core"
//   4. Name the system (e.g. "gsens"), generate HDL
//   5. Add the generated .qip file to the project (gsens/synthesis/gsens.qip)
//   6. The wrapper module name matches the system name (e.g. "gsens").
//      Port names use legacy I2C_ prefixes but the core operates in SPI mode.
//      See gsens/gsens_inst.v for the exact instantiation template.
//
// ---- DE10-Lite Pin Assignments (directly from user manual Table 3-13) -------
//
//   Signal          | FPGA Pin  | I/O Standard
//   ----------------+-----------+-------------
//   GSENSOR_SDI     | PIN_V11   | 3.3-V LVTTL    SPI 3-wire data (inout)
//   GSENSOR_SDO     | PIN_V12   | 3.3-V LVTTL    4-wire data out / addr select
//   GSENSOR_CS_N    | PIN_AB16  | 3.3-V LVTTL    SPI chip select (active-low)
//   GSENSOR_SCLK    | PIN_AB15  | 3.3-V LVTTL    SPI clock
//   GSENSOR_INT1    | PIN_Y14   | 3.3-V LVTTL    Interrupt 1
//   GSENSOR_INT2    | PIN_Y13   | 3.3-V LVTTL    Interrupt 2
//
// =============================================================================

module fluid_sim_top #(
    // System parameters
    parameter int CLOCK_FREQ_HZ          = 50_000_000,
    parameter int ACCEL_SAMPLE_RATE_HZ   = 100,
    parameter int PHYSICS_UPDATE_RATE_HZ = 60,

    // SPI parameters (LED matrix only — accelerometer SPI is inside IP core)
    parameter int SPI_LED_FREQ_HZ = 10_000_000,

    // Physics parameters (shallow water automaton)
    parameter int GRID_WIDTH        = 8,
    parameter int GRID_HEIGHT       = 8,
    parameter int HEIGHT_BITS       = 16,
    parameter int DIFFUSION_SHIFT   = 2,        // Flow rate: delta >> shift
    parameter int GRAVITY_SHIFT     = 2,        // Tilt sensitivity: accel >> shift
    parameter int DISPLAY_THRESHOLD = 1024,     // LED on if height > this
    parameter int INITIAL_HEIGHT    = 2048,     // Starting height for blob cells

    // Display parameters
    parameter int MAX7219_COUNT      = 1,       // Single 8x8 matrix
    parameter int DEFAULT_BRIGHTNESS = 8
) (
    // =====================================================================
    // Clock
    // =====================================================================
    input  logic MAX10_CLK1_50,             // 50 MHz system clock (PIN_P11)

    // =====================================================================
    // Push Buttons (active-low)
    // =====================================================================
    input  logic [1:0] KEY,                 // KEY[0]=reset, KEY[1]=reset fluid

    // =====================================================================
    // LEDs
    // =====================================================================
    output logic [9:0] LEDR,                // Status/debug LEDs

    // =====================================================================
    // On-board ADXL345 Accelerometer (directly from DE10-Lite user manual)
    // =====================================================================
    inout  wire  GSENSOR_SDI,               // SPI 3-wire bidirectional data
    output logic GSENSOR_SDO,               // SPI 4-wire data out (unused in 3-wire)
    output logic GSENSOR_CS_N,              // SPI chip select (active-low)
    output logic GSENSOR_SCLK,              // SPI clock
    input  logic GSENSOR_INT1,              // Interrupt output 1
    input  logic GSENSOR_INT2,              // Interrupt output 2

    // =====================================================================
    // GPIO Expansion Header — MAX7219 LED Matrix
    // =====================================================================
    // Connect:  GPIO[0] → MAX7219 DIN (MOSI)
    //           GPIO[1] → MAX7219 CLK (SCLK)
    //           GPIO[2] → MAX7219 CS/LOAD
    output logic [2:0] GPIO
);

    // =========================================================================
    // Internal Signals
    // =========================================================================

    // Clock alias (for readability)
    logic clk;
    assign clk = MAX10_CLK1_50;

    // Synchronized reset (active-low, derived from KEY[0])
    logic sys_reset_n;

    // Reset-fluid / calibrate button (debounced, single-cycle pulse)
    logic reset_fluid_pulse;

    // Avalon MM interface between reader FSM and UP Accelerometer IP
    logic        av_address;
    logic        av_read;
    logic        av_write;
    logic        av_chipselect;
    logic [7:0]  av_writedata;
    logic [7:0]  av_readdata;
    logic        av_waitrequest;

    // Accelerometer data from reader FSM
    logic signed [15:0] accel_x, accel_y, accel_z;
    logic               accel_data_valid;
    logic               accel_ready;
    logic               accel_error;

    // Gravity vector to physics engine (Q8.8)
    logic signed [15:0] gravity_x, gravity_y;

    // Physics engine outputs
    logic physics_update_done;
    logic physics_busy;

    // Framebuffer (physics engine → MAX7219 display)
    logic [(GRID_WIDTH * GRID_HEIGHT) - 1:0] frame_buffer;

    // Physics tick
    logic physics_update_tick;

    // MAX7219 status
    logic display_busy;

    // =========================================================================
    // Reset Synchronizer
    // =========================================================================
    // KEY[0] is active-low, directly used as async reset.
    // Two-stage synchronizer generates a clean active-low sys_reset_n.

    logic [1:0] reset_sync;

    always_ff @(posedge clk or negedge KEY[0]) begin
        if (!KEY[0])
            reset_sync <= 2'b00;
        else
            reset_sync <= {reset_sync[0], 1'b1};
    end

    assign sys_reset_n = reset_sync[1];

    // =========================================================================
    // Button Debouncer — KEY[1] (Reset Fluid + Recalibrate)
    // =========================================================================
    // Simple 2-stage synchronizer + falling-edge detector.
    // KEY[1] is active-low: pressed = 0, released = 1.
    // We detect the press (falling edge of the synchronized signal).

    logic [1:0] key1_sync;
    logic       key1_prev;

    always_ff @(posedge clk or negedge sys_reset_n) begin
        if (!sys_reset_n) begin
            key1_sync <= 2'b11;
            key1_prev <= 1'b1;
        end else begin
            key1_sync <= {key1_sync[0], KEY[1]};
            key1_prev <= key1_sync[1];
        end
    end

    // Single-cycle pulse on press (high-to-low transition of synced signal)
    assign reset_fluid_pulse = key1_prev & ~key1_sync[1];

    // =========================================================================
    // Physics Update Tick Generator (PHYSICS_UPDATE_RATE_HZ from CLOCK_FREQ_HZ)
    // =========================================================================

    localparam int PHYSICS_TICK_COUNT = CLOCK_FREQ_HZ / PHYSICS_UPDATE_RATE_HZ;
    logic [$clog2(PHYSICS_TICK_COUNT)-1:0] physics_tick_ctr;

    always_ff @(posedge clk or negedge sys_reset_n) begin
        if (!sys_reset_n) begin
            physics_tick_ctr    <= '0;
            physics_update_tick <= 1'b0;
        end else begin
            if (physics_tick_ctr >= PHYSICS_TICK_COUNT - 1) begin
                physics_tick_ctr    <= '0;
                physics_update_tick <= 1'b1;
            end else begin
                physics_tick_ctr    <= physics_tick_ctr + 1;
                physics_update_tick <= 1'b0;
            end
        end
    end

    // =========================================================================
    // Accelerometer SPI IP Core (QSys-generated "gsens" wrapper)
    // =========================================================================
    //
    // Generated via Platform Designer (QSys):
    //   University Program > Input > Accelerometer SPI Mode Core
    //   Output name: gsens  →  gsens/synthesis/gsens.v
    //
    // The core manages:
    //   - 3-wire SPI protocol with on-board ADXL345
    //   - Auto-initialization on reset (±16g, full resolution, measurement mode)
    //   - Avalon MM slave interface for register access
    //
    // Note: The generated IP uses legacy port names (I2C_SDAT, I2C_SCLK)
    //       despite operating in SPI mode — this is a naming artifact only.
    //       The underlying serial_bus_controller implements SPI, not I2C.
    //
    // Key signals:
    //   ACTIVE-HIGH reset (inverted from sys_reset_n)
    //   I2C_SDAT is inout (3-wire SPI bidirectional data → GSENSOR_SDI)
    //   G_SENSOR_CS_N is chip select (active-low → GSENSOR_CS_N)
    //   G_SENSOR_INT is interrupt input (directly from ADXL345)
    //

    gsens u_accel_ip (
        // Clock & reset
        .clk           (clk),
        .reset         (~sys_reset_n),              // Active-high reset

        // Avalon MM slave — directly driven by accel_avalon_reader
        .address       (av_address),
        .byteenable    (1'b1),
        .read          (av_read),
        .write         (av_write),
        .writedata     (av_writedata),
        .readdata      (av_readdata),
        .waitrequest   (av_waitrequest),

        // Interrupt
        .irq           (),                          // Not used — we poll

        // SPI signals to on-board ADXL345 (legacy I2C_ naming in IP)
        .I2C_SDAT      (GSENSOR_SDI),               // inout: 3-wire SPI data
        .I2C_SCLK      (GSENSOR_SCLK),              // SPI clock
        .G_SENSOR_CS_N (GSENSOR_CS_N),               // SPI chip select
        .G_SENSOR_INT  (GSENSOR_INT1)                // Interrupt from ADXL345
    );

    // GSENSOR_SDO: In 3-wire SPI mode this pin is unused by the ADXL345.
    // Drive high to select I2C address 0x1D if the chip ever falls
    // back to I2C mode (defensive — won't affect SPI operation).
    assign GSENSOR_SDO = 1'b1;

    // =========================================================================
    // Accelerometer Avalon Bus Reader FSM
    // =========================================================================
    //
    // Periodically reads 6 data registers (DATAX0..DATAZ1) from the UP
    // Accelerometer IP core through its Avalon interface.
    // Assembles signed 16-bit X/Y/Z values with zero-point calibration.

    accel_avalon_reader #(
        .CLOCK_FREQ_HZ  (CLOCK_FREQ_HZ),
        .SAMPLE_RATE_HZ (ACCEL_SAMPLE_RATE_HZ)
    ) u_accel_reader (
        .clk             (clk),
        .reset_n         (sys_reset_n),
        .enable          (1'b1),
        .calibrate       (reset_fluid_pulse),   // Recalibrate on same button

        // Avalon MM master → UP IP slave
        .av_address      (av_address),
        .av_read         (av_read),
        .av_write        (av_write),
        .av_chipselect   (av_chipselect),
        .av_writedata    (av_writedata),
        .av_readdata     (av_readdata),
        .av_waitrequest  (av_waitrequest),

        // Acceleration output
        .accel_x         (accel_x),
        .accel_y         (accel_y),
        .accel_z         (accel_z),
        .data_valid      (accel_data_valid),

        // Status
        .ready           (accel_ready),
        .error           (accel_error)
    );

    // =========================================================================
    // Gravity Vector Mapping
    // =========================================================================
    //
    // The ADXL345 is configured for ±16g range with FULL_RES enabled
    // (register 0x31 = 0x4B).  In full-resolution mode the scale factor
    // is always 3.9 mg/LSB regardless of range, so 1g ≈ 256 LSB.
    // The physics engine expects signed Q8.8, where 1.0 = 0x0100 = 256.
    // Therefore the raw accelerometer value maps 1:1 to Q8.8.
    //
    // Board orientation mapping (DE10-Lite held horizontally, USB port away):
    //   Accelerometer X-axis → Display horizontal (gravity_x)
    //   Accelerometer Y-axis → Display vertical   (gravity_y)
    //
    // The sign and axis mapping may need adjustment depending on how the
    // DE10-Lite is oriented relative to the LED matrix.  Swap or negate
    // here as needed.

    always_ff @(posedge clk or negedge sys_reset_n) begin
        if (!sys_reset_n) begin
            gravity_x <= 16'sd0;
            gravity_y <= 16'sd0;
        end else if (accel_data_valid) begin
            gravity_x <= accel_x;
            gravity_y <= accel_y;
        end
    end

    // =========================================================================
    // Physics Engine — Shallow Water Height-Field Automaton
    // =========================================================================

    physics_engine #(
        .GRID_WIDTH        (GRID_WIDTH),
        .GRID_HEIGHT       (GRID_HEIGHT),
        .HEIGHT_BITS       (HEIGHT_BITS),
        .DIFFUSION_SHIFT   (DIFFUSION_SHIFT),
        .GRAVITY_SHIFT     (GRAVITY_SHIFT),
        .DISPLAY_THRESHOLD (DISPLAY_THRESHOLD),
        .INITIAL_HEIGHT    (INITIAL_HEIGHT)
    ) u_physics (
        .clk             (clk),
        .reset_n         (sys_reset_n),
        .enable          (1'b1),
        .update_tick     (physics_update_tick),
        .reset_fluid     (reset_fluid_pulse),
        .gravity_x       (gravity_x),
        .gravity_y       (gravity_y),
        .framebuffer     (frame_buffer),
        .update_done     (physics_update_done),
        .busy            (physics_busy)
    );

    // =========================================================================
    // MAX7219 LED Matrix Display Driver
    // =========================================================================
    //
    // Single 8x8 matrix. SPI half-bit divider: CLOCK_FREQ / (2 * SPI_FREQ).
    // Drives external MAX7219 via GPIO[2:0].

    localparam int SPI_LED_CLK_DIV = CLOCK_FREQ_HZ / (2 * SPI_LED_FREQ_HZ);

    max7219_display #(
        .NUM_MATRICES (MAX7219_COUNT),
        .SPI_CLK_DIV  (SPI_LED_CLK_DIV)
    ) u_max7219 (
        .clk           (clk),
        .reset         (~sys_reset_n),          // Active-high reset (inverted)
        .i_enable      (1'b1),
        .i_framebuffer (frame_buffer),
        .i_brightness  (DEFAULT_BRIGHTNESS[3:0]),

        // SPI outputs → GPIO header
        .o_cs          (GPIO[2]),               // GPIO[2] = CS/LOAD
        .o_sck         (GPIO[1]),               // GPIO[1] = SCLK
        .o_mosi        (GPIO[0]),               // GPIO[0] = DIN (MOSI)
        .o_busy        (display_busy)
    );

    // =========================================================================
    // Status LED Output
    // =========================================================================
    //
    // LEDR[0] — System initialized (reset complete)
    // LEDR[1] — Accelerometer ready (first read done)
    // LEDR[2] — Physics engine busy
    // LEDR[3] — Display driver active
    // LEDR[4] — Accelerometer error
    // LEDR[5] — Accelerometer data_valid pulse
    // LEDR[7:6] — Physics FSM state (2 bits)
    // LEDR[9:8] — Reserved (off)

    assign LEDR[0]   = sys_reset_n;
    assign LEDR[1]   = accel_ready;
    assign LEDR[2]   = physics_busy;
    assign LEDR[3]   = display_busy;
    assign LEDR[4]   = accel_error;
    assign LEDR[5]   = accel_data_valid;
    assign LEDR[7:6] = {physics_busy, physics_update_done};
    assign LEDR[9:8] = 2'b00;

    // =========================================================================
    // Simulation Banner (synthesis-ignored)
    // =========================================================================

    // synthesis translate_off
    initial begin
        $display("==========================================================");
        $display("  Shallow Water Fluid Simulation — DE10-Lite Target");
        $display("==========================================================");
        $display("  Clock Frequency:      %0d Hz", CLOCK_FREQ_HZ);
        $display("  Accelerometer Rate:   %0d Hz", ACCEL_SAMPLE_RATE_HZ);
        $display("  Physics Update Rate:  %0d Hz", PHYSICS_UPDATE_RATE_HZ);
        $display("  Grid Size:            %0dx%0d", GRID_WIDTH, GRID_HEIGHT);
        $display("  Height Bits:          %0d",     HEIGHT_BITS);
        $display("  Diffusion Shift:      %0d",     DIFFUSION_SHIFT);
        $display("  Gravity Shift:        %0d",     GRAVITY_SHIFT);
        $display("  Display Threshold:    %0d",     DISPLAY_THRESHOLD);
        $display("  Initial Height:       %0d",     INITIAL_HEIGHT);
        $display("  MAX7219 Count:        %0d",     MAX7219_COUNT);
        $display("  SPI LED Clock:        %0d Hz",  SPI_LED_FREQ_HZ);
        $display("==========================================================");
    end
    // synthesis translate_on

endmodule
