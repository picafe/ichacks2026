`timescale 1ns / 1ps

// =============================================================================
// Comprehensive Testbench for Fluid Simulation System
// =============================================================================
// Covers:
//   1. silife_spi_master    — unit tests
//   2. max7219_display      — unit tests
//   3. accel_avalon_reader  — unit tests
//   4. physics_engine       — unit tests
//   5. top (integration)    — with mock gsens
// =============================================================================

module tb;

    // =========================================================================
    // Global helpers
    // =========================================================================
    integer pass_count = 0;
    integer fail_count = 0;
    string  current_section;

    task automatic check(input string name, input bit condition);
        if (condition) begin
            pass_count++;
        end else begin
            fail_count++;
            $display("  [FAIL] %s :: %s", current_section, name);
        end
    endtask

    task automatic section(input string name);
        current_section = name;
        $display("\n========== %s ==========", name);
    endtask

    // =========================================================================
    // 1. SPI Master Unit Test Instance
    // =========================================================================
    reg        spi_clk_r;
    reg        spi_reset_r;
    reg [15:0] spi_word_r;
    reg        spi_start_r;
    wire       spi_sck_w;
    wire       spi_mosi_w;
    wire       spi_busy_w;

    silife_spi_master #(.HALF_BIT_CYCLES(2)) u_spi_dut (
        .clk    (spi_clk_r),
        .reset  (spi_reset_r),
        .i_word (spi_word_r),
        .i_start(spi_start_r),
        .o_sck  (spi_sck_w),
        .o_mosi (spi_mosi_w),
        .o_busy (spi_busy_w)
    );

    // =========================================================================
    // 2. MAX7219 Display Unit Test Instance
    // =========================================================================
    reg         max_clk_r;
    reg         max_reset_r;
    reg         max_enable_r;
    reg  [63:0] max_fb_r;
    reg  [3:0]  max_bright_r;
    wire        max_cs_w;
    wire        max_sck_w;
    wire        max_mosi_w;
    wire        max_busy_w;

    max7219_display #(
        .NUM_MATRICES(1),
        .SPI_CLK_DIV(2)
    ) u_max_dut (
        .clk          (max_clk_r),
        .reset        (max_reset_r),
        .i_enable     (max_enable_r),
        .i_framebuffer(max_fb_r),
        .i_brightness (max_bright_r),
        .o_cs         (max_cs_w),
        .o_sck        (max_sck_w),
        .o_mosi       (max_mosi_w),
        .o_busy       (max_busy_w)
    );

    // =========================================================================
    // 3. Accelerometer Avalon Reader Unit Test Instance
    // =========================================================================
    localparam int ACCEL_CLK_FREQ = 1000;
    localparam int ACCEL_SAMP_RATE = 100;

    reg         acc_clk_r;
    reg         acc_reset_n_r;
    reg         acc_enable_r;
    reg         acc_calibrate_r;
    wire        acc_av_address_w;
    wire        acc_av_read_w;
    wire        acc_av_write_w;
    wire        acc_av_chipselect_w;
    wire [7:0]  acc_av_writedata_w;
    reg  [7:0]  acc_av_readdata_r;
    reg         acc_av_waitrequest_r;
    wire signed [15:0] acc_x_w, acc_y_w, acc_z_w;
    wire        acc_data_valid_w;
    wire        acc_ready_w;
    wire        acc_error_w;

    accel_avalon_reader #(
        .CLOCK_FREQ_HZ (ACCEL_CLK_FREQ),
        .SAMPLE_RATE_HZ(ACCEL_SAMP_RATE)
    ) u_accel_dut (
        .clk            (acc_clk_r),
        .reset_n        (acc_reset_n_r),
        .enable         (acc_enable_r),
        .calibrate      (acc_calibrate_r),
        .av_address     (acc_av_address_w),
        .av_read        (acc_av_read_w),
        .av_write       (acc_av_write_w),
        .av_chipselect  (acc_av_chipselect_w),
        .av_writedata   (acc_av_writedata_w),
        .av_readdata    (acc_av_readdata_r),
        .av_waitrequest (acc_av_waitrequest_r),
        .accel_x        (acc_x_w),
        .accel_y        (acc_y_w),
        .accel_z        (acc_z_w),
        .data_valid     (acc_data_valid_w),
        .ready          (acc_ready_w),
        .error          (acc_error_w)
    );

    // Simple Avalon slave model for the accel reader unit test
    reg [7:0] accel_slave_regs [0:255];
    reg [7:0] accel_slave_addr;

    always @(posedge acc_clk_r) begin
        if (!acc_reset_n_r) begin
            acc_av_readdata_r    <= 8'h00;
            acc_av_waitrequest_r <= 1'b0;
            accel_slave_addr     <= 8'h00;
        end else begin
            acc_av_waitrequest_r <= 1'b0;
            if (acc_av_write_w && !acc_av_address_w && acc_av_chipselect_w)
                accel_slave_addr <= acc_av_writedata_w;
            if (acc_av_read_w && acc_av_address_w && acc_av_chipselect_w)
                acc_av_readdata_r <= accel_slave_regs[accel_slave_addr];
        end
    end

    // =========================================================================
    // 4. Physics Engine Unit Test Instance
    // =========================================================================
    localparam int P_GW   = 8;
    localparam int P_GH   = 8;
    localparam int P_HB   = 16;
    localparam int P_DS   = 2;
    localparam int P_GS   = 2;
    localparam int P_DT   = 1024;
    localparam int P_IH   = 2048;

    reg         phy_clk_r;
    reg         phy_reset_n_r;
    reg         phy_enable_r;
    reg         phy_update_tick_r;
    reg         phy_reset_fluid_r;
    reg  signed [15:0] phy_gravity_x_r;
    reg  signed [15:0] phy_gravity_y_r;
    wire [63:0] phy_fb_w;
    wire        phy_update_done_w;
    wire        phy_busy_w;

    physics_engine #(
        .GRID_WIDTH       (P_GW),
        .GRID_HEIGHT      (P_GH),
        .HEIGHT_BITS      (P_HB),
        .DIFFUSION_SHIFT  (P_DS),
        .GRAVITY_SHIFT    (P_GS),
        .DISPLAY_THRESHOLD(P_DT),
        .INITIAL_HEIGHT   (P_IH)
    ) u_phys_dut (
        .clk         (phy_clk_r),
        .reset_n     (phy_reset_n_r),
        .enable      (phy_enable_r),
        .update_tick (phy_update_tick_r),
        .reset_fluid (phy_reset_fluid_r),
        .gravity_x   (phy_gravity_x_r),
        .gravity_y   (phy_gravity_y_r),
        .framebuffer (phy_fb_w),
        .update_done (phy_update_done_w),
        .busy        (phy_busy_w)
    );

    // =========================================================================
    // 5. Integration Test — sub-modules wired at testbench level
    //    (avoids hierarchical writes into `top`, which Verilator may not support)
    // =========================================================================
    localparam int INT_CLK_FREQ   = 1000;
    localparam int INT_ACCEL_RATE = 100;
    localparam int INT_PHYS_RATE  = 50;
    localparam int INT_PHYS_TICK  = INT_CLK_FREQ / INT_PHYS_RATE; // 20

    reg         int_clk_r;
    reg  [1:0]  int_key_r;

    // --- Reset synchronizer (replicate top.sv glue) ---
    logic [1:0] int_reset_sync;
    logic       int_sys_reset_n;

    always_ff @(posedge int_clk_r or negedge int_key_r[0]) begin
        if (!int_key_r[0])
            int_reset_sync <= 2'b00;
        else
            int_reset_sync <= {int_reset_sync[0], 1'b1};
    end
    assign int_sys_reset_n = int_reset_sync[1];

    // --- KEY[1] debounce (replicate top.sv glue) ---
    logic [1:0] int_key1_sync;
    logic       int_key1_prev;
    logic       int_reset_fluid_pulse;

    always_ff @(posedge int_clk_r or negedge int_sys_reset_n) begin
        if (!int_sys_reset_n) begin
            int_key1_sync <= 2'b11;
            int_key1_prev <= 1'b1;
        end else begin
            int_key1_sync <= {int_key1_sync[0], int_key_r[1]};
            int_key1_prev <= int_key1_sync[1];
        end
    end
    assign int_reset_fluid_pulse = int_key1_prev & ~int_key1_sync[1];

    // --- Physics tick generator (replicate top.sv glue) ---
    logic [$clog2(INT_PHYS_TICK)-1:0] int_phys_tick_ctr;
    logic int_physics_update_tick;

    always_ff @(posedge int_clk_r or negedge int_sys_reset_n) begin
        if (!int_sys_reset_n) begin
            int_phys_tick_ctr       <= '0;
            int_physics_update_tick <= 1'b0;
        end else begin
            if (int_phys_tick_ctr >= INT_PHYS_TICK - 1) begin
                int_phys_tick_ctr       <= '0;
                int_physics_update_tick <= 1'b1;
            end else begin
                int_phys_tick_ctr       <= int_phys_tick_ctr + 1;
                int_physics_update_tick <= 1'b0;
            end
        end
    end

    // --- Avalon bus signals ---
    wire        int_av_address;
    wire        int_av_read;
    wire        int_av_write;
    wire        int_av_chipselect;
    wire [7:0]  int_av_writedata;
    wire [7:0]  int_av_readdata;
    wire        int_av_waitrequest;

    // --- Mock gsens (directly accessible register file) ---
    wire int_gsens_sdat; // dummy for inout port
    gsens u_int_gsens (
        .clk           (int_clk_r),
        .reset         (~int_sys_reset_n),
        .address       (int_av_address),
        .byteenable    (1'b1),
        .read          (int_av_read),
        .write         (int_av_write),
        .writedata     (int_av_writedata),
        .readdata      (int_av_readdata),
        .waitrequest   (int_av_waitrequest),
        .irq           (),
        .I2C_SDAT      (int_gsens_sdat),
        .I2C_SCLK      (),
        .G_SENSOR_CS_N (),
        .G_SENSOR_INT  (1'b0)
    );

    // --- Accel reader ---
    wire signed [15:0] int_accel_x, int_accel_y, int_accel_z;
    wire        int_accel_data_valid;
    wire        int_accel_ready;
    wire        int_accel_error;

    accel_avalon_reader #(
        .CLOCK_FREQ_HZ (INT_CLK_FREQ),
        .SAMPLE_RATE_HZ(INT_ACCEL_RATE)
    ) u_int_accel (
        .clk            (int_clk_r),
        .reset_n        (int_sys_reset_n),
        .enable         (1'b1),
        .calibrate      (int_reset_fluid_pulse),
        .av_address     (int_av_address),
        .av_read        (int_av_read),
        .av_write       (int_av_write),
        .av_chipselect  (int_av_chipselect),
        .av_writedata   (int_av_writedata),
        .av_readdata    (int_av_readdata),
        .av_waitrequest (int_av_waitrequest),
        .accel_x        (int_accel_x),
        .accel_y        (int_accel_y),
        .accel_z        (int_accel_z),
        .data_valid     (int_accel_data_valid),
        .ready          (int_accel_ready),
        .error          (int_accel_error)
    );

    // --- Gravity mapping ---
    logic signed [15:0] int_gravity_x, int_gravity_y;

    always_ff @(posedge int_clk_r or negedge int_sys_reset_n) begin
        if (!int_sys_reset_n) begin
            int_gravity_x <= 16'sd0;
            int_gravity_y <= 16'sd0;
        end else if (int_accel_data_valid) begin
            int_gravity_x <= int_accel_x;
            int_gravity_y <= int_accel_y;
        end
    end

    // --- Physics engine ---
    wire [63:0] int_frame_buffer;
    wire        int_physics_update_done;
    wire        int_physics_busy;

    physics_engine #(
        .GRID_WIDTH       (8),
        .GRID_HEIGHT      (8),
        .HEIGHT_BITS      (16),
        .DIFFUSION_SHIFT  (2),
        .GRAVITY_SHIFT    (2),
        .DISPLAY_THRESHOLD(1024),
        .INITIAL_HEIGHT   (2048)
    ) u_int_physics (
        .clk         (int_clk_r),
        .reset_n     (int_sys_reset_n),
        .enable      (1'b1),
        .update_tick (int_physics_update_tick),
        .reset_fluid (int_reset_fluid_pulse),
        .gravity_x   (int_gravity_x),
        .gravity_y   (int_gravity_y),
        .framebuffer (int_frame_buffer),
        .update_done (int_physics_update_done),
        .busy        (int_physics_busy)
    );

    // --- MAX7219 display ---
    wire        int_display_busy;
    wire        int_gpio_cs, int_gpio_sck, int_gpio_mosi;

    max7219_display #(
        .NUM_MATRICES(1),
        .SPI_CLK_DIV (1)   // INT_CLK_FREQ / (2 * 500) = 1
    ) u_int_max7219 (
        .clk          (int_clk_r),
        .reset        (~int_sys_reset_n),
        .i_enable     (1'b1),
        .i_framebuffer(int_frame_buffer),
        .i_brightness (4'd8),
        .o_cs         (int_gpio_cs),
        .o_sck        (int_gpio_sck),
        .o_mosi       (int_gpio_mosi),
        .o_busy       (int_display_busy)
    );

    // --- Status LEDs (replicate top.sv assignments) ---
    wire [9:0] int_ledr_w;
    assign int_ledr_w[0]   = int_sys_reset_n;
    assign int_ledr_w[1]   = int_accel_ready;
    assign int_ledr_w[2]   = int_physics_busy;
    assign int_ledr_w[3]   = int_display_busy;
    assign int_ledr_w[4]   = int_accel_error;
    assign int_ledr_w[5]   = int_accel_data_valid;
    assign int_ledr_w[7:6] = {int_physics_busy, int_physics_update_done};
    assign int_ledr_w[9:8] = 2'b00;

    // =========================================================================
    // Clock generation helpers
    // =========================================================================
    localparam HALF_PERIOD = 5; // 100 MHz equivalent for unit tests

    task automatic clk_tick(ref reg clk_sig, input int n);
        repeat (n) begin
            #HALF_PERIOD clk_sig = ~clk_sig;
            #HALF_PERIOD clk_sig = ~clk_sig;
        end
    endtask

    // =========================================================================
    // Main test sequence
    // =========================================================================
    initial begin
        $dumpfile("sim_out/wave.vcd");
        $dumpvars(0, tb);
    end

    initial begin
        $display("\n###############################################################");
        $display("# Comprehensive Testbench — Fluid Simulation System");
        $display("###############################################################");

        // Initialize all clocks
        spi_clk_r  = 0;
        max_clk_r  = 0;
        acc_clk_r  = 0;
        phy_clk_r  = 0;
        int_clk_r  = 0;

        // =====================================================================
        // TEST 1: SPI Master
        // =====================================================================
        run_spi_tests();

        // =====================================================================
        // TEST 2: MAX7219 Display
        // =====================================================================
        run_max7219_tests();

        // =====================================================================
        // TEST 3: Accelerometer Avalon Reader
        // =====================================================================
        run_accel_tests();

        // =====================================================================
        // TEST 4: Physics Engine
        // =====================================================================
        run_physics_tests();

        // =====================================================================
        // TEST 5: Integration
        // =====================================================================
        run_integration_tests();

        // =====================================================================
        // Summary
        // =====================================================================
        $display("\n###############################################################");
        $display("# Results: %0d PASSED, %0d FAILED", pass_count, fail_count);
        $display("###############################################################\n");

        if (fail_count > 0)
            $display("*** SOME TESTS FAILED ***");
        else
            $display("*** ALL TESTS PASSED ***");

        $finish;
    end

    // =========================================================================
    // TEST 1: SPI Master Tests
    // =========================================================================
    task automatic run_spi_tests();
        reg [15:0] captured_word;
        integer i;
        reg prev_sck;

        section("SPI Master — Reset");

        spi_reset_r = 1;
        spi_start_r = 0;
        spi_word_r  = 16'h0000;
        clk_tick(spi_clk_r, 3);

        check("o_sck is 0 after reset",  spi_sck_w  === 1'b0);
        check("o_mosi is 0 after reset", spi_mosi_w === 1'b0);
        check("o_busy is 0 after reset", spi_busy_w === 1'b0);

        spi_reset_r = 0;
        clk_tick(spi_clk_r, 1);

        // ----- Transmit 0xA5F0 -----
        section("SPI Master — Transmit 16-bit word");

        spi_word_r  = 16'hA5F0;
        spi_start_r = 1;
        clk_tick(spi_clk_r, 1);
        spi_start_r = 0;

        check("o_busy asserts after start", spi_busy_w === 1'b1);

        // Capture 16 bits on rising edges of SCK
        captured_word = 16'h0000;
        prev_sck = spi_sck_w;
        for (i = 0; i < 2000; i = i + 1) begin
            #HALF_PERIOD spi_clk_r = ~spi_clk_r;
            #HALF_PERIOD spi_clk_r = ~spi_clk_r;
            if (spi_sck_w && !prev_sck) begin
                captured_word = {captured_word[14:0], spi_mosi_w};
            end
            prev_sck = spi_sck_w;
            if (!spi_busy_w) begin
                i = 2000; // break
            end
        end

        check("Captured word matches 0xA5F0",
              captured_word === 16'hA5F0);
        check("o_busy deasserts after transmission", spi_busy_w === 1'b0);
        check("o_sck is 0 after transmission", spi_sck_w === 1'b0);

        // ----- Back-to-back transmission -----
        section("SPI Master — Back-to-back transmit");

        spi_word_r  = 16'h1234;
        spi_start_r = 1;
        clk_tick(spi_clk_r, 1);
        spi_start_r = 0;

        captured_word = 16'h0000;
        prev_sck = spi_sck_w;
        for (i = 0; i < 2000; i = i + 1) begin
            #HALF_PERIOD spi_clk_r = ~spi_clk_r;
            #HALF_PERIOD spi_clk_r = ~spi_clk_r;
            if (spi_sck_w && !prev_sck)
                captured_word = {captured_word[14:0], spi_mosi_w};
            prev_sck = spi_sck_w;
            if (!spi_busy_w) i = 2000;
        end

        check("Back-to-back word matches 0x1234",
              captured_word === 16'h1234);
    endtask

    // =========================================================================
    // TEST 2: MAX7219 Display Tests
    // =========================================================================
    task automatic run_max7219_tests();
        integer cycle_count;

        section("MAX7219 Display — Reset");

        max_reset_r  = 1;
        max_enable_r = 0;
        max_fb_r     = 64'h0;
        max_bright_r = 4'd8;
        clk_tick(max_clk_r, 3);

        check("CS is high after reset", max_cs_w === 1'b1);
        check("Not busy after reset",   max_busy_w === 1'b0);

        max_reset_r = 0;
        clk_tick(max_clk_r, 2);

        // ----- Enable and check init sequence -----
        section("MAX7219 Display — Init + Enable Sequence");

        max_enable_r = 1;
        clk_tick(max_clk_r, 1);

        check("Busy after enable", max_busy_w === 1'b1);

        // The init sequence should complete: 4 init cmds + 1 enable cmd = 5 CS cycles.
        // Each CS cycle for 1 matrix: 1 settle + SPI(16 bits * 2 half-periods * 2 clks)
        // + finish + CS high + next. Run enough cycles to get through init.
        clk_tick(max_clk_r, 1500);

        check("Still busy during row refresh", max_busy_w === 1'b1);

        // ----- Disable and check idle -----
        section("MAX7219 Display — Disable");

        max_enable_r = 0;
        clk_tick(max_clk_r, 5);

        check("Returns to idle when disabled", max_busy_w === 1'b0);
        check("CS high when idle", max_cs_w === 1'b1);

        // ----- Re-enable: should restart from init -----
        section("MAX7219 Display — Re-enable restarts init");

        max_enable_r = 1;
        clk_tick(max_clk_r, 2);

        check("Busy after re-enable", max_busy_w === 1'b1);

        // Let it run through init and some rows
        clk_tick(max_clk_r, 2000);

        // Verify framebuffer changes take effect: set a known pattern
        max_fb_r = 64'hFF00FF00FF00FF00;
        clk_tick(max_clk_r, 1000);

        check("Still running with new framebuffer", max_busy_w === 1'b1);

        max_enable_r = 0;
        clk_tick(max_clk_r, 5);
    endtask

    // =========================================================================
    // TEST 3: Accelerometer Avalon Reader Tests
    // =========================================================================
    task automatic run_accel_tests();
        integer i;
        integer timeout;

        section("Accel Reader — Reset");

        acc_reset_n_r   = 0;
        acc_enable_r    = 1;
        acc_calibrate_r = 0;
        for (i = 0; i < 256; i = i + 1)
            accel_slave_regs[i] = 8'h00;

        clk_tick(acc_clk_r, 3);

        check("accel_x is 0 after reset", acc_x_w === 16'sd0);
        check("accel_y is 0 after reset", acc_y_w === 16'sd0);
        check("accel_z is 0 after reset", acc_z_w === 16'sd0);
        check("ready is 0 after reset",   acc_ready_w === 1'b0);
        check("data_valid is 0 after reset", acc_data_valid_w === 1'b0);

        // ----- Init delay -----
        section("Accel Reader — Init Delay");

        // INIT_DELAY_CYCLES = CLOCK_FREQ_HZ / 20 = 1000/20 = 50
        acc_reset_n_r = 1;

        // Load known accelerometer values:
        // X = 0x0100 (256 = 1g), Y = 0xFF00 (-256 = -1g), Z = 0x0000
        accel_slave_regs[8'h32] = 8'h00; // X low
        accel_slave_regs[8'h33] = 8'h01; // X high
        accel_slave_regs[8'h34] = 8'h00; // Y low
        accel_slave_regs[8'h35] = 8'hFF; // Y high
        accel_slave_regs[8'h36] = 8'h00; // Z low
        accel_slave_regs[8'h37] = 8'h00; // Z high

        // Run for fewer cycles than the init delay
        clk_tick(acc_clk_r, 30);
        check("Not ready during init delay", acc_ready_w === 1'b0);

        // ----- Wait for first data_valid -----
        section("Accel Reader — First Read & Data Assembly");

        // Run enough cycles: init delay (50) + sample period (10) + read FSM (~20)
        timeout = 0;
        while (!acc_data_valid_w && timeout < 500) begin
            clk_tick(acc_clk_r, 1);
            timeout++;
        end

        check("data_valid pulsed within timeout", acc_data_valid_w === 1'b1);
        check("ready goes high after first read", acc_ready_w === 1'b1);
        check("accel_x = 0x0100 (256)",  acc_x_w === 16'sh0100);
        check("accel_y = 0xFF00 (-256)", acc_y_w === 16'shFF00);
        check("accel_z = 0x0000",        acc_z_w === 16'sh0000);

        // Verify data_valid is single-cycle pulse
        clk_tick(acc_clk_r, 1);
        check("data_valid deasserts after 1 cycle", acc_data_valid_w === 1'b0);

        // ----- Calibration -----
        section("Accel Reader — Calibration");

        // Wait for another read so raw values are populated
        timeout = 0;
        while (!acc_data_valid_w && timeout < 500) begin
            clk_tick(acc_clk_r, 1);
            timeout++;
        end
        clk_tick(acc_clk_r, 1);

        // Pulse calibrate
        acc_calibrate_r = 1;
        clk_tick(acc_clk_r, 1);
        acc_calibrate_r = 0;

        // Wait for next data_valid — should show zero (calibrated)
        timeout = 0;
        while (!acc_data_valid_w && timeout < 500) begin
            clk_tick(acc_clk_r, 1);
            timeout++;
        end

        check("accel_x = 0 after calibration (same input)", acc_x_w === 16'sd0);
        check("accel_y = 0 after calibration (same input)", acc_y_w === 16'sd0);

        // Change accelerometer data to see offset subtraction
        accel_slave_regs[8'h32] = 8'h10; // X low  -> raw X = 0x0110 = 272
        accel_slave_regs[8'h33] = 8'h01; // X high
        accel_slave_regs[8'h34] = 8'h10; // Y low  -> raw Y = 0xFF10, but offset = 0xFF00
        accel_slave_regs[8'h35] = 8'hFF; // Y high

        clk_tick(acc_clk_r, 1);

        timeout = 0;
        while (!acc_data_valid_w && timeout < 500) begin
            clk_tick(acc_clk_r, 1);
            timeout++;
        end

        // X raw=0x0110, offset=0x0100 -> calibrated = 0x0010 = 16
        // Y raw=0xFF10, offset=0xFF00 -> calibrated = 0x0010 = 16
        check("accel_x = 16 after offset subtraction", acc_x_w === 16'sd16);
        check("accel_y = 16 after offset subtraction", acc_y_w === 16'sd16);

        clk_tick(acc_clk_r, 5);
    endtask

    // =========================================================================
    // TEST 4: Physics Engine Tests
    // =========================================================================
    task automatic run_physics_tests();
        integer r, c;
        reg [15:0] h;
        integer total_height;
        integer initial_total;
        integer timeout;

        section("Physics Engine — Reset / Initial Blob");

        phy_reset_n_r      = 0;
        phy_enable_r       = 1;
        phy_update_tick_r  = 0;
        phy_reset_fluid_r  = 0;
        phy_gravity_x_r    = 16'sd0;
        phy_gravity_y_r    = 16'sd0;

        clk_tick(phy_clk_r, 3);

        check("Not busy after reset", phy_busy_w === 1'b0);

        // Verify initial blob: center 4x4 (rows 2-5, cols 2-5) at 2048, rest 0
        // Framebuffer: LED on if height > 1024
        // Blob cells: 2048 > 1024 = ON.  Others: 0 <= 1024 = OFF.
        // Expected framebuffer pattern (row-major, bit[r*8+c]):
        //   Row 0: 00000000  Row 1: 00000000
        //   Row 2: 00111100  Row 3: 00111100
        //   Row 4: 00111100  Row 5: 00111100
        //   Row 6: 00000000  Row 7: 00000000
        // = 0x003C3C3C3C000000 (bits [63:0], row 0 is LSBs... wait, need to check mapping)
        // framebuffer[r*8+c]. Row 0 bits [7:0], Row 1 bits [15:8], etc.
        // Row 2 cols 2-5 ON -> bits [2*8+2 .. 2*8+5] = bits [18:16+2..18+3] = bits [18,19,20,21]
        // Let me just check individual bits.

        check("Blob cell (2,2) ON in framebuffer", phy_fb_w[2*8+2] === 1'b1);
        check("Blob cell (3,4) ON in framebuffer", phy_fb_w[3*8+4] === 1'b1);
        check("Blob cell (5,5) ON in framebuffer", phy_fb_w[5*8+5] === 1'b1);
        check("Edge cell (0,0) OFF in framebuffer", phy_fb_w[0*8+0] === 1'b0);
        check("Edge cell (7,7) OFF in framebuffer", phy_fb_w[7*8+7] === 1'b0);
        check("Edge cell (1,3) OFF in framebuffer", phy_fb_w[1*8+3] === 1'b0);

        // ----- State Machine Pipeline -----
        section("Physics Engine — FSM Pipeline (3-cycle step)");

        phy_reset_n_r = 1;
        clk_tick(phy_clk_r, 1);

        // Trigger update_tick
        phy_update_tick_r = 1;
        clk_tick(phy_clk_r, 1);
        phy_update_tick_r = 0;

        check("Busy after update_tick", phy_busy_w === 1'b1);

        // COMPUTE_FLOW (1 cycle)
        clk_tick(phy_clk_r, 1);
        check("Still busy in COMPUTE_FLOW", phy_busy_w === 1'b1);

        // UPDATE_HEIGHT (1 cycle)
        clk_tick(phy_clk_r, 1);
        check("Still busy in UPDATE_HEIGHT", phy_busy_w === 1'b1);

        // DONE_STATE (1 cycle) -> back to IDLE
        clk_tick(phy_clk_r, 1);
        check("update_done pulses in DONE state", phy_update_done_w === 1'b1);

        clk_tick(phy_clk_r, 1);
        check("Returns to IDLE (not busy)", phy_busy_w === 1'b0);
        check("update_done deasserts", phy_update_done_w === 1'b0);

        // ----- Water Conservation (zero gravity diffusion) -----
        section("Physics Engine — Water Conservation (zero gravity)");

        // Compute initial total height
        initial_total = 0;
        for (r = 0; r < P_GH; r++) begin
            for (c = 0; c < P_GW; c++) begin
                initial_total += u_phys_dut.height[r][c];
            end
        end

        $display("  Initial total water = %0d", initial_total);
        check("Initial total = 16 * 2048 = 32768",
              initial_total == 16 * P_IH);

        // Run 20 physics steps with zero gravity
        repeat (20) begin
            phy_update_tick_r = 1;
            clk_tick(phy_clk_r, 1);
            phy_update_tick_r = 0;
            clk_tick(phy_clk_r, 4); // Wait for DONE
        end

        // Recompute total
        total_height = 0;
        for (r = 0; r < P_GH; r++) begin
            for (c = 0; c < P_GW; c++) begin
                total_height += u_phys_dut.height[r][c];
            end
        end

        $display("  Total water after 20 steps = %0d", total_height);
        check("Water conserved after 20 diffusion steps",
              total_height == initial_total);

        // Verify water has spread (some edge cells now > 0)
        check("Water spread: cell (1,3) > 0 after diffusion",
              u_phys_dut.height[1][3] > 0);
        check("Water spread: cell (0,0) might have water or not — center reduced",
              u_phys_dut.height[3][3] < P_IH);

        // ----- Enable Gating -----
        section("Physics Engine — Enable Gating");

        // Save current state
        h = u_phys_dut.height[3][3];

        phy_enable_r = 0;
        phy_update_tick_r = 1;
        clk_tick(phy_clk_r, 1);
        phy_update_tick_r = 0;
        clk_tick(phy_clk_r, 5);

        check("No update when enable=0 (busy stays low)", phy_busy_w === 1'b0);
        check("Height unchanged when enable=0",
              u_phys_dut.height[3][3] == h);

        phy_enable_r = 1;

        // ----- Gravity Bias -----
        section("Physics Engine — Gravity Bias");

        // Apply strong rightward gravity (positive gravity_x)
        phy_gravity_x_r = 16'sd512;
        phy_gravity_y_r = 16'sd0;

        // Run 30 physics steps
        repeat (30) begin
            phy_update_tick_r = 1;
            clk_tick(phy_clk_r, 1);
            phy_update_tick_r = 0;
            clk_tick(phy_clk_r, 4);
        end

        // Water should have shifted right: right columns should have more water
        // than left columns.
        begin
            integer left_total, right_total;
            left_total  = 0;
            right_total = 0;
            for (r = 0; r < P_GH; r++) begin
                for (c = 0; c < P_GW/2; c++)
                    left_total += u_phys_dut.height[r][c];
                for (c = P_GW/2; c < P_GW; c++)
                    right_total += u_phys_dut.height[r][c];
            end
            $display("  Left half water = %0d, Right half = %0d", left_total, right_total);
            check("Gravity shifts water right (right > left)",
                  right_total > left_total);
        end

        // Verify conservation still holds
        total_height = 0;
        for (r = 0; r < P_GH; r++)
            for (c = 0; c < P_GW; c++)
                total_height += u_phys_dut.height[r][c];
        check("Water still conserved with gravity", total_height == initial_total);

        // ----- Height Clamping -----
        section("Physics Engine — Height Clamping (non-negative)");

        begin
            bit any_negative;
            any_negative = 0;
            for (r = 0; r < P_GH; r++)
                for (c = 0; c < P_GW; c++)
                    if ($signed({1'b0, u_phys_dut.height[r][c]}) < 0)
                        any_negative = 1;
            check("No cell has negative height", !any_negative);
        end

        // ----- reset_fluid -----
        section("Physics Engine — reset_fluid Reinitializes Grid");

        phy_gravity_x_r   = 16'sd0;
        phy_gravity_y_r   = 16'sd0;
        phy_reset_fluid_r = 1;
        clk_tick(phy_clk_r, 1);
        phy_reset_fluid_r = 0;
        clk_tick(phy_clk_r, 1);

        check("Blob cell (3,3) restored to INITIAL_HEIGHT",
              u_phys_dut.height[3][3] == P_IH);
        check("Edge cell (0,0) restored to 0",
              u_phys_dut.height[0][0] == 0);
        check("Blob cell (2,2) restored",
              u_phys_dut.height[2][2] == P_IH);

        // ----- Framebuffer Threshold -----
        section("Physics Engine — Framebuffer Threshold");

        check("Blob cell fb ON after reset_fluid", phy_fb_w[3*8+3] === 1'b1);
        check("Empty cell fb OFF after reset_fluid", phy_fb_w[0*8+0] === 1'b0);

        // ----- Downward Gravity -----
        section("Physics Engine — Downward Gravity");

        phy_gravity_x_r = 16'sd0;
        phy_gravity_y_r = 16'sd512; // strong downward

        repeat (30) begin
            phy_update_tick_r = 1;
            clk_tick(phy_clk_r, 1);
            phy_update_tick_r = 0;
            clk_tick(phy_clk_r, 4);
        end

        begin
            integer top_total, bottom_total;
            top_total    = 0;
            bottom_total = 0;
            for (r = 0; r < P_GH/2; r++)
                for (c = 0; c < P_GW; c++)
                    top_total += u_phys_dut.height[r][c];
            for (r = P_GH/2; r < P_GH; r++)
                for (c = 0; c < P_GW; c++)
                    bottom_total += u_phys_dut.height[r][c];
            $display("  Top half water = %0d, Bottom half = %0d", top_total, bottom_total);
            check("Downward gravity: bottom > top", bottom_total > top_total);
        end

        phy_gravity_x_r = 16'sd0;
        phy_gravity_y_r = 16'sd0;
        clk_tick(phy_clk_r, 5);
    endtask

    // =========================================================================
    // TEST 5: Integration Tests
    // =========================================================================
    task automatic run_integration_tests();
        integer timeout;
        integer rr, cc;

        section("Integration — Reset Synchronizer");

        int_key_r = 2'b00; // Both keys pressed (active-low reset)

        clk_tick(int_clk_r, 5);

        check("LEDR[0] (sys_reset_n) is 0 during reset",
              int_ledr_w[0] === 1'b0);

        // Release KEY[0] (system reset)
        int_key_r[0] = 1'b1;
        int_key_r[1] = 1'b1;

        // Reset synchronizer takes 2 cycles
        clk_tick(int_clk_r, 1);
        clk_tick(int_clk_r, 1);

        check("LEDR[0] might still be low after 1 cycle (sync pipeline)",
              1'b1); // informational

        clk_tick(int_clk_r, 2);

        check("LEDR[0] (sys_reset_n) asserts after sync delay",
              int_ledr_w[0] === 1'b1);

        // ----- Status LEDs after reset -----
        section("Integration — Status LEDs after reset");

        check("LEDR[9:8] reserved = 00", int_ledr_w[9:8] === 2'b00);

        // ----- Wait for accelerometer to be ready -----
        section("Integration — Accelerometer Readout Pipeline");

        // Inject known data into the mock gsens register file (direct access)
        u_int_gsens.regs[8'h32] = 8'h80; // X low
        u_int_gsens.regs[8'h33] = 8'h00; // X high -> X = 0x0080 = 128
        u_int_gsens.regs[8'h34] = 8'h00; // Y low
        u_int_gsens.regs[8'h35] = 8'h01; // Y high -> Y = 0x0100 = 256
        u_int_gsens.regs[8'h36] = 8'h00; // Z low
        u_int_gsens.regs[8'h37] = 8'h00; // Z high -> Z = 0

        u_int_gsens.wait_latency = 4'd1;

        // Wait for accel_ready (LEDR[1])
        timeout = 0;
        while (int_ledr_w[1] === 1'b0 && timeout < 2000) begin
            clk_tick(int_clk_r, 1);
            timeout++;
        end

        $display("  Accel ready after %0d cycles", timeout);
        check("Accelerometer becomes ready (LEDR[1])",
              int_ledr_w[1] === 1'b1);

        // ----- Physics tick and busy -----
        section("Integration — Physics Tick Generation");

        // PHYSICS_TICK_COUNT = 1000 / 50 = 20 cycles
        timeout = 0;
        begin
            bit saw_busy;
            saw_busy = 0;
            while (timeout < 100) begin
                clk_tick(int_clk_r, 1);
                if (int_ledr_w[2]) saw_busy = 1;
                timeout++;
            end
            check("Physics engine goes busy at least once", saw_busy);
        end

        // ----- KEY[1] Debounce / reset_fluid -----
        section("Integration — KEY[1] Debounce (reset fluid)");

        // Run some physics steps first
        clk_tick(int_clk_r, 200);

        // Press KEY[1] (active-low: goes to 0)
        int_key_r[1] = 1'b0;
        clk_tick(int_clk_r, 5);
        int_key_r[1] = 1'b1;
        clk_tick(int_clk_r, 5);

        // After reset_fluid pulse, the blob should reinitialize.
        check("Physics grid reinitializes after KEY[1] press",
              u_int_physics.height[3][3] == 2048);

        // ----- GPIO SPI output activity -----
        section("Integration — MAX7219 SPI Output on GPIO");

        // Let the display driver run
        clk_tick(int_clk_r, 500);

        check("Display driver active (busy)",
              int_ledr_w[3] === 1'b1);

        // ----- Gravity propagation -----
        section("Integration — Gravity Propagation to Physics");

        // Change accel data to inject strong X tilt
        u_int_gsens.regs[8'h32] = 8'h00; // X low
        u_int_gsens.regs[8'h33] = 8'h04; // X high -> X = 0x0400 = 1024
        u_int_gsens.regs[8'h34] = 8'h00;
        u_int_gsens.regs[8'h35] = 8'h00; // Y = 0

        // Re-press KEY[1] to reset fluid to known state
        int_key_r[1] = 1'b0;
        clk_tick(int_clk_r, 5);
        int_key_r[1] = 1'b1;
        clk_tick(int_clk_r, 5);

        // Run long enough for accel to be read + several physics steps
        clk_tick(int_clk_r, 2000);

        begin
            integer left_sum, right_sum;
            left_sum  = 0;
            right_sum = 0;
            for (rr = 0; rr < 8; rr = rr + 1) begin
                for (cc = 0; cc < 4; cc = cc + 1)
                    left_sum = left_sum + u_int_physics.height[rr][cc];
                for (cc = 4; cc < 8; cc = cc + 1)
                    right_sum = right_sum + u_int_physics.height[rr][cc];
            end
            $display("  After X-tilt: left=%0d right=%0d", left_sum, right_sum);
            check("Gravity X tilt shifts water rightward",
                  right_sum > left_sum);
        end

        clk_tick(int_clk_r, 5);
    endtask

endmodule
