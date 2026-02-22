`timescale 1ns / 1ps

// Mock replacement for the Quartus-generated "gsens" Avalon accelerometer IP.
// Implements a minimal Avalon MM slave with a 256-byte register file.
// Testbench code can write directly into `regs[]` to inject accelerometer data.
module gsens (
    input  wire        clk,
    input  wire        reset,

    // Avalon MM slave
    input  wire        address,
    input  wire        byteenable,
    input  wire        read,
    input  wire        write,
    input  wire  [7:0] writedata,
    output reg   [7:0] readdata,
    output reg         waitrequest,

    output wire        irq,

    // SPI stubs (directly drive idle values)
    inout  wire        I2C_SDAT,
    output wire        I2C_SCLK,
    output wire        G_SENSOR_CS_N,
    input  wire        G_SENSOR_INT
);

    assign irq          = 1'b0;
    assign I2C_SCLK     = 1'b0;
    assign G_SENSOR_CS_N = 1'b1;

    // Programmable register file -- testbench writes here directly
    reg [7:0] regs [0:255];

    // Latched target address written by the reader FSM
    reg [7:0] target_addr;

    // Configurable waitrequest latency (0 = immediate)
    reg [3:0] wait_latency;
    reg [3:0] wait_ctr;

    // Internal pending-transaction tracking
    reg pending;

    integer i;

    always @(posedge clk) begin
        if (reset) begin
            readdata     <= 8'h00;
            waitrequest  <= 1'b0;
            target_addr  <= 8'h00;
            wait_ctr     <= 4'd0;
            pending      <= 1'b0;
            wait_latency <= 4'd1;
            for (i = 0; i < 256; i = i + 1)
                regs[i] <= 8'h00;
        end else begin
            if (write && !address) begin
                // Offset 0 write: store target ADXL345 register address
                if (!pending) begin
                    target_addr <= writedata;
                    if (wait_latency == 0) begin
                        waitrequest <= 1'b0;
                    end else begin
                        waitrequest <= 1'b1;
                        wait_ctr    <= wait_latency;
                        pending     <= 1'b1;
                    end
                end else begin
                    wait_ctr <= wait_ctr - 4'd1;
                    if (wait_ctr <= 4'd1) begin
                        waitrequest <= 1'b0;
                        pending     <= 1'b0;
                    end
                end
            end else if (read && address) begin
                // Offset 1 read: return byte from register file
                if (!pending) begin
                    readdata <= regs[target_addr];
                    if (wait_latency == 0) begin
                        waitrequest <= 1'b0;
                    end else begin
                        waitrequest <= 1'b1;
                        wait_ctr    <= wait_latency;
                        pending     <= 1'b1;
                    end
                end else begin
                    wait_ctr <= wait_ctr - 4'd1;
                    if (wait_ctr <= 4'd1) begin
                        readdata    <= regs[target_addr];
                        waitrequest <= 1'b0;
                        pending     <= 1'b0;
                    end
                end
            end else begin
                waitrequest <= 1'b0;
                pending     <= 1'b0;
            end
        end
    end

endmodule
