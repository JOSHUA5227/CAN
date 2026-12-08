`timescale 1ns/1ps

module can_controller_top_basic_tb;

    parameter CAN_CLK_FREQ = 100_000_000;
    parameter CAN_BIT_RATE = 1_000_000;
    parameter FIFO_DEPTH   = 8;

    localparam ADDR_VERSION      = 12'h000;
    localparam ADDR_CONTROL      = 12'h004;
    localparam ADDR_STATUS       = 12'h008;
    localparam ADDR_BRP          = 12'h010;
    localparam ADDR_SEGMENTS     = 12'h014;
    localparam ADDR_SJW_CONTROL  = 12'h018;
    localparam ADDR_TX_ID        = 12'h01C;
    localparam ADDR_TX_CTRL      = 12'h020;
    localparam ADDR_TX_DATA_LO   = 12'h024;
    localparam ADDR_TX_DATA_HI   = 12'h028;
    localparam ADDR_TX_COMMAND   = 12'h02C;
    localparam ADDR_TX_STATUS    = 12'h030;
    localparam ADDR_RX_STATUS    = 12'h034;
    localparam ADDR_RX_ID        = 12'h038;
    localparam ADDR_RX_CTRL      = 12'h03C;
    localparam ADDR_RX_DATA_LO   = 12'h040;
    localparam ADDR_RX_DATA_HI   = 12'h044;
    localparam ADDR_RX_COMMAND   = 12'h048;
    localparam ADDR_TEC          = 12'h064;
    localparam ADDR_REC          = 12'h068;

    localparam [10:0] STD_ID_A = 11'h123;
    localparam [10:0] STD_ID_B = 11'h321;
    localparam [28:0] EXT_ID   = 29'h048C1234;

    localparam [63:0] STD_DATA_A = 64'hA1B2C3D455667788;
    localparam [63:0] STD_DATA_B = 64'h1122334455667788;
    localparam [63:0] EXT_DATA   = 64'h89ABCDEF01234567;

    reg pclk;
    reg can_clk;

    always #7 pclk = ~pclk;
    always #5 can_clk = ~can_clk;

    reg p_rst_n_a;
    reg can_rst_n_a;
    reg p_rst_n_b;
    reg can_rst_n_b;

    reg [11:0] PADDR_A;
    reg        PSEL_A;
    reg        PENABLE_A;
    reg        PWRITE_A;
    reg [31:0] PWDATA_A;
    reg [3:0]  PSTRB_A;

    reg [11:0] PADDR_B;
    reg        PSEL_B;
    reg        PENABLE_B;
    reg        PWRITE_B;
    reg [31:0] PWDATA_B;
    reg [3:0]  PSTRB_B;

    wire [31:0] PRDATA_A;
    wire        PREADY_A;
    wire        PSLVERR_A;

    wire [31:0] PRDATA_B;
    wire        PREADY_B;
    wire        PSLVERR_B;

    wire can_tx_a;
    wire can_tx_b;
    wand can_bus;

    assign can_bus = can_tx_a;
    assign can_bus = can_tx_b;

    wire can_rx_a = can_bus;
    wire can_rx_b = can_bus;

    can_controller_top #(
        .CAN_CLK_FREQ(CAN_CLK_FREQ),
        .CAN_BIT_RATE(CAN_BIT_RATE),
        .FIFO_DEPTH(FIFO_DEPTH)
    ) dut_a (
        .pclk(pclk),
        .p_rst_n(p_rst_n_a),
        .can_clk(can_clk),
        .can_rst_n(can_rst_n_a),
        .PADDR(PADDR_A),
        .PSEL(PSEL_A),
        .PENABLE(PENABLE_A),
        .PWRITE(PWRITE_A),
        .PWDATA(PWDATA_A),
        .PSTRB(PSTRB_A),
        .PRDATA(PRDATA_A),
        .PREADY(PREADY_A),
        .PSLVERR(PSLVERR_A),
        .can_rx(can_rx_a),
        .can_tx(can_tx_a)
    );

    can_controller_top #(
        .CAN_CLK_FREQ(CAN_CLK_FREQ),
        .CAN_BIT_RATE(CAN_BIT_RATE),
        .FIFO_DEPTH(FIFO_DEPTH)
    ) dut_b (
        .pclk(pclk),
        .p_rst_n(p_rst_n_b),
        .can_clk(can_clk),
        .can_rst_n(can_rst_n_b),
        .PADDR(PADDR_B),
        .PSEL(PSEL_B),
        .PENABLE(PENABLE_B),
        .PWRITE(PWRITE_B),
        .PWDATA(PWDATA_B),
        .PSTRB(PSTRB_B),
        .PRDATA(PRDATA_B),
        .PREADY(PREADY_B),
        .PSLVERR(PSLVERR_B),
        .can_rx(can_rx_b),
        .can_tx(can_tx_b)
    );

    integer tests;
    integer passed;
    integer failed;
    integer timeout;

    reg [31:0] rdata;
    reg rerr;

    task apb_write_a;
        input [11:0] addr;
        input [31:0] data;
        input [3:0] strb;
        begin
            @(negedge pclk);
            PADDR_A   = addr;
            PWDATA_A  = data;
            PSTRB_A   = strb;
            PWRITE_A  = 1'b1;
            PSEL_A    = 1'b1;
            PENABLE_A = 1'b0;

            @(negedge pclk);
            PENABLE_A = 1'b1;
            #1;

            timeout = 0;
            while (!PREADY_A && timeout < 100) begin
                @(negedge pclk);
                #1;
                timeout = timeout + 1;
            end

            if (timeout >= 100) begin
                tests = tests + 1;
                failed = failed + 1;
                $display("[FAIL] APB A write timeout at %h", addr);
            end

            @(negedge pclk);
            PADDR_A   = 12'd0;
            PWDATA_A  = 32'd0;
            PSTRB_A   = 4'd0;
            PWRITE_A  = 1'b0;
            PSEL_A    = 1'b0;
            PENABLE_A = 1'b0;
        end
    endtask

    task apb_read_a;
        input [11:0] addr;
        output [31:0] data;
        output err;
        begin
            @(negedge pclk);
            PADDR_A   = addr;
            PWDATA_A  = 32'd0;
            PSTRB_A   = 4'd0;
            PWRITE_A  = 1'b0;
            PSEL_A    = 1'b1;
            PENABLE_A = 1'b0;

            @(negedge pclk);
            PENABLE_A = 1'b1;
            #1;

            timeout = 0;
            while (!PREADY_A && timeout < 100) begin
                @(negedge pclk);
                #1;
                timeout = timeout + 1;
            end

            if (timeout >= 100) begin
                tests = tests + 1;
                failed = failed + 1;
                $display("[FAIL] APB A read timeout at %h", addr);
            end

            #1;
            data = PRDATA_A;
            err  = PSLVERR_A;

            @(negedge pclk);
            PADDR_A   = 12'd0;
            PSEL_A    = 1'b0;
            PENABLE_A = 1'b0;
        end
    endtask

    task apb_write_b;
        input [11:0] addr;
        input [31:0] data;
        input [3:0] strb;
        begin
            @(negedge pclk);
            PADDR_B   = addr;
            PWDATA_B  = data;
            PSTRB_B   = strb;
            PWRITE_B  = 1'b1;
            PSEL_B    = 1'b1;
            PENABLE_B = 1'b0;

            @(negedge pclk);
            PENABLE_B = 1'b1;
            #1;

            timeout = 0;
            while (!PREADY_B && timeout < 100) begin
                @(negedge pclk);
                #1;
                timeout = timeout + 1;
            end

            if (timeout >= 100) begin
                tests = tests + 1;
                failed = failed + 1;
                $display("[FAIL] APB B write timeout at %h", addr);
            end

            @(negedge pclk);
            PADDR_B   = 12'd0;
            PWDATA_B  = 32'd0;
            PSTRB_B   = 4'd0;
            PWRITE_B  = 1'b0;
            PSEL_B    = 1'b0;
            PENABLE_B = 1'b0;
        end
    endtask

    task apb_read_b;
        input [11:0] addr;
        output [31:0] data;
        output err;
        begin
            @(negedge pclk);
            PADDR_B   = addr;
            PWDATA_B  = 32'd0;
            PSTRB_B   = 4'd0;
            PWRITE_B  = 1'b0;
            PSEL_B    = 1'b1;
            PENABLE_B = 1'b0;

            @(negedge pclk);
            PENABLE_B = 1'b1;
            #1;

            timeout = 0;
            while (!PREADY_B && timeout < 100) begin
                @(negedge pclk);
                #1;
                timeout = timeout + 1;
            end

            if (timeout >= 100) begin
                tests = tests + 1;
                failed = failed + 1;
                $display("[FAIL] APB B read timeout at %h", addr);
            end

            #1;
            data = PRDATA_B;
            err  = PSLVERR_B;

            @(negedge pclk);
            PADDR_B   = 12'd0;
            PSEL_B    = 1'b0;
            PENABLE_B = 1'b0;
        end
    endtask

    task check32;
        input [31:0] actual;
        input [31:0] expected;
        input [255:0] name;
        begin
            tests = tests + 1;
            if (actual === expected) begin
                passed = passed + 1;
                $display("[PASS] %0s | actual=%h expected=%h", name, actual, expected);
            end
            else begin
                failed = failed + 1;
                $display("[FAIL] %0s | actual=%h expected=%h", name, actual, expected);
            end
        end
    endtask

    task checkbit;
        input actual;
        input expected;
        input [255:0] name;
        begin
            tests = tests + 1;
            if (actual === expected) begin
                passed = passed + 1;
                $display("[PASS] %0s | actual=%b expected=%b", name, actual, expected);
            end
            else begin
                failed = failed + 1;
                $display("[FAIL] %0s | actual=%b expected=%b", name, actual, expected);
            end
        end
    endtask

    task reset_nodes;
        begin
            p_rst_n_a   = 1'b0;
            can_rst_n_a = 1'b0;
            p_rst_n_b   = 1'b0;
            can_rst_n_b = 1'b0;

            repeat (12) @(posedge pclk);

            p_rst_n_a   = 1'b1;
            can_rst_n_a = 1'b1;
            p_rst_n_b   = 1'b1;
            can_rst_n_b = 1'b1;

            repeat (20) @(posedge pclk);
        end
    endtask

    task configure_timing;
        begin
            apb_write_a(ADDR_BRP, 32'h00000001, 4'hF);
            apb_write_a(ADDR_SEGMENTS, 32'h00020205, 4'h7);
            apb_write_a(ADDR_SJW_CONTROL, 32'h00000001, 4'h1);

            apb_write_b(ADDR_BRP, 32'h00000001, 4'hF);
            apb_write_b(ADDR_SEGMENTS, 32'h00020205, 4'h7);
            apb_write_b(ADDR_SJW_CONTROL, 32'h00000001, 4'h1);

            repeat (10) @(posedge pclk);
        end
    endtask

    task enable_nodes;
        begin
            apb_write_a(ADDR_CONTROL, 32'h00000001, 4'h1);
            apb_write_b(ADDR_CONTROL, 32'h00000001, 4'h1);
            repeat (20) @(posedge can_clk);
        end
    endtask

    task wait_rx_data_b;
        begin
            timeout = 0;
            while ((dut_b.rx_fifo_count == 0) && (timeout < 300000)) begin
                @(posedge can_clk);
                timeout = timeout + 1;
            end

            if (timeout >= 300000) begin
                tests = tests + 1;
                failed = failed + 1;
                $display("[FAIL] Timeout waiting for RX FIFO data");
            end
            else begin
                $display("[INFO] RX FIFO count = %0d", dut_b.rx_fifo_count);
            end
        end
    endtask

    task wait_tx_complete_a;
        begin
            timeout = 0;
            rdata = 32'd0;
            rerr = 1'b0;

            while ((rdata[2] == 1'b0) && (timeout < 300000)) begin
                apb_read_a(ADDR_TX_STATUS, rdata, rerr);
                if (rdata[2] == 1'b0)
                    repeat (4) @(posedge can_clk);
                timeout = timeout + 1;
            end

            if (timeout >= 300000) begin
                tests = tests + 1;
                failed = failed + 1;
                $display("[FAIL] Timeout waiting for sticky TX completion");
            end
        end
    endtask

    task check_rx_frame_b;
        input [28:0] expected_id;
        input expected_ide;
        input expected_rtr;
        input [3:0] expected_dlc;
        input [63:0] expected_data;
        begin
            check32(dut_b.rx_identifier_can, {3'd0, expected_id}, "CAN-domain RX identifier");
            checkbit(dut_b.rx_ide_can, expected_ide, "CAN-domain RX IDE");
            checkbit(dut_b.rx_rtr_can, expected_rtr, "CAN-domain RX RTR");
            check32({28'd0, dut_b.rx_dlc_can}, {28'd0, expected_dlc}, "CAN-domain RX DLC");
            check32(dut_b.rx_data_can[31:0], expected_data[31:0], "CAN-domain RX data low");
            check32(dut_b.rx_data_can[63:32], expected_data[63:32], "CAN-domain RX data high");
        end
    endtask

    task pop_rx_b;
        begin
            apb_write_b(ADDR_RX_COMMAND, 32'h00000001, 4'h1);
            repeat (8) @(posedge pclk);
        end
    endtask

    task test_apb_and_reset;
        begin
            $display("");
            $display("============================================================");
            $display("TEST 1: RESET AND APB BASIC ACCESS");
            $display("============================================================");

            apb_read_a(ADDR_VERSION, rdata, rerr);
            check32(rdata, 32'h01002001, "VERSION");
            checkbit(rerr, 1'b0, "VERSION read no error");

            apb_read_a(ADDR_CONTROL, rdata, rerr);
            check32(rdata, 32'h00000000, "CONTROL reset");
            checkbit(rerr, 1'b0, "CONTROL read no error");

            apb_read_a(ADDR_STATUS, rdata, rerr);
            checkbit(rdata[0], 1'b0, "STATUS CAN disabled");
            checkbit(rerr, 1'b0, "STATUS read no error");

            apb_read_a(ADDR_RX_STATUS, rdata, rerr);
            checkbit(rdata[8], 1'b1, "RX FIFO empty after reset");
            checkbit(rdata[9], 1'b0, "RX FIFO full after reset");
            checkbit(rdata[10], 1'b0, "RX FIFO overflow clear after reset");
            check32({24'd0, rdata[7:0]}, 32'd0, "RX FIFO count after reset");

            apb_read_a(ADDR_TEC, rdata, rerr);
            check32(rdata, 32'd0, "TEC reset");

            apb_read_a(ADDR_REC, rdata, rerr);
            check32(rdata, 32'd0, "REC reset");
        end
    endtask

    task test_standard_frame;
        begin
            $display("");
            $display("============================================================");
            $display("TEST 2: STANDARD DATA FRAME THROUGH TOP LEVEL");
            $display("============================================================");
            $display("ID   = %h", STD_ID_A);
            $display("DATA = %h", STD_DATA_A);

            apb_write_a(ADDR_TX_ID, {18'd0, STD_ID_A}, 4'hF);
            apb_write_a(ADDR_TX_CTRL, 32'h00000020, 4'h1);
            apb_write_a(ADDR_TX_DATA_LO, STD_DATA_A[31:0], 4'hF);
            apb_write_a(ADDR_TX_DATA_HI, STD_DATA_A[63:32], 4'hF);

            apb_read_a(ADDR_TX_ID, rdata, rerr);
            check32(rdata, {21'd0, STD_ID_A}, "STD TX ID readback");
            checkbit(rerr, 1'b0, "STD TX ID read no error");

            apb_read_a(ADDR_TX_CTRL, rdata, rerr);
            check32(rdata, 32'h00000020, "STD TX CTRL readback");

            apb_read_a(ADDR_TX_DATA_LO, rdata, rerr);
            check32(rdata, STD_DATA_A[31:0], "STD TX DATA LOW readback");

            apb_read_a(ADDR_TX_DATA_HI, rdata, rerr);
            check32(rdata, STD_DATA_A[63:32], "STD TX DATA HIGH readback");

            apb_write_a(ADDR_TX_COMMAND, 32'h00000001, 4'h1);

            wait_rx_data_b;
            wait_tx_complete_a;
            repeat (20) @(posedge pclk);

            check_rx_frame_b({18'd0, STD_ID_A}, 1'b0, 1'b0, 4'd8, STD_DATA_A);

            apb_read_b(ADDR_RX_STATUS, rdata, rerr);
            checkbit(rdata[8], 1'b0, "STD RX FIFO not empty");
            checkbit(rdata[9], 1'b0, "STD RX FIFO not full");
            checkbit(rdata[10], 1'b0, "STD RX FIFO overflow clear");
            check32({24'd0, rdata[7:0]}, 32'd1, "STD RX FIFO count");

            apb_read_b(ADDR_RX_ID, rdata, rerr);
            check32(rdata, {3'd0, {18'd0, STD_ID_A}}, "STD RX ID APB read");

            apb_read_b(ADDR_RX_CTRL, rdata, rerr);
            check32(rdata, 32'h00000020, "STD RX CTRL APB read");

            apb_read_b(ADDR_RX_DATA_LO, rdata, rerr);
            check32(rdata, STD_DATA_A[31:0], "STD RX DATA LOW APB read");

            apb_read_b(ADDR_RX_DATA_HI, rdata, rerr);
            check32(rdata, STD_DATA_A[63:32], "STD RX DATA HIGH APB read");

            pop_rx_b;

            apb_read_b(ADDR_RX_STATUS, rdata, rerr);
            checkbit(rdata[8], 1'b1, "STD RX FIFO empty after pop");
            check32({24'd0, rdata[7:0]}, 32'd0, "STD RX FIFO count after pop");
        end
    endtask

    task test_extended_frame;
        begin
            $display("");
            $display("============================================================");
            $display("TEST 3: EXTENDED DATA FRAME THROUGH TOP LEVEL");
            $display("============================================================");
            $display("ID   = %h", EXT_ID);
            $display("DATA = %h", EXT_DATA);

            apb_write_a(ADDR_TX_ID, {3'd0, EXT_ID}, 4'hF);
            apb_write_a(ADDR_TX_CTRL, 32'h00000021, 4'h1);
            apb_write_a(ADDR_TX_DATA_LO, EXT_DATA[31:0], 4'hF);
            apb_write_a(ADDR_TX_DATA_HI, EXT_DATA[63:32], 4'hF);

            apb_read_a(ADDR_TX_ID, rdata, rerr);
            check32(rdata, {3'd0, EXT_ID}, "EXT TX ID readback");

            apb_read_a(ADDR_TX_CTRL, rdata, rerr);
            check32(rdata, 32'h00000021, "EXT TX CTRL readback");

            apb_read_a(ADDR_TX_DATA_LO, rdata, rerr);
            check32(rdata, EXT_DATA[31:0], "EXT TX DATA LOW readback");

            apb_read_a(ADDR_TX_DATA_HI, rdata, rerr);
            check32(rdata, EXT_DATA[63:32], "EXT TX DATA HIGH readback");

            apb_write_a(ADDR_TX_COMMAND, 32'h00000001, 4'h1);

            wait_rx_data_b;
            wait_tx_complete_a;
            repeat (20) @(posedge pclk);

            check_rx_frame_b(EXT_ID, 1'b1, 1'b0, 4'd8, EXT_DATA);

            apb_read_b(ADDR_RX_STATUS, rdata, rerr);
            checkbit(rdata[8], 1'b0, "EXT RX FIFO not empty");
            check32({24'd0, rdata[7:0]}, 32'd1, "EXT RX FIFO count");

            apb_read_b(ADDR_RX_ID, rdata, rerr);
            check32(rdata, {3'd0, EXT_ID}, "EXT RX ID APB read");

            apb_read_b(ADDR_RX_CTRL, rdata, rerr);
            check32(rdata, 32'h00000021, "EXT RX CTRL APB read");

            apb_read_b(ADDR_RX_DATA_LO, rdata, rerr);
            check32(rdata, EXT_DATA[31:0], "EXT RX DATA LOW APB read");

            apb_read_b(ADDR_RX_DATA_HI, rdata, rerr);
            check32(rdata, EXT_DATA[63:32], "EXT RX DATA HIGH APB read");

            pop_rx_b;

            apb_read_b(ADDR_RX_STATUS, rdata, rerr);
            checkbit(rdata[8], 1'b1, "EXT RX FIFO empty after pop");
            check32({24'd0, rdata[7:0]}, 32'd0, "EXT RX FIFO count after pop");
        end
    endtask

    task test_back_to_back_frames;
        begin
            $display("");
            $display("============================================================");
            $display("TEST 4: TWO STANDARD FRAMES AND FIFO ORDER");
            $display("============================================================");

            apb_write_a(ADDR_TX_ID, {18'd0, STD_ID_A}, 4'hF);
            apb_write_a(ADDR_TX_CTRL, 32'h00000020, 4'h1);
            apb_write_a(ADDR_TX_DATA_LO, STD_DATA_A[31:0], 4'hF);
            apb_write_a(ADDR_TX_DATA_HI, STD_DATA_A[63:32], 4'hF);
            apb_write_a(ADDR_TX_COMMAND, 32'h00000001, 4'h1);

            wait_rx_data_b;
            wait_tx_complete_a;

            repeat (20) @(posedge can_clk);

            apb_write_a(ADDR_TX_ID, {18'd0, STD_ID_B}, 4'hF);
            apb_write_a(ADDR_TX_CTRL, 32'h00000020, 4'h1);
            apb_write_a(ADDR_TX_DATA_LO, STD_DATA_B[31:0], 4'hF);
            apb_write_a(ADDR_TX_DATA_HI, STD_DATA_B[63:32], 4'hF);
            apb_write_a(ADDR_TX_COMMAND, 32'h00000001, 4'h1);

            timeout = 0;
            while ((dut_b.rx_fifo_count < 2) && (timeout < 300000)) begin
                @(posedge can_clk);
                timeout = timeout + 1;
            end

            if (timeout >= 300000) begin
                tests = tests + 1;
                failed = failed + 1;
                $display("[FAIL] Timeout waiting for second RX frame");
            end
            else begin
                $display("[PASS] Two frames accumulated in RX FIFO");
                tests = tests + 1;
                passed = passed + 1;
            end

            apb_read_b(ADDR_RX_ID, rdata, rerr);
            check32(rdata, {3'd0, {18'd0, STD_ID_A}}, "FIFO entry 0 ID");
            apb_read_b(ADDR_RX_DATA_LO, rdata, rerr);
            check32(rdata, STD_DATA_A[31:0], "FIFO entry 0 DATA LOW");
            apb_read_b(ADDR_RX_DATA_HI, rdata, rerr);
            check32(rdata, STD_DATA_A[63:32], "FIFO entry 0 DATA HIGH");
            pop_rx_b;

            apb_read_b(ADDR_RX_ID, rdata, rerr);
            check32(rdata, {3'd0, {18'd0, STD_ID_B}}, "FIFO entry 1 ID");
            apb_read_b(ADDR_RX_DATA_LO, rdata, rerr);
            check32(rdata, STD_DATA_B[31:0], "FIFO entry 1 DATA LOW");
            apb_read_b(ADDR_RX_DATA_HI, rdata, rerr);
            check32(rdata, STD_DATA_B[63:32], "FIFO entry 1 DATA HIGH");
            pop_rx_b;

            apb_read_b(ADDR_RX_STATUS, rdata, rerr);
            checkbit(rdata[8], 1'b1, "FIFO empty after draining two frames");
            check32({24'd0, rdata[7:0]}, 32'd0, "FIFO count after draining two frames");
        end
    endtask

    initial begin
        tests = 0;
        passed = 0;
        failed = 0;
        timeout = 0;

        pclk = 1'b0;
        can_clk = 1'b0;

        PADDR_A = 12'd0;
        PSEL_A = 1'b0;
        PENABLE_A = 1'b0;
        PWRITE_A = 1'b0;
        PWDATA_A = 32'd0;
        PSTRB_A = 4'd0;

        PADDR_B = 12'd0;
        PSEL_B = 1'b0;
        PENABLE_B = 1'b0;
        PWRITE_B = 1'b0;
        PWDATA_B = 32'd0;
        PSTRB_B = 4'd0;

        p_rst_n_a = 1'b0;
        can_rst_n_a = 1'b0;
        p_rst_n_b = 1'b0;
        can_rst_n_b = 1'b0;

        $display("============================================================");
        $display(" CAN 2.0B TOP-LEVEL BASIC FUNCTIONALITY TEST");
        $display("============================================================");

        reset_nodes;
        test_apb_and_reset;

        configure_timing;
        enable_nodes;

        test_standard_frame;

        test_extended_frame;

        test_back_to_back_frames;

        $display("");
        $display("============================================================");
        $display(" FINAL RESULTS");
        $display("============================================================");
        $display("Tests  = %0d", tests);
        $display("Passed = %0d", passed);
        $display("Failed = %0d", failed);

        if (failed == 0)
            $display("RESULT: PASS");
        else
            $display("RESULT: FAIL");

        $display("============================================================");
        $finish;
    end

endmodule

