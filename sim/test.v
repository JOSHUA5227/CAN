`timescale 1ns/1ps

module tb_can_controller_top;

  // ------------------------------------------------------------------
  // Register Offsets (0x000 - 0x09C)
  // ------------------------------------------------------------------
  localparam [11:0] ADDR_VERSION      = 12'h000;
  localparam [11:0] ADDR_CONTROL      = 12'h004;
  localparam [11:0] ADDR_STATUS       = 12'h008;
  localparam [11:0] ADDR_ERROR_STATUS = 12'h00C;
  localparam [11:0] ADDR_BRP          = 12'h010;
  localparam [11:0] ADDR_SEGMENTS     = 12'h014;
  localparam [11:0] ADDR_SJW_CONTROL  = 12'h018;
  localparam [11:0] ADDR_TX_ID        = 12'h01C; // MB0_ID
  localparam [11:0] ADDR_TX_CTRL      = 12'h020; // MB0_CTRL
  localparam [11:0] ADDR_TX_DATA_LO   = 12'h024; // MB0_DATA_LO
  localparam [11:0] ADDR_TX_DATA_HI   = 12'h028; // MB0_DATA_HI
  localparam [11:0] ADDR_TX_COMMAND   = 12'h02C; // MB0_CMD
  localparam [11:0] ADDR_TX_STATUS    = 12'h030;
  localparam [11:0] ADDR_RX_STATUS    = 12'h034;
  localparam [11:0] ADDR_RX_ID        = 12'h038;
  localparam [11:0] ADDR_RX_CTRL      = 12'h03C;
  localparam [11:0] ADDR_RX_DATA_LO   = 12'h040;
  localparam [11:0] ADDR_RX_DATA_HI   = 12'h044;
  localparam [11:0] ADDR_RX_COMMAND   = 12'h048;
  localparam [11:0] ADDR_FILTER0_ID   = 12'h04C;
  localparam [11:0] ADDR_FILTER0_MASK = 12'h050;
  localparam [11:0] ADDR_FILTER0_CTRL = 12'h054;
  localparam [11:0] ADDR_FILTER1_ID   = 12'h058;
  localparam [11:0] ADDR_FILTER1_MASK = 12'h05C;
  localparam [11:0] ADDR_FILTER1_CTRL = 12'h060;
  localparam [11:0] ADDR_TEC          = 12'h064;
  localparam [11:0] ADDR_REC          = 12'h068;
  localparam [11:0] ADDR_RX_TIMESTAMP = 12'h06C;
  localparam [11:0] ADDR_EVENT_STATUS = 12'h070;
  localparam [11:0] ADDR_TX_MB_STATUS = 12'h074;
  localparam [11:0] ADDR_MB1_ID       = 12'h078;
  localparam [11:0] ADDR_MB1_CTRL     = 12'h07C;
  localparam [11:0] ADDR_MB1_DATA_LO  = 12'h080;
  localparam [11:0] ADDR_MB1_DATA_HI  = 12'h084;
  localparam [11:0] ADDR_MB1_CMD      = 12'h088;
  localparam [11:0] ADDR_MB2_ID       = 12'h08C;
  localparam [11:0] ADDR_MB2_CTRL     = 12'h090;
  localparam [11:0] ADDR_MB2_DATA_LO  = 12'h094;
  localparam [11:0] ADDR_MB2_DATA_HI  = 12'h098;
  localparam [11:0] ADDR_MB2_CMD      = 12'h09C;

  // Frame controller states (matches rx_datapath / can_frame_controller)
  localparam [4:0] FRAME_DATA       = 5'd8;
  localparam [4:0] FRAME_CRC_DELIM  = 5'd10;
  localparam [4:0] FRAME_ACK        = 5'd11;
  localparam [4:0] FRAME_ERROR_FLAG = 5'd15;
  localparam [4:0] FRAME_SUSPEND    = 5'd18;

  // Nominal bit timing for matched-clock suites:
  // BRP=1, PROP=5, PH1=4, PH2=2 => 12 TQ/bit (sample point @ 10 TQ = 83.3%), SJW=2
  localparam [31:0] NOM_BRP = 32'd1;
  localparam [31:0] NOM_SEG = 32'h0002_0405;
  localparam [31:0] NOM_SJW = 32'd2;

  // ------------------------------------------------------------------
  // Multi-Profile Clocks & Single Reset
  //   0: pclk=100 MHz, can_clk_A=can_clk_B=38.46 MHz (Suites 1-12, 13D)
  //   1: pclk=10 MHz,  can_clk_A=can_clk_B=100 MHz   (10:1 inverted CDC)
  //   2: pclk=100 MHz, can_clk_A=100 MHz, can_clk_B=8 MHz (1 Mbps interop)
  //   3: pclk=100 MHz, can_clk_A=50.00 MHz, can_clk_B=49.26 MHz (-1.5% drift)
  // ------------------------------------------------------------------
  reg [1:0] clk_profile;
  reg       pclk;
  reg       can_clk_A;
  reg       can_clk_b_osc;
  reg       rst_n;

  initial begin
    clk_profile   = 2'd0;
    pclk          = 1'b0;
    can_clk_A     = 1'b0;
    can_clk_b_osc = 1'b0;
  end

  always begin
    case (clk_profile)
      2'd1:    #50;
      default: #5;
    endcase
    pclk = ~pclk;
  end

  always begin
    case (clk_profile)
      2'd1:    #5;
      2'd2:    #5;
      2'd3:    #10;
      default: #13;
    endcase
    can_clk_A = ~can_clk_A;
  end

  always begin
    case (clk_profile)
      2'd2:    #62.5;
      2'd3:    #10.15;
      default: #13;
    endcase
    can_clk_b_osc = ~can_clk_b_osc;
  end

  wire can_clk_B = ((clk_profile == 2'd2) || (clk_profile == 2'd3)) ? can_clk_b_osc : can_clk_A;

  // ------------------------------------------------------------------
  // APB4 Signals & Shared CAN Bus with Surgical Fault Injectors
  // ------------------------------------------------------------------
  reg  [11:0] PADDR_A,   PADDR_B;
  reg         PSEL_A,    PSEL_B;
  reg         PENABLE_A, PENABLE_B;
  reg         PWRITE_A,  PWRITE_B;
  reg  [31:0] PWDATA_A,  PWDATA_B;
  reg  [3:0]  PSTRB_A,   PSTRB_B;

  wire [31:0] PRDATA_A,  PRDATA_B;
  wire        PREADY_A,  PREADY_B;
  wire        PSLVERR_A, PSLVERR_B;

  wire can_tx_A, can_tx_B;

  reg bus_b_connected;
  reg rx_only_isolate_b;
  reg inject_ack_en;
  reg inject_bit_err_en;
  reg inject_crc_arm;
  reg inject_stuff_arm;
  reg inject_form_arm;
  reg inject_form_cont;

  // Single-driver one-shot injector state machines (driven on can_clk_A)
  reg       inject_crc_flip;
  reg       inject_crc_done;
  reg [5:0] inject_crc_cnt;
  reg       inject_stuff_done;
  reg       inject_form_done;

  always @(posedge can_clk_A or negedge rst_n) begin
    if (!rst_n) begin
      inject_crc_flip   <= 1'b0;
      inject_crc_done   <= 1'b0;
      inject_crc_cnt    <= 6'd0;
      inject_stuff_done <= 1'b0;
      inject_form_done  <= 1'b0;
    end else begin
      // One-shot 1-bit flip during DATA on can_rx_B (for 12 TQ/bit: flips bit 1 only)
      if (!inject_crc_arm) begin
        inject_crc_flip <= 1'b0;
        inject_crc_done <= 1'b0;
        inject_crc_cnt  <= 6'd0;
      end else if (!inject_crc_done && (dut_B.u_can_controller.frame_state == FRAME_DATA)) begin
        inject_crc_cnt <= inject_crc_cnt + 6'd1;
        if (inject_crc_cnt == 6'd14)
          inject_crc_flip <= 1'b1;
        else if (inject_crc_cnt == 6'd23) begin
          inject_crc_flip <= 1'b0;
          inject_crc_done <= 1'b1;
        end
      end else begin
        inject_crc_flip <= 1'b0;
      end

      // One-shot stuff error on can_rx_B: releases as soon as Node B enters ERROR_FLAG
      if (!inject_stuff_arm)
        inject_stuff_done <= 1'b0;
      else if (dut_B.u_can_controller.frame_state == FRAME_ERROR_FLAG)
        inject_stuff_done <= 1'b1;

      // One-shot form error on can_rx_B: releases as soon as Node B enters ERROR_FLAG
      if (!inject_form_arm)
        inject_form_done <= 1'b0;
      else if (dut_B.u_can_controller.frame_state == FRAME_ERROR_FLAG)
        inject_form_done <= 1'b1;
    end
  end

  wire inject_ack_dom     = inject_ack_en     && (dut_A.u_can_controller.frame_state == FRAME_ACK);
  wire inject_bit_err_dom = inject_bit_err_en && (dut_A.u_can_controller.frame_state == FRAME_DATA)
                                              && (can_tx_A === 1'b1);
  wire bus_inject_n       = ~(inject_ack_dom | inject_bit_err_dom);

  wire b_stuff_dom        = inject_stuff_arm && !inject_stuff_done
                            && (dut_B.u_can_controller.frame_state == FRAME_DATA);
  wire b_form_dom         = (inject_form_cont || (inject_form_arm && !inject_form_done))
                            && (dut_B.u_can_controller.frame_state == FRAME_CRC_DELIM);
  wire b_fault_n          = ~(b_stuff_dom | b_form_dom);

  wire can_bus_a = can_tx_A & ((bus_b_connected && !rx_only_isolate_b) ? can_tx_B : 1'b1)
                   & bus_inject_n;
  wire can_bus_b = (bus_b_connected
                     ? (can_tx_A & can_tx_B
                        & (rx_only_isolate_b ? 1'b1 : bus_inject_n) & b_fault_n)
                     : 1'b1) ^ inject_crc_flip;

  wire can_rx_A = can_bus_a;
  wire can_rx_B = can_bus_b;

  // ------------------------------------------------------------------
  // DUT Instantiations (2 CAN Nodes Connected via Shared Bus)
  // ------------------------------------------------------------------
  can_controller_top #(
    .FIFO_DEPTH   (8),
    .FIFO_WIDTH   (131),
    .ADDR_WIDTH   (12)
  ) dut_A (
    .pclk    (pclk),
    .can_clk (can_clk_A),
    .rst_n   (rst_n),
    .PADDR   (PADDR_A),
    .PSEL    (PSEL_A),
    .PENABLE (PENABLE_A),
    .PWRITE  (PWRITE_A),
    .PWDATA  (PWDATA_A),
    .PSTRB   (PSTRB_A),
    .PRDATA  (PRDATA_A),
    .PREADY  (PREADY_A),
    .PSLVERR (PSLVERR_A),
    .can_rx  (can_rx_A),
    .can_tx  (can_tx_A)
  );

  can_controller_top #(
    .FIFO_DEPTH   (8),
    .FIFO_WIDTH   (131),
    .ADDR_WIDTH   (12)
  ) dut_B (
    .pclk    (pclk),
    .can_clk (can_clk_B),
    .rst_n   (rst_n),
    .PADDR   (PADDR_B),
    .PSEL    (PSEL_B),
    .PENABLE (PENABLE_B),
    .PWRITE  (PWRITE_B),
    .PWDATA  (PWDATA_B),
    .PSTRB   (PSTRB_B),
    .PRDATA  (PRDATA_B),
    .PREADY  (PREADY_B),
    .PSLVERR (PSLVERR_B),
    .can_rx  (can_rx_B),
    .can_tx  (can_tx_B)
  );

  // ------------------------------------------------------------------
  // Pin, Suspend & Peak-REC Monitors (Single-Driver via clr_monitors)
  // ------------------------------------------------------------------
  reg        clr_monitors;
  reg        tx_a_saw_dom;
  reg        tx_b_saw_dom;
  reg        suspend_a_seen;
  reg [31:0] rec_b_peak;

  always @(posedge can_clk_A or negedge rst_n) begin
    if (!rst_n || clr_monitors) begin
      tx_a_saw_dom   <= 1'b0;
      suspend_a_seen <= 1'b0;
    end else begin
      if (can_tx_A === 1'b0)
        tx_a_saw_dom <= 1'b1;
      if (dut_A.u_can_controller.frame_state == FRAME_SUSPEND)
        suspend_a_seen <= 1'b1;
    end
  end

  always @(posedge can_clk_B or negedge rst_n) begin
    if (!rst_n || clr_monitors)
      tx_b_saw_dom <= 1'b0;
    else if (can_tx_B === 1'b0)
      tx_b_saw_dom <= 1'b1;
  end

  always @(posedge pclk or negedge rst_n) begin
    if (!rst_n || clr_monitors)
      rec_b_peak <= 32'd0;
    else if (dut_B.u_can_apb_slave.rec_reg > rec_b_peak)
      rec_b_peak <= dut_B.u_can_apb_slave.rec_reg;
  end

  // ------------------------------------------------------------------
  // Scoreboard & Scratch Variables
  // ------------------------------------------------------------------
  integer pass_count;
  integer fail_count;
  integer suite_pass;
  integer suite_fail;

  reg [31:0] rdata, rdata2;
  reg        slverr, slverr2;
  reg [31:0] prev_ts, cur_ts;
  integer    idx;

  // Global simulation watchdog (100 ms)
  initial begin
    #100_000_000;
    $display("\n[FATAL] GLOBAL WATCHDOG TIMEOUT at t=%0t", $time);
    $display("PASS=%0d FAIL=%0d", pass_count, fail_count);
    $finish;
  end

  initial begin
    $dumpfile("tb_can_controller_top.vcd");
    $dumpvars(0, tb_can_controller_top);
  end

  // ------------------------------------------------------------------
  // Check Helpers
  // ------------------------------------------------------------------
  task begin_suite;
    input [8*64-1:0] title;
    begin
      suite_pass = 0;
      suite_fail = 0;
      $display("\n======================================================================");
      $display("  %0s", title);
      $display("======================================================================");
    end
  endtask

  task end_suite;
    input [8*64-1:0] title;
    begin
      $display("--- %0s SUMMARY: PASS=%0d, FAIL=%0d ---", title, suite_pass, suite_fail);
    end
  endtask

  task check_eq32;
    input [31:0]     actual;
    input [31:0]     expected;
    input [8*56-1:0] name;
    begin
      if (actual === expected) begin
        pass_count = pass_count + 1;
        suite_pass = suite_pass + 1;
      end else begin
        fail_count = fail_count + 1;
        suite_fail = suite_fail + 1;
        $display("[FAIL] %0s | exp=0x%08h act=0x%08h (t=%0t)", name, expected, actual, $time);
      end
    end
  endtask

  task check_bit;
    input            actual;
    input            expected;
    input [8*56-1:0] name;
    begin
      if (actual === expected) begin
        pass_count = pass_count + 1;
        suite_pass = suite_pass + 1;
      end else begin
        fail_count = fail_count + 1;
        suite_fail = suite_fail + 1;
        $display("[FAIL] %0s | exp=%b act=%b (t=%0t)", name, expected, actual, $time);
      end
    end
  endtask

  task check_cond;
    input            cond;
    input [8*56-1:0] name;
    begin
      if (cond === 1'b1) begin
        pass_count = pass_count + 1;
        suite_pass = suite_pass + 1;
      end else begin
        fail_count = fail_count + 1;
        suite_fail = suite_fail + 1;
        $display("[FAIL] %0s | condition false (t=%0t)", name, $time);
      end
    end
  endtask

  task reset_monitors;
    begin
      clr_monitors = 1'b1;
      @(posedge can_clk_A);
      @(posedge can_clk_B);
      @(posedge pclk);
      clr_monitors = 1'b0;
    end
  endtask

  // ------------------------------------------------------------------
  // APB4 Bus Drivers (Zero-Wait-State, AMBA APB4 Compliant PSTRB)
  // ------------------------------------------------------------------
  task apb_write;
    input        node; // 0 = A, 1 = B
    input [11:0] addr;
    input [31:0] data;
    input [3:0]  strb;
    output       err;
    begin
      @(posedge pclk);
      if (!node) begin
        PADDR_A   <= addr;
        PWDATA_A  <= data;
        PWRITE_A  <= 1'b1;
        PSEL_A    <= 1'b1;
        PENABLE_A <= 1'b0;
        PSTRB_A   <= strb;
      end else begin
        PADDR_B   <= addr;
        PWDATA_B  <= data;
        PWRITE_B  <= 1'b1;
        PSEL_B    <= 1'b1;
        PENABLE_B <= 1'b0;
        PSTRB_B   <= strb;
      end

      @(posedge pclk);
      if (!node) PENABLE_A <= 1'b1;
      else       PENABLE_B <= 1'b1;

      #1;
      err = node ? PSLVERR_B : PSLVERR_A;

      @(posedge pclk);
      while (!(node ? PREADY_B : PREADY_A))
        @(posedge pclk);

      if (!node) begin
        PSEL_A    <= 1'b0;
        PENABLE_A <= 1'b0;
        PWRITE_A  <= 1'b0;
        PADDR_A   <= 12'd0;
        PWDATA_A  <= 32'd0;
        PSTRB_A   <= 4'd0;
      end else begin
        PSEL_B    <= 1'b0;
        PENABLE_B <= 1'b0;
        PWRITE_B  <= 1'b0;
        PADDR_B   <= 12'd0;
        PWDATA_B  <= 32'd0;
        PSTRB_B   <= 4'd0;
      end
    end
  endtask

  task apb_read;
    input         node; // 0 = A, 1 = B
    input  [11:0] addr;
    output [31:0] data;
    output        err;
    begin
      @(posedge pclk);
      if (!node) begin
        PADDR_A   <= addr;
        PWRITE_A  <= 1'b0;
        PSEL_A    <= 1'b1;
        PENABLE_A <= 1'b0;
        PSTRB_A   <= 4'b0000;
      end else begin
        PADDR_B   <= addr;
        PWRITE_B  <= 1'b0;
        PSEL_B    <= 1'b1;
        PENABLE_B <= 1'b0;
        PSTRB_B   <= 4'b0000;
      end

      @(posedge pclk);
      if (!node) PENABLE_A <= 1'b1;
      else       PENABLE_B <= 1'b1;

      #1;
      data = node ? PRDATA_B  : PRDATA_A;
      err  = node ? PSLVERR_B : PSLVERR_A;

      @(posedge pclk);
      while (!(node ? PREADY_B : PREADY_A))
        @(posedge pclk);

      if (!node) begin
        PSEL_A    <= 1'b0;
        PENABLE_A <= 1'b0;
        PADDR_A   <= 12'd0;
      end else begin
        PSEL_B    <= 1'b0;
        PENABLE_B <= 1'b0;
        PADDR_B   <= 12'd0;
      end
    end
  endtask

  // Simultaneous APB write to Node A and Node B (for live bus arbitration collisions)
  task apb_write_both;
    input  [11:0] addr_a;
    input  [31:0] data_a;
    input  [11:0] addr_b;
    input  [31:0] data_b;
    output        err_a;
    output        err_b;
    begin
      @(posedge pclk);
      PADDR_A <= addr_a; PWDATA_A <= data_a; PWRITE_A <= 1'b1; PSEL_A <= 1'b1; PENABLE_A <= 1'b0; PSTRB_A <= 4'hF;
      PADDR_B <= addr_b; PWDATA_B <= data_b; PWRITE_B <= 1'b1; PSEL_B <= 1'b1; PENABLE_B <= 1'b0; PSTRB_B <= 4'hF;

      @(posedge pclk);
      PENABLE_A <= 1'b1;
      PENABLE_B <= 1'b1;

      #1;
      err_a = PSLVERR_A;
      err_b = PSLVERR_B;

      @(posedge pclk);
      PSEL_A <= 1'b0; PENABLE_A <= 1'b0; PWRITE_A <= 1'b0; PSTRB_A <= 4'd0;
      PSEL_B <= 1'b0; PENABLE_B <= 1'b0; PWRITE_B <= 1'b0; PSTRB_B <= 4'd0;
    end
  endtask

  // Zero-idle-cycle back-to-back APB: WR RX_COMMAND=1 immediately followed by RD RX_ID
  task apb_b2b_pop_then_read_rx_id;
    input         node;
    output        pop_err;
    output [31:0] id_data;
    output        id_err;
    begin
      // Transfer 1: SETUP WR RX_COMMAND = 1
      @(posedge pclk);
      if (!node) begin
        PADDR_A <= ADDR_RX_COMMAND; PWDATA_A <= 32'd1; PWRITE_A <= 1'b1;
        PSEL_A  <= 1'b1; PENABLE_A <= 1'b0; PSTRB_A <= 4'hF;
      end else begin
        PADDR_B <= ADDR_RX_COMMAND; PWDATA_B <= 32'd1; PWRITE_B <= 1'b1;
        PSEL_B  <= 1'b1; PENABLE_B <= 1'b0; PSTRB_B <= 4'hF;
      end

      // Transfer 1: ACCESS WR RX_COMMAND = 1
      @(posedge pclk);
      if (!node) PENABLE_A <= 1'b1;
      else       PENABLE_B <= 1'b1;
      #1;
      pop_err = node ? PSLVERR_B : PSLVERR_A;

      // Transfer 2 (ZERO IDLE CYCLES): SETUP RD RX_ID on very next edge
      @(posedge pclk);
      if (!node) begin
        PADDR_A <= ADDR_RX_ID; PWRITE_A <= 1'b0;
        PSEL_A  <= 1'b1; PENABLE_A <= 1'b0; PSTRB_A <= 4'b0000;
      end else begin
        PADDR_B <= ADDR_RX_ID; PWRITE_B <= 1'b0;
        PSEL_B  <= 1'b1; PENABLE_B <= 1'b0; PSTRB_B <= 4'b0000;
      end

      // Transfer 2: ACCESS RD RX_ID
      @(posedge pclk);
      if (!node) PENABLE_A <= 1'b1;
      else       PENABLE_B <= 1'b1;
      #1;
      id_data = node ? PRDATA_B  : PRDATA_A;
      id_err  = node ? PSLVERR_B : PSLVERR_A;

      @(posedge pclk);
      if (!node) begin
        PSEL_A <= 1'b0; PENABLE_A <= 1'b0; PADDR_A <= 12'd0; PWDATA_A <= 32'd0; PSTRB_A <= 4'd0;
      end else begin
        PSEL_B <= 1'b0; PENABLE_B <= 1'b0; PADDR_B <= 12'd0; PWDATA_B <= 32'd0; PSTRB_B <= 4'd0;
      end
    end
  endtask

  // ------------------------------------------------------------------
  // High-Level Controller Helpers
  // ------------------------------------------------------------------
  task apply_reset;
    begin
      PADDR_A = 12'd0; PSEL_A = 1'b0; PENABLE_A = 1'b0; PWRITE_A = 1'b0; PWDATA_A = 32'd0; PSTRB_A = 4'd0;
      PADDR_B = 12'd0; PSEL_B = 1'b0; PENABLE_B = 1'b0; PWRITE_B = 1'b0; PWDATA_B = 32'd0; PSTRB_B = 4'd0;
      bus_b_connected   = 1'b1;
      rx_only_isolate_b = 1'b0;
      inject_ack_en     = 1'b0;
      inject_bit_err_en = 1'b0;
      inject_crc_arm    = 1'b0;
      inject_stuff_arm  = 1'b0;
      inject_form_arm   = 1'b0;
      inject_form_cont  = 1'b0;
      clr_monitors      = 1'b0;
      rst_n             = 1'b0;
      repeat (6) @(posedge can_clk_A);
      repeat (6) @(posedge can_clk_B);
      repeat (6) @(posedge pclk);
      rst_n             = 1'b1;
      repeat (6) @(posedge can_clk_A);
      repeat (6) @(posedge can_clk_B);
      repeat (10) @(posedge pclk);
    end
  endtask

  task wait_cfg_sync;
    input node;
    reg [31:0] st;
    reg        e;
    integer    t;
    begin
      repeat (3) @(posedge pclk);
      t = 0;
      apb_read(node, ADDR_TX_MB_STATUS, st, e);
      while (st[10] && (t < 400)) begin
        apb_read(node, ADDR_TX_MB_STATUS, st, e);
        t = t + 1;
      end
      check_bit(st[10], 1'b0, "CFG_UPDATE_PENDING cleared");
    end
  endtask

  task cfg_write;
    input        node;
    input [11:0] addr;
    input [31:0] data;
    reg          e;
    begin
      apb_write(node, addr, data, 4'hF, e);
      check_bit(e, 1'b0, "cfg_write PSLVERR=0");
      wait_cfg_sync(node);
    end
  endtask

  task setup_node_custom;
    input        node;
    input [31:0] brp_v;
    input [31:0] seg_v;
    input [31:0] sjw_v;
    input [2:0]  ctrl_val;
    begin
      cfg_write(node, ADDR_BRP,          brp_v);
      cfg_write(node, ADDR_SEGMENTS,     seg_v);
      cfg_write(node, ADDR_SJW_CONTROL,  sjw_v);
      cfg_write(node, ADDR_FILTER0_ID,   32'd0);
      cfg_write(node, ADDR_FILTER0_MASK, 32'd0);
      cfg_write(node, ADDR_FILTER0_CTRL, 32'd0);
      cfg_write(node, ADDR_FILTER1_ID,   32'd0);
      cfg_write(node, ADDR_FILTER1_MASK, 32'd0);
      cfg_write(node, ADDR_FILTER1_CTRL, 32'd0);
      cfg_write(node, ADDR_CONTROL,      {29'd0, ctrl_val});
      repeat (4) @(posedge can_clk_A);
      repeat (4) @(posedge can_clk_B);
    end
  endtask

  task setup_node_nominal;
    input       node;
    input [2:0] ctrl_val;
    begin
      setup_node_custom(node, NOM_BRP, NOM_SEG, NOM_SJW, ctrl_val);
    end
  endtask

  task load_mb;
    input        node;
    input [1:0]  mb;
    input [28:0] id;
    input        ide;
    input        rtr;
    input [3:0]  dlc;
    input [31:0] data_lo;
    input [31:0] data_hi;
    reg [11:0]   a_id, a_ctrl, a_lo, a_hi;
    reg          e;
    begin
      case (mb)
        2'd0:    begin a_id = ADDR_TX_ID;  a_ctrl = ADDR_TX_CTRL;  a_lo = ADDR_TX_DATA_LO;  a_hi = ADDR_TX_DATA_HI;  end
        2'd1:    begin a_id = ADDR_MB1_ID; a_ctrl = ADDR_MB1_CTRL; a_lo = ADDR_MB1_DATA_LO; a_hi = ADDR_MB1_DATA_HI; end
        default: begin a_id = ADDR_MB2_ID; a_ctrl = ADDR_MB2_CTRL; a_lo = ADDR_MB2_DATA_LO; a_hi = ADDR_MB2_DATA_HI; end
      endcase
      apb_write(node, a_id,   {3'd0, id},             4'hF, e); check_bit(e, 1'b0, "load_mb ID ok");
      apb_write(node, a_ctrl, {26'd0, dlc, rtr, ide}, 4'hF, e); check_bit(e, 1'b0, "load_mb CTRL ok");
      apb_write(node, a_lo,   data_lo,                4'hF, e); check_bit(e, 1'b0, "load_mb LO ok");
      apb_write(node, a_hi,   data_hi,                4'hF, e); check_bit(e, 1'b0, "load_mb HI ok");
    end
  endtask

  task submit_mb;
    input       node;
    input [1:0] mb;
    reg [11:0]  a_cmd;
    reg         e;
    begin
      case (mb)
        2'd0:    a_cmd = ADDR_TX_COMMAND;
        2'd1:    a_cmd = ADDR_MB1_CMD;
        default: a_cmd = ADDR_MB2_CMD;
      endcase
      apb_write(node, a_cmd, 32'd1, 4'hF, e);
      check_bit(e, 1'b0, "submit_mb CMD ok");
    end
  endtask

  task wait_mb_done;
    input         node;
    input  [1:0]  mb;
    input integer max_polls;
    output        done_ok;
    reg [31:0]    st;
    reg           e;
    integer       t;
    begin
      done_ok = 1'b0;
      for (t = 0; t < max_polls; t = t + 1) begin
        apb_read(node, ADDR_TX_MB_STATUS, st, e);
        if (st[12 + mb]) begin
          done_ok = 1'b1;
          t = max_polls;
        end
      end
    end
  endtask

  task wait_node_idle;
    input         node;
    input integer max_polls;
    reg [31:0]    st, mbst;
    reg           e;
    integer       t;
    begin
      for (t = 0; t < max_polls; t = t + 1) begin
        apb_read(node, ADDR_STATUS, st, e);
        apb_read(node, ADDR_TX_MB_STATUS, mbst, e);
        if (!st[0] && !mbst[8] && (mbst[2:0] == 3'b000) && !mbst[11])
          t = max_polls;
      end
    end
  endtask

  task wait_rx_available;
    input         node;
    input integer max_polls;
    output        rx_ok;
    reg [31:0]    st;
    reg           e;
    integer       t;
    begin
      rx_ok = 1'b0;
      for (t = 0; t < max_polls; t = t + 1) begin
        apb_read(node, ADDR_RX_STATUS, st, e);
        if (!st[8]) begin
          rx_ok = 1'b1;
          t = max_polls;
        end
      end
    end
  endtask

  task pop_and_check_rx;
    input             node;
    input  [28:0]     exp_id;
    input             exp_ide;
    input             exp_rtr;
    input  [3:0]      exp_dlc;
    input  [31:0]     exp_lo;
    input  [31:0]     exp_hi;
    output [31:0]     out_ts;
    input  [8*40-1:0] tag;
    reg [31:0]        id_v, ctrl_v, lo_v, hi_v, ts_v;
    reg               e;
    reg [63:0]        mask64, exp64, act64;
    reg               ok;
    begin
      wait_rx_available(node, 20000, ok);
      check_bit(ok, 1'b1, {tag, " RX avail"});
      out_ts = 32'd0;
      if (ok) begin
        apb_read(node, ADDR_RX_ID,        id_v,   e); check_bit(e, 1'b0, {tag, " RD ID ok"});
        apb_read(node, ADDR_RX_CTRL,      ctrl_v, e); check_bit(e, 1'b0, {tag, " RD CTRL ok"});
        apb_read(node, ADDR_RX_DATA_LO,   lo_v,   e); check_bit(e, 1'b0, {tag, " RD LO ok"});
        apb_read(node, ADDR_RX_DATA_HI,   hi_v,   e); check_bit(e, 1'b0, {tag, " RD HI ok"});
        apb_read(node, ADDR_RX_TIMESTAMP, ts_v,   e); check_bit(e, 1'b0, {tag, " RD TS ok"});
        out_ts = ts_v;

        check_eq32(id_v,   {3'd0, exp_id},                     {tag, " ID"});
        check_eq32(ctrl_v, {26'd0, exp_dlc, exp_rtr, exp_ide}, {tag, " CTRL"});

        if (!exp_rtr && (exp_dlc != 4'd0)) begin
          case (exp_dlc)
            4'd1:    mask64 = 64'h0000_0000_0000_00FF;
            4'd2:    mask64 = 64'h0000_0000_0000_FFFF;
            4'd3:    mask64 = 64'h0000_0000_00FF_FFFF;
            4'd4:    mask64 = 64'h0000_0000_FFFF_FFFF;
            4'd5:    mask64 = 64'h0000_00FF_FFFF_FFFF;
            4'd6:    mask64 = 64'h0000_FFFF_FFFF_FFFF;
            4'd7:    mask64 = 64'h00FF_FFFF_FFFF_FFFF;
            default: mask64 = 64'hFFFF_FFFF_FFFF_FFFF;
          endcase
          exp64 = {exp_hi, exp_lo} & mask64;
          act64 = {hi_v,   lo_v}   & mask64;
          check_eq32(act64[31:0],  exp64[31:0],  {tag, " DATA_LO"});
          check_eq32(act64[63:32], exp64[63:32], {tag, " DATA_HI"});
        end

        apb_write(node, ADDR_RX_COMMAND, 32'd1, 4'hF, e);
        check_bit(e, 1'b0, {tag, " RX_POP ok"});
      end
    end
  endtask

  task send_and_verify;
    input            src;
    input            dst;
    input [28:0]     id;
    input            ide;
    input            rtr;
    input [3:0]      dlc;
    input [31:0]     lo;
    input [31:0]     hi;
    input [8*40-1:0] tag;
    reg              tx_ok;
    reg [31:0]       ts_dummy;
    begin
      load_mb(src, 2'd0, id, ide, rtr, dlc, lo, hi);
      submit_mb(src, 2'd0);
      wait_mb_done(src, 2'd0, 20000, tx_ok);
      check_bit(tx_ok, 1'b1, {tag, " TX done"});
      pop_and_check_rx(dst, id, ide, rtr, dlc, lo, hi, ts_dummy, tag);
    end
  endtask

  // ------------------------------------------------------------------
  // Main Test Sequence (13 Exhaustive Suites)
  // ------------------------------------------------------------------
  reg        ok_flag, ok_flag2;
  reg [31:0] st_a, st_b, mbst_a, evt_a, evt_b, err_st_a, err_st_b, tec_a, rec_b1, rec_b2;
  integer    poll;

  initial begin
    pass_count = 0;
    fail_count = 0;

    // ================================================================
    // SUITE 1: Reset Defaults & Backdoor Register Mirror Verification
    // ================================================================
    begin_suite("SUITE 1: Reset State & Backdoor Register Mirrors");
    clk_profile = 2'd0;
    apply_reset();

    apb_read(0, ADDR_VERSION,      rdata, slverr); check_bit(slverr, 1'b0, "A VERSION err=0");  check_eq32(rdata, 32'h0100_2001, "A VERSION");
    apb_read(1, ADDR_VERSION,      rdata, slverr); check_bit(slverr, 1'b0, "B VERSION err=0");  check_eq32(rdata, 32'h0100_2001, "B VERSION");
    apb_read(0, ADDR_CONTROL,      rdata, slverr); check_eq32(rdata, 32'h0000_0000, "A CONTROL rst");
    apb_read(0, ADDR_STATUS,       rdata, slverr); check_eq32(rdata, 32'h0000_0000, "A STATUS rst");
    apb_read(0, ADDR_ERROR_STATUS, rdata, slverr); check_eq32(rdata, 32'h0000_0000, "A ERROR_STATUS rst");
    apb_read(0, ADDR_TX_STATUS,    rdata, slverr); check_eq32(rdata, 32'h0000_0000, "A TX_STATUS rst");
    apb_read(0, ADDR_RX_STATUS,    rdata, slverr); check_eq32(rdata, 32'h0000_0100, "A RX_STATUS rst (EMPTY=1)");
    apb_read(0, ADDR_TEC,          rdata, slverr); check_eq32(rdata, 32'h0000_0000, "A TEC rst");
    apb_read(0, ADDR_REC,          rdata, slverr); check_eq32(rdata, 32'h0000_0000, "A REC rst");
    apb_read(0, ADDR_EVENT_STATUS, rdata, slverr); check_eq32(rdata, 32'h0000_0000, "A EVENT_STATUS rst");
    apb_read(0, ADDR_TX_MB_STATUS, rdata, slverr); check_eq32(rdata, 32'h0000_0000, "A TX_MB_STATUS rst");

    check_eq32(dut_A.u_can_apb_slave.control_reg,      32'h0000_0000, "BD A control_reg");
    check_eq32(dut_A.u_can_apb_slave.rx_status_reg,    32'h0000_0100, "BD A rx_status_reg");
    check_eq32(dut_B.u_can_apb_slave.rx_status_reg,    32'h0000_0100, "BD B rx_status_reg");
    check_eq32(dut_A.u_can_apb_slave.status_reg,       32'h0000_0000, "BD A status_reg");
    check_eq32(dut_A.u_can_apb_slave.tx_mb_status_reg, 32'h0000_0000, "BD A tx_mb_status_reg");
    check_bit(can_tx_A, 1'b1, "can_tx_A recessive at reset");
    check_bit(can_tx_B, 1'b1, "can_tx_B recessive at reset");
    end_suite("SUITE 1");

    // ================================================================
    // SUITE 2: Exhaustive APB4 Protocol, PSTRB & PSLVERR Matrix
    // ================================================================
    begin_suite("SUITE 2: APB4 Protocol, PSTRB & PSLVERR Matrix");

    apb_read (0, 12'h0A0, rdata, slverr);          check_bit(slverr, 1'b1, "RD unmapped 0x0A0 err=1"); check_eq32(rdata, 32'd0, "RD unmapped=0");
    apb_write(0, 12'h0A0, 32'hDEAD, 4'hF, slverr); check_bit(slverr, 1'b1, "WR unmapped 0x0A0 err=1");
    apb_read (0, 12'hFFC, rdata, slverr);          check_bit(slverr, 1'b1, "RD unmapped 0xFFC err=1");
    apb_write(0, 12'h001, 32'd1, 4'hF, slverr);    check_bit(slverr, 1'b1, "WR unaligned 0x001 err=1");
    apb_read (0, 12'h012, rdata, slverr);          check_bit(slverr, 1'b1, "RD unaligned 0x012 err=1");

    apb_write(0, ADDR_VERSION, 32'hFFFF_FFFF, 4'b0000, slverr); check_bit(slverr, 1'b0, "WR RO w/ PSTRB=0 err=0");
    apb_write(0, ADDR_BRP,     32'hFFFF_FFFF, 4'b0000, slverr); check_bit(slverr, 1'b0, "WR BRP w/ PSTRB=0 err=0");
    apb_read (0, ADDR_BRP, rdata, slverr); check_eq32(rdata, 32'd0, "BRP unchanged after PSTRB=0");

    apb_write(0, ADDR_VERSION,      32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "WR VERSION RO err=1");
    apb_write(0, ADDR_STATUS,       32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "WR STATUS RO err=1");
    apb_write(0, ADDR_ERROR_STATUS, 32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "WR ERROR_STATUS RO err=1");
    apb_write(0, ADDR_TX_STATUS,    32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "WR TX_STATUS RO err=1");
    apb_write(0, ADDR_RX_STATUS,    32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "WR RX_STATUS RO err=1");
    apb_write(0, ADDR_RX_ID,        32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "WR RX_ID RO err=1");
    apb_write(0, ADDR_RX_CTRL,      32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "WR RX_CTRL RO err=1");
    apb_write(0, ADDR_RX_DATA_LO,   32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "WR RX_DATA_LO RO err=1");
    apb_write(0, ADDR_RX_DATA_HI,   32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "WR RX_DATA_HI RO err=1");
    apb_write(0, ADDR_RX_TIMESTAMP, 32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "WR RX_TIMESTAMP RO err=1");
    apb_write(0, ADDR_TEC,          32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "WR TEC RO err=1");
    apb_write(0, ADDR_REC,          32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "WR REC RO err=1");
    apb_write(0, ADDR_TX_MB_STATUS, 32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "WR TX_MB_STATUS RO err=1");

    apb_read(0, ADDR_TX_COMMAND, rdata, slverr); check_bit(slverr, 1'b0, "RD TX_COMMAND err=0"); check_eq32(rdata, 32'd0, "RD TX_COMMAND=0");
    apb_read(0, ADDR_RX_COMMAND, rdata, slverr); check_bit(slverr, 1'b0, "RD RX_COMMAND err=0"); check_eq32(rdata, 32'd0, "RD RX_COMMAND=0");
    apb_read(0, ADDR_MB1_CMD,    rdata, slverr); check_bit(slverr, 1'b0, "RD MB1_CMD err=0");    check_eq32(rdata, 32'd0, "RD MB1_CMD=0");
    apb_read(0, ADDR_MB2_CMD,    rdata, slverr); check_bit(slverr, 1'b0, "RD MB2_CMD err=0");    check_eq32(rdata, 32'd0, "RD MB2_CMD=0");

    apb_read (0, ADDR_RX_ID,        rdata, slverr); check_bit(slverr, 1'b1, "RD empty RX_ID err=1");
    apb_read (0, ADDR_RX_CTRL,      rdata, slverr); check_bit(slverr, 1'b1, "RD empty RX_CTRL err=1");
    apb_read (0, ADDR_RX_DATA_LO,   rdata, slverr); check_bit(slverr, 1'b1, "RD empty RX_DATA_LO err=1");
    apb_read (0, ADDR_RX_DATA_HI,   rdata, slverr); check_bit(slverr, 1'b1, "RD empty RX_DATA_HI err=1");
    apb_read (0, ADDR_RX_TIMESTAMP, rdata, slverr); check_bit(slverr, 1'b1, "RD empty RX_TS err=1");
    apb_write(0, ADDR_RX_COMMAND, 32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "WR empty RX_POP err=1");
    apb_write(0, ADDR_RX_COMMAND, 32'd0, 4'hF, slverr); check_bit(slverr, 1'b0, "WR empty RX_POP=0 err=0");

    apb_write(0, ADDR_CONTROL,      32'h0000_0008, 4'hF, slverr); check_bit(slverr, 1'b1, "CONTROL rsvd err=1");
    apb_write(0, ADDR_SEGMENTS,     32'h0102_0302, 4'hF, slverr); check_bit(slverr, 1'b1, "SEGMENTS rsvd err=1");
    apb_write(0, ADDR_SJW_CONTROL,  32'h0000_0011, 4'hF, slverr); check_bit(slverr, 1'b1, "SJW rsvd err=1");
    apb_write(0, ADDR_TX_ID,        32'h2000_0000, 4'hF, slverr); check_bit(slverr, 1'b1, "TX_ID rsvd err=1");
    apb_write(0, ADDR_TX_CTRL,      32'h0000_0040, 4'hF, slverr); check_bit(slverr, 1'b1, "TX_CTRL rsvd err=1");
    apb_write(0, ADDR_TX_COMMAND,   32'h0000_0002, 4'hF, slverr); check_bit(slverr, 1'b1, "TX_CMD rsvd err=1");
    apb_write(0, ADDR_RX_COMMAND,   32'h0000_0002, 4'hF, slverr); check_bit(slverr, 1'b1, "RX_CMD rsvd err=1");
    apb_write(0, ADDR_FILTER0_ID,   32'h8000_0000, 4'hF, slverr); check_bit(slverr, 1'b1, "FILTER0_ID rsvd err=1");
    apb_write(0, ADDR_FILTER0_MASK, 32'h4000_0000, 4'hF, slverr); check_bit(slverr, 1'b1, "FILTER0_MASK rsvd err=1");
    apb_write(0, ADDR_FILTER0_CTRL, 32'h0000_0004, 4'hF, slverr); check_bit(slverr, 1'b1, "FILTER0_CTRL rsvd err=1");
    apb_write(0, ADDR_EVENT_STATUS, 32'h0000_0080, 4'hF, slverr); check_bit(slverr, 1'b1, "EVENT_STATUS rsvd err=1");
    apb_write(0, ADDR_MB1_CTRL,     32'h0000_0080, 4'hF, slverr); check_bit(slverr, 1'b1, "MB1_CTRL rsvd err=1");
    apb_write(0, ADDR_MB2_ID,       32'h2000_0000, 4'hF, slverr); check_bit(slverr, 1'b1, "MB2_ID rsvd err=1");

    apb_write(0, ADDR_BRP,         32'd0,          4'hF, slverr); check_bit(slverr, 1'b1, "BRP=0 err=1");
    apb_write(0, ADDR_BRP,         32'd1025,       4'hF, slverr); check_bit(slverr, 1'b1, "BRP=1025 err=1");
    apb_write(0, ADDR_SEGMENTS,    32'h0002_0300,  4'hF, slverr); check_bit(slverr, 1'b1, "PROP=0 err=1");
    apb_write(0, ADDR_SEGMENTS,    32'h0002_0902,  4'hF, slverr); check_bit(slverr, 1'b1, "PH1=9 err=1");
    apb_write(0, ADDR_SEGMENTS,    32'h0009_0302,  4'hF, slverr); check_bit(slverr, 1'b1, "PH2=9 err=1");
    apb_write(0, ADDR_SJW_CONTROL, 32'd0,          4'hF, slverr); check_bit(slverr, 1'b1, "SJW=0 err=1");
    apb_write(0, ADDR_SJW_CONTROL, 32'd5,          4'hF, slverr); check_bit(slverr, 1'b1, "SJW=5 err=1");

    apb_write(0, ADDR_SEGMENTS, 32'h0000_0002, 4'b0001, slverr); check_bit(slverr, 1'b0, "SEG PSTRB[0] ok"); wait_cfg_sync(0);
    apb_write(0, ADDR_SEGMENTS, 32'h0000_0200, 4'b0010, slverr); check_bit(slverr, 1'b0, "SEG PSTRB[1] ok"); wait_cfg_sync(0);
    apb_write(0, ADDR_SEGMENTS, 32'h0002_0000, 4'b0100, slverr); check_bit(slverr, 1'b0, "SEG PSTRB[2] ok"); wait_cfg_sync(0);
    apb_read (0, ADDR_SEGMENTS, rdata, slverr); check_eq32(rdata, 32'h0002_0202, "SEG partial PSTRB merged");

    apb_write(0, ADDR_TX_DATA_LO, 32'h1122_3344, 4'b1111, slverr); check_bit(slverr, 1'b0, "TX_LO full ok");
    apb_write(0, ADDR_TX_DATA_LO, 32'hAABB_CCDD, 4'b0101, slverr); check_bit(slverr, 1'b0, "TX_LO partial ok");
    apb_read (0, ADDR_TX_DATA_LO, rdata, slverr); check_eq32(rdata, 32'h11BB_33DD, "TX_LO partial merged");

    cfg_write(0, ADDR_BRP,         32'd1);
    cfg_write(0, ADDR_SJW_CONTROL, 32'd1);
    apb_write(0, ADDR_CONTROL, 32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "EN w/ TQ_BIT=7 err=1");
    cfg_write(0, ADDR_SEGMENTS,    NOM_SEG);
    cfg_write(0, ADDR_SJW_CONTROL, 32'd3);
    apb_write(0, ADDR_CONTROL, 32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "EN w/ SJW>PH2 err=1");
    cfg_write(0, ADDR_SJW_CONTROL, NOM_SJW);
    apb_write(0, ADDR_CONTROL, 32'b111, 4'hF, slverr); check_bit(slverr, 1'b1, "LOOPBACK+LISTEN err=1");

    // APB4 negative checks: illegal TX_DLC > 8 must be rejected with PSLVERR=1
    apb_write(0, ADDR_TX_CTRL,    {26'd0, 4'd9,  2'b00}, 4'hF, slverr); check_bit(slverr, 1'b1, "MB0 DLC=9 err=1");
    apb_write(0, ADDR_MB1_CTRL,   {26'd0, 4'd15, 2'b00}, 4'hF, slverr); check_bit(slverr, 1'b1, "MB1 DLC=15 err=1");
    apb_write(0, ADDR_MB2_CTRL,   {26'd0, 4'd10, 2'b01}, 4'hF, slverr); check_bit(slverr, 1'b1, "MB2 DLC=10 err=1");
    apb_write(0, ADDR_TX_COMMAND, 32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "MB0 CMD while disabled err=1");
    apb_write(0, ADDR_MB1_CMD,    32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "MB1 CMD while disabled err=1");

    apb_write(0, ADDR_BRP, 32'd1, 4'hF, slverr); check_bit(slverr, 1'b0, "BRP first write ok");
    apb_write(0, ADDR_BRP, 32'd2, 4'hF, slverr); check_bit(slverr, 1'b1, "BRP back-to-back CDC busy err=1");
    wait_cfg_sync(0);
    apb_read (0, ADDR_BRP, rdata, slverr); check_eq32(rdata, 32'd1, "BRP kept first value");

    cfg_write(0, ADDR_CONTROL, 32'd1);
    apb_write(0, ADDR_BRP,          32'd2,    4'hF, slverr); check_bit(slverr, 1'b1, "BRP locked when EN=1");
    apb_write(0, ADDR_SEGMENTS,     NOM_SEG,  4'hF, slverr); check_bit(slverr, 1'b1, "SEG locked when EN=1");
    apb_write(0, ADDR_SJW_CONTROL,  32'd1,    4'hF, slverr); check_bit(slverr, 1'b1, "SJW locked when EN=1");
    apb_write(0, ADDR_FILTER0_ID,   32'd1,    4'hF, slverr); check_bit(slverr, 1'b1, "F0_ID locked when EN=1");
    apb_write(0, ADDR_FILTER0_MASK, 32'd1,    4'hF, slverr); check_bit(slverr, 1'b1, "F0_MASK locked when EN=1");
    apb_write(0, ADDR_FILTER0_CTRL, 32'd1,    4'hF, slverr); check_bit(slverr, 1'b1, "F0_CTRL locked when EN=1");
    apb_write(0, ADDR_FILTER1_ID,   32'd1,    4'hF, slverr); check_bit(slverr, 1'b1, "F1_ID locked when EN=1");
    apb_write(0, ADDR_FILTER1_MASK, 32'd1,    4'hF, slverr); check_bit(slverr, 1'b1, "F1_MASK locked when EN=1");
    apb_write(0, ADDR_FILTER1_CTRL, 32'd1,    4'hF, slverr); check_bit(slverr, 1'b1, "F1_CTRL locked when EN=1");
    end_suite("SUITE 2");

    // ================================================================
    // SUITE 3: Frame Formats, DLCs 0-8, Bit Stuffing, Remote, W1C
    // ================================================================
    begin_suite("SUITE 3: STD/EXT, DLC 0-8, Bit Stuffing, Remote & W1C");
    apply_reset();
    setup_node_nominal(0, 3'b001);
    setup_node_nominal(1, 3'b001);

    send_and_verify(0, 1, 29'h0000_0100, 1'b0, 1'b0, 4'd0, 32'h0000_0000, 32'h0000_0000, "STD DLC=0");
    send_and_verify(0, 1, 29'h0000_0101, 1'b0, 1'b0, 4'd1, 32'h0000_00A5, 32'h0000_0000, "STD DLC=1");
    send_and_verify(0, 1, 29'h0000_0103, 1'b0, 1'b0, 4'd3, 32'h0011_2233, 32'h0000_0000, "STD DLC=3");
    send_and_verify(0, 1, 29'h0000_0105, 1'b0, 1'b0, 4'd5, 32'hBBCC_DDEE, 32'h0000_00AA, "STD DLC=5");
    send_and_verify(0, 1, 29'h0000_0107, 1'b0, 1'b0, 4'd7, 32'h4455_6677, 32'h0011_2233, "STD DLC=7");
    send_and_verify(0, 1, 29'h0000_07FE, 1'b0, 1'b0, 4'd8, 32'h89AB_CDEF, 32'h0123_4567, "STD DLC=8");

    send_and_verify(0, 1, 29'h1ABC_DEF1, 1'b1, 1'b0, 4'd4, 32'hCAFE_BABE, 32'h0000_0000, "EXT DLC=4");
    send_and_verify(0, 1, 29'h0000_0000, 1'b0, 1'b0, 4'd8, 32'h0000_0000, 32'h0000_0000, "STD STUFF 0s");
    send_and_verify(0, 1, 29'h1FFF_FFFF, 1'b1, 1'b0, 4'd8, 32'hFFFF_FFFF, 32'hFFFF_FFFF, "EXT STUFF 1s");

    send_and_verify(0, 1, 29'h0000_0321, 1'b0, 1'b1, 4'd4, 32'h0000_0000, 32'h0000_0000, "STD RTR=1 DLC=4");
    send_and_verify(0, 1, 29'h1234_5678, 1'b1, 1'b1, 4'd8, 32'h0000_0000, 32'h0000_0000, "EXT RTR=1 DLC=8");

    load_mb(1, 2'd0, 29'h0000_05A5, 1'b0, 1'b0, 4'd8, 32'hFACE_FEED, 32'hDEAD_BEEF);
    submit_mb(1, 2'd0);
    wait_mb_done(1, 2'd0, 20000, ok_flag); check_bit(ok_flag, 1'b1, "B->A TX done");
    wait_rx_available(0, 20000, ok_flag);  check_bit(ok_flag, 1'b1, "B->A RX avail");
    check_eq32(dut_A.u_can_apb_slave.rx_id_reg,      32'h0000_05A5, "BD A rx_id_reg match");
    check_eq32(dut_A.u_can_apb_slave.rx_data_lo_reg, 32'hFACE_FEED, "BD A rx_data_lo_reg match");
    check_eq32(dut_A.u_can_apb_slave.rx_data_hi_reg, 32'hDEAD_BEEF, "BD A rx_data_hi_reg match");
    pop_and_check_rx(0, 29'h0000_05A5, 1'b0, 1'b0, 4'd8, 32'hFACE_FEED, 32'hDEAD_BEEF, cur_ts, "B->A");

    apb_read(0, ADDR_EVENT_STATUS, evt_a, slverr);
    check_bit(evt_a[0], 1'b1, "EVENT_STATUS TX_DONE set");
    apb_write(0, ADDR_EVENT_STATUS, 32'h0000_0001, 4'hF, slverr); check_bit(slverr, 1'b0, "EVENT_STATUS W1C ok");
    apb_read(0, ADDR_EVENT_STATUS, evt_a, slverr);
    check_bit(evt_a[0], 1'b0, "EVENT_STATUS TX_DONE cleared");
    end_suite("SUITE 3");

    // ================================================================
    // SUITE 4: Dual Acceptance Filters (F0 STD, F1 EXT, OR, Bypass)
    // ================================================================
    begin_suite("SUITE 4: Dual Acceptance Filters (STD/EXT/Mask/OR)");
    apply_reset();
    setup_node_nominal(0, 3'b001);

    cfg_write(1, ADDR_BRP,          NOM_BRP);
    cfg_write(1, ADDR_SEGMENTS,     NOM_SEG);
    cfg_write(1, ADDR_SJW_CONTROL,  NOM_SJW);
    cfg_write(1, ADDR_FILTER0_ID,   32'h0000_0120);
    cfg_write(1, ADDR_FILTER0_MASK, 32'h0000_07F0);
    cfg_write(1, ADDR_FILTER0_CTRL, 32'h0000_0001);
    cfg_write(1, ADDR_FILTER1_ID,   32'h1ABC_0000);
    cfg_write(1, ADDR_FILTER1_MASK, 32'h1FFF_0000);
    cfg_write(1, ADDR_FILTER1_CTRL, 32'h0000_0003);
    cfg_write(1, ADDR_CONTROL,      32'h0000_0001);
    repeat (4) @(posedge can_clk_A);

    send_and_verify(0, 1, 29'h0000_012A, 1'b0, 1'b0, 4'd2, 32'h0000_1234, 32'd0, "F0 STD HIT");

    load_mb(0, 2'd0, 29'h0000_0135, 1'b0, 1'b0, 4'd2, 32'h0000_9999, 32'd0);
    submit_mb(0, 2'd0);
    wait_mb_done(0, 2'd0, 20000, ok_flag); check_bit(ok_flag, 1'b1, "F0 STD MISS TX done");
    repeat (30) @(posedge pclk);
    apb_read(1, ADDR_RX_STATUS, st_b, slverr); check_bit(st_b[8], 1'b1, "F0 STD MISS rejected");

    load_mb(0, 2'd0, 29'h0000_012A, 1'b1, 1'b0, 4'd2, 32'h0000_8888, 32'd0);
    submit_mb(0, 2'd0);
    wait_mb_done(0, 2'd0, 20000, ok_flag); check_bit(ok_flag, 1'b1, "EXT wrong-IDE TX done");
    repeat (30) @(posedge pclk);
    apb_read(1, ADDR_RX_STATUS, st_b, slverr); check_bit(st_b[8], 1'b1, "EXT wrong-IDE rejected");

    send_and_verify(0, 1, 29'h1ABC_5A5A, 1'b1, 1'b0, 4'd4, 32'h1357_2468, 32'd0, "F1 EXT HIT");

    load_mb(0, 2'd0, 29'h1ABD_5A5A, 1'b1, 1'b0, 4'd4, 32'h0000_1111, 32'd0);
    submit_mb(0, 2'd0);
    wait_mb_done(0, 2'd0, 20000, ok_flag); check_bit(ok_flag, 1'b1, "F1 EXT MISS TX done");
    repeat (30) @(posedge pclk);
    apb_read(1, ADDR_RX_STATUS, st_b, slverr); check_bit(st_b[8], 1'b1, "F1 EXT MISS rejected");
    end_suite("SUITE 4");

    // ================================================================
    // SUITE 5: Multi-TX Priority Arbiter & Busy-Slot PSLVERR Guards
    // ================================================================
    begin_suite("SUITE 5: Multi-TX Priority Arbiter & Busy Guards");
    apply_reset();
    setup_node_nominal(0, 3'b001);
    setup_node_nominal(1, 3'b001);

    load_mb(0, 2'd0, 29'h0000_0300, 1'b0, 1'b0, 4'd8, 32'h0000_0300, 32'hAAA0_0000);
    load_mb(0, 2'd1, 29'h0000_0200, 1'b0, 1'b0, 4'd4, 32'h0000_0200, 32'd0);
    load_mb(0, 2'd2, 29'h0000_0100, 1'b0, 1'b0, 4'd4, 32'h0000_0100, 32'd0);

    submit_mb(0, 2'd0);
    repeat (4) @(posedge pclk);
    apb_write(0, ADDR_TX_ID,      32'h0000_0301, 4'hF, slverr); check_bit(slverr, 1'b1, "Edit active MB0 ID err=1");
    apb_write(0, ADDR_TX_DATA_LO, 32'hDEAD_BEEF, 4'hF, slverr); check_bit(slverr, 1'b1, "Edit active MB0 LO err=1");
    apb_write(0, ADDR_TX_COMMAND, 32'd1,         4'hF, slverr); check_bit(slverr, 1'b1, "Resubmit active MB0 err=1");
    apb_write(0, ADDR_CONTROL,    32'b000,       4'hF, slverr); check_bit(slverr, 1'b1, "Disable while TX busy err=1");
    apb_write(0, ADDR_CONTROL,    32'b011,       4'hF, slverr); check_bit(slverr, 1'b1, "Mode chg while TX busy err=1");

    submit_mb(0, 2'd1);
    submit_mb(0, 2'd2);
    apb_write(0, ADDR_MB1_ID,  32'h0000_0201, 4'hF, slverr); check_bit(slverr, 1'b1, "Edit pending MB1 err=1");
    apb_write(0, ADDR_MB2_CMD, 32'd1,         4'hF, slverr); check_bit(slverr, 1'b1, "Resubmit pending MB2 err=1");

    pop_and_check_rx(1, 29'h0000_0300, 1'b0, 1'b0, 4'd8, 32'h0000_0300, 32'hAAA0_0000, cur_ts, "PRIO #1 MB0");
    pop_and_check_rx(1, 29'h0000_0100, 1'b0, 1'b0, 4'd4, 32'h0000_0100, 32'd0,          cur_ts, "PRIO #2 MB2");
    pop_and_check_rx(1, 29'h0000_0200, 1'b0, 1'b0, 4'd4, 32'h0000_0200, 32'd0,          cur_ts, "PRIO #3 MB1");
    wait_node_idle(0, 4000);

    load_mb(0, 2'd0, 29'h0000_0500,        1'b0, 1'b0, 4'd8, 32'h1111_1111, 32'h2222_2222);
    load_mb(0, 2'd1, {11'h123, 18'h00001}, 1'b1, 1'b0, 4'd4, 32'hEEEE_EEEE, 32'd0);
    load_mb(0, 2'd2, 29'h0000_0123,        1'b0, 1'b1, 4'd4, 32'd0,         32'd0);
    submit_mb(0, 2'd0);
    repeat (4) @(posedge pclk);
    submit_mb(0, 2'd1);
    submit_mb(0, 2'd2);

    pop_and_check_rx(1, 29'h0000_0500,        1'b0, 1'b0, 4'd8, 32'h1111_1111, 32'h2222_2222, cur_ts, "TIE1 filler");
    pop_and_check_rx(1, 29'h0000_0123,        1'b0, 1'b1, 4'd4, 32'd0,         32'd0,         cur_ts, "TIE1 STD_RTR wins");
    pop_and_check_rx(1, {11'h123, 18'h00001}, 1'b1, 1'b0, 4'd4, 32'hEEEE_EEEE, 32'd0,         cur_ts, "TIE1 EXT_DATA 2nd");
    wait_node_idle(0, 4000);

    load_mb(0, 2'd0, 29'h0000_0501, 1'b0, 1'b0, 4'd8, 32'h3333_3333, 32'h4444_4444);
    load_mb(0, 2'd1, 29'h0000_0124, 1'b0, 1'b1, 4'd2, 32'd0,         32'd0);
    load_mb(0, 2'd2, 29'h0000_0124, 1'b0, 1'b0, 4'd2, 32'h0000_DADA, 32'd0);
    submit_mb(0, 2'd0);
    repeat (4) @(posedge pclk);
    submit_mb(0, 2'd1);
    submit_mb(0, 2'd2);

    pop_and_check_rx(1, 29'h0000_0501, 1'b0, 1'b0, 4'd8, 32'h3333_3333, 32'h4444_4444, cur_ts, "TIE2 filler");
    pop_and_check_rx(1, 29'h0000_0124, 1'b0, 1'b0, 4'd2, 32'h0000_DADA, 32'd0,         cur_ts, "TIE2 DATA wins");
    pop_and_check_rx(1, 29'h0000_0124, 1'b0, 1'b1, 4'd2, 32'd0,         32'd0,         cur_ts, "TIE2 RTR 2nd");
    wait_node_idle(0, 4000);
    end_suite("SUITE 5");

    // ================================================================
    // SUITE 6: Live Bus Arbitration Loss & Hardware Auto-Retransmission
    // ================================================================
    begin_suite("SUITE 6: Live Bus Arbitration Loss & HW Auto-Retry");
    apply_reset();
    setup_node_nominal(0, 3'b001);
    setup_node_nominal(1, 3'b001);

    load_mb(0, 2'd0, 29'h0000_0222, 1'b0, 1'b0, 4'd4, 32'hAAAA_2222, 32'd0);
    load_mb(1, 2'd0, 29'h0000_0111, 1'b0, 1'b0, 4'd4, 32'hBBBB_1111, 32'd0);

    apb_write_both(ADDR_TX_COMMAND, 32'd1, ADDR_TX_COMMAND, 32'd1, slverr, slverr2);
    check_bit(slverr,  1'b0, "ARB A submit ok");
    check_bit(slverr2, 1'b0, "ARB B submit ok");

    wait_mb_done(1, 2'd0, 20000, ok_flag); check_bit(ok_flag, 1'b1, "ARB winner B TX done");
    wait_mb_done(0, 2'd0, 20000, ok_flag); check_bit(ok_flag, 1'b1, "ARB loser A auto-retry done");

    pop_and_check_rx(0, 29'h0000_0111, 1'b0, 1'b0, 4'd4, 32'hBBBB_1111, 32'd0, cur_ts, "A RX winner 0x111");
    pop_and_check_rx(1, 29'h0000_0222, 1'b0, 1'b0, 4'd4, 32'hAAAA_2222, 32'd0, cur_ts, "B RX retried 0x222");

    apb_read(0, ADDR_TX_STATUS,    st_a,     slverr); check_bit(st_a[4], 1'b1, "A TX_ARBITRATION_LOST=1");
    apb_read(0, ADDR_TX_STATUS,    st_a,     slverr); check_bit(st_a[5], 1'b0, "A TX_ERROR=0");
    apb_read(0, ADDR_EVENT_STATUS, evt_a,    slverr); check_bit(evt_a[1], 1'b1, "A EVENT ARB_LOST=1");
    apb_read(0, ADDR_ERROR_STATUS, err_st_a, slverr);
    check_bit(err_st_a[3], 1'b1, "A LAST_ERROR_VALID=1");
    check_eq32({28'd0, err_st_a[7:4]}, 32'd6, "A LAST_ERROR_TYPE=ARB(6)");
    apb_read(0, ADDR_TEC, tec_a, slverr); check_eq32(tec_a, 32'd0, "A TEC=0 after arb loss");
    apb_read(1, ADDR_TX_STATUS, st_b, slverr); check_bit(st_b[4], 1'b0, "B TX_ARBITRATION_LOST=0");
    end_suite("SUITE 6");

    // ================================================================
    // SUITE 7: Operating Modes (LOOPBACK & LISTEN_ONLY)
    // ================================================================
    begin_suite("SUITE 7: LOOPBACK & LISTEN_ONLY Modes");
    apply_reset();

    bus_b_connected = 1'b0;
    setup_node_nominal(0, 3'b011);
    reset_monitors();

    load_mb(0, 2'd0, 29'h0000_0444, 1'b0, 1'b0, 4'd4, 32'h1234_5678, 32'd0);
    submit_mb(0, 2'd0);
    wait_mb_done(0, 2'd0, 20000, ok_flag); check_bit(ok_flag, 1'b1, "LB STD TX done");
    pop_and_check_rx(0, 29'h0000_0444, 1'b0, 1'b0, 4'd4, 32'h1234_5678, 32'd0, prev_ts, "LB STD self-RX");

    load_mb(0, 2'd1, 29'h1555_AAAA, 1'b1, 1'b0, 4'd8, 32'h55AA_55AA, 32'hAA55_AA55);
    submit_mb(0, 2'd1);
    wait_mb_done(0, 2'd1, 20000, ok_flag); check_bit(ok_flag, 1'b1, "LB EXT TX done");
    pop_and_check_rx(0, 29'h1555_AAAA, 1'b1, 1'b0, 4'd8, 32'h55AA_55AA, 32'hAA55_AA55, cur_ts, "LB EXT self-RX");
    check_cond(cur_ts > prev_ts, "LB timestamp monotonic");
    check_bit(tx_a_saw_dom, 1'b0, "LB external can_tx_A stayed recessive");

    apply_reset();
    setup_node_nominal(0, 3'b001);
    setup_node_nominal(1, 3'b101);

    apb_write(1, ADDR_TX_COMMAND, 32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "LISTEN_ONLY TX_CMD err=1");
    apb_write(1, ADDR_MB1_CMD,    32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "LISTEN_ONLY MB1_CMD err=1");

    reset_monitors();
    load_mb(0, 2'd0, 29'h0000_0666, 1'b0, 1'b0, 4'd3, 32'h00AB_CDEF, 32'd0);
    submit_mb(0, 2'd0);

    ok_flag = 1'b0;
    for (poll = 0; poll < 5000; poll = poll + 1) begin
      apb_read(0, ADDR_EVENT_STATUS, evt_a, slverr);
      if (evt_a[2]) begin
        ok_flag = 1'b1;
        poll = 5000;
      end
    end
    check_bit(ok_flag, 1'b1, "Node A sees ACK_ERROR (B silent)");
    check_bit(tx_b_saw_dom, 1'b0, "LISTEN_ONLY can_tx_B never drove 0");

    inject_ack_en = 1'b1;
    wait_mb_done(0, 2'd0, 20000, ok_flag); check_bit(ok_flag, 1'b1, "Node A completes w/ ext ACK");
    inject_ack_en = 1'b0;

    pop_and_check_rx(1, 29'h0000_0666, 1'b0, 1'b0, 4'd3, 32'h00AB_CDEF, 32'd0, cur_ts, "LISTEN_ONLY B RX");
    check_bit(tx_b_saw_dom, 1'b0, "LISTEN_ONLY can_tx_B stayed recessive on RX");
    end_suite("SUITE 7");

    // ================================================================
    // SUITE 8: RX FIFO Full, Overflow, Monotonic TS & Soft-Disable Reconfig
    // ================================================================
    begin_suite("SUITE 8: RX FIFO Full, Overflow, Timestamps & Reconfig");
    apply_reset();
    setup_node_nominal(0, 3'b001);
    setup_node_nominal(1, 3'b001);

    for (idx = 0; idx < 8; idx = idx + 1) begin
      load_mb(0, 2'd0, 29'h0000_0300 + idx, 1'b0, 1'b0, 4'd4, 32'hF1F0_0000 + idx, 32'd0);
      submit_mb(0, 2'd0);
      wait_mb_done(0, 2'd0, 20000, ok_flag);
      check_bit(ok_flag, 1'b1, "FIFO fill TX done");
    end
    repeat (40) @(posedge pclk);

    apb_read(1, ADDR_RX_STATUS, st_b, slverr);
    check_eq32({24'd0, st_b[7:0]}, 32'd8, "B FIFO_COUNT == 8");
    check_bit(st_b[8],  1'b0, "B RX_EMPTY == 0");
    check_bit(st_b[9],  1'b1, "B RX_FIFO_FULL == 1");
    check_bit(st_b[10], 1'b0, "B RX_OVERFLOW == 0 before 9th");

    load_mb(0, 2'd0, 29'h0000_0308, 1'b0, 1'b0, 4'd4, 32'hF1F0_0008, 32'd0);
    submit_mb(0, 2'd0);
    wait_mb_done(0, 2'd0, 20000, ok_flag);
    check_bit(ok_flag, 1'b1, "9th frame TX done (post-overload)");
    repeat (40) @(posedge pclk);

    apb_read(1, ADDR_RX_STATUS, st_b, slverr);
    check_bit(st_b[10], 1'b1, "B RX_STATUS.RX_OVERFLOW == 1");
    check_eq32({24'd0, st_b[7:0]}, 32'd8, "B FIFO_COUNT still 8");
    apb_read(1, ADDR_STATUS, rdata, slverr);
    check_bit(rdata[10], 1'b1, "B STATUS.RX_OVERFLOW == 1");

    prev_ts = 32'd0;
    for (idx = 0; idx < 8; idx = idx + 1) begin
      pop_and_check_rx(1, 29'h0000_0300 + idx, 1'b0, 1'b0, 4'd4, 32'hF1F0_0000 + idx, 32'd0, cur_ts, "FIFO drain");
      if (idx > 0)
        check_cond(cur_ts > prev_ts, "RX_TIMESTAMP strictly increasing");
      prev_ts = cur_ts;
    end
    repeat (4) @(posedge pclk);
    apb_read(1, ADDR_RX_STATUS, st_b, slverr);
    check_bit(st_b[8], 1'b1, "B RX_EMPTY == 1 after drain");
    check_eq32({24'd0, st_b[7:0]}, 32'd0, "B FIFO_COUNT == 0 after drain");
    apb_read(1, ADDR_RX_ID, rdata, slverr); check_bit(slverr, 1'b1, "B empty RX_ID err=1 post-drain");

    wait_node_idle(0, 4000);
    wait_node_idle(1, 4000);
    cfg_write(0, ADDR_CONTROL, 32'd0);
    cfg_write(1, ADDR_CONTROL, 32'd0);
    repeat (10) @(posedge can_clk_A);
    repeat (10) @(posedge pclk);

    apb_read(1, ADDR_RX_STATUS, st_b, slverr);
    check_bit(st_b[10], 1'b0, "B RX_OVERFLOW cleared on CAN_ENABLE=0");

    // Reconfigure to BRP=2, 10 TQ (PROP=5, PH1=2, PH2=2, SJW=1)
    cfg_write(0, ADDR_BRP,         32'd2);
    cfg_write(0, ADDR_SEGMENTS,    32'h0002_0205);
    cfg_write(0, ADDR_SJW_CONTROL, 32'd1);
    cfg_write(0, ADDR_CONTROL,     32'd1);

    cfg_write(1, ADDR_BRP,         32'd2);
    cfg_write(1, ADDR_SEGMENTS,    32'h0002_0205);
    cfg_write(1, ADDR_SJW_CONTROL, 32'd1);
    cfg_write(1, ADDR_CONTROL,     32'd1);
    repeat (6) @(posedge can_clk_A);

    send_and_verify(0, 1, 29'h0000_0777, 1'b0, 1'b0, 4'd4, 32'h5A5A_A5A5, 32'd0, "Reconfig BRP=2 10TQ");
    end_suite("SUITE 8");

    // ================================================================
    // SUITE 9: Fault Confinement (Passive -> Bus-Off -> Queue -> Recovery)
    // ================================================================
    begin_suite("SUITE 9: Error-Passive, Bus-Off, Queuing & 128x11 Recovery");
    apply_reset();
    setup_node_nominal(0, 3'b001);
    setup_node_nominal(1, 3'b001);

    bus_b_connected = 1'b0;
    load_mb(0, 2'd0, 29'h0000_0255, 1'b0, 1'b0, 4'd2, 32'h0000_FFFF, 32'd0);
    submit_mb(0, 2'd0);

    ok_flag = 1'b0;
    for (poll = 0; poll < 35000; poll = poll + 1) begin
      apb_read(0, ADDR_ERROR_STATUS, err_st_a, slverr);
      if (err_st_a[1:0] == 2'd1) begin
        ok_flag = 1'b1;
        poll = 35000;
      end
    end
    check_bit(ok_flag, 1'b1, "Node A reached ERROR_PASSIVE");
    apb_read(0, ADDR_TEC, tec_a, slverr);
    check_cond(tec_a >= 32'd128, "Node A TEC >= 128 in ERROR_PASSIVE");
    check_eq32({28'd0, err_st_a[7:4]}, 32'd5, "Node A LAST_ERROR_TYPE=ACK(5)");

    inject_bit_err_en = 1'b1;
    ok_flag = 1'b0;
    for (poll = 0; poll < 60000; poll = poll + 1) begin
      apb_read(0, ADDR_ERROR_STATUS, err_st_a, slverr);
      if (err_st_a[1:0] == 2'd2) begin
        ok_flag = 1'b1;
        poll = 60000;
      end
    end
    inject_bit_err_en = 1'b0;

    check_bit(ok_flag, 1'b1, "Node A reached BUS_OFF");
    check_bit(err_st_a[2], 1'b1, "Node A RECOVERY_ACTIVE=1 in BUS_OFF");
    apb_read(0, ADDR_TEC, tec_a, slverr);
    check_cond(tec_a >= 32'd256, "Node A TEC >= 256 in BUS_OFF");

    load_mb(0, 2'd1, 29'h0000_0190, 1'b0, 1'b0, 4'd4, 32'h0000_0190, 32'd0);
    load_mb(0, 2'd2, 29'h0000_0090, 1'b0, 1'b0, 4'd4, 32'h0000_0090, 32'd0);
    submit_mb(0, 2'd1);
    submit_mb(0, 2'd2);

    apb_read(0, ADDR_TX_MB_STATUS, mbst_a, slverr);
    check_bit(mbst_a[1], 1'b1, "MB1 queued in BUS_OFF");
    check_bit(mbst_a[2], 1'b1, "MB2 queued in BUS_OFF");

    bus_b_connected = 1'b1;
    ok_flag = 1'b0;
    for (poll = 0; poll < 70000; poll = poll + 1) begin
      apb_read(0, ADDR_ERROR_STATUS, err_st_a, slverr);
      if (err_st_a[1:0] == 2'd0) begin
        ok_flag = 1'b1;
        poll = 70000;
      end
    end
    check_bit(ok_flag, 1'b1, "Node A recovered to ERROR_ACTIVE");
    check_bit(err_st_a[2], 1'b0, "Node A RECOVERY_ACTIVE=0 post-recovery");
    apb_read(0, ADDR_TEC, tec_a, slverr); check_eq32(tec_a, 32'd0, "Node A TEC cleared post-recovery");

    pop_and_check_rx(1, 29'h0000_0255, 1'b0, 1'b0, 4'd2, 32'h0000_FFFF, 32'd0, cur_ts, "POST-BO MB0");
    pop_and_check_rx(1, 29'h0000_0090, 1'b0, 1'b0, 4'd4, 32'h0000_0090, 32'd0, cur_ts, "POST-BO MB2 prio");
    pop_and_check_rx(1, 29'h0000_0190, 1'b0, 1'b0, 4'd4, 32'h0000_0190, 32'd0, cur_ts, "POST-BO MB1 2nd");
    end_suite("SUITE 9");

    // ================================================================
    // SUITE 10: CRC/Stuff/Form Errors, REC Confinement & Passive Recovery
    // ================================================================
    begin_suite("SUITE 10: CRC/Stuff/Form Errors, REC & Passive Recovery");
    apply_reset();
    setup_node_nominal(0, 3'b001);
    setup_node_nominal(1, 3'b001);

    // 10A. One-shot CRC Error on Node B
    reset_monitors();
    inject_crc_arm = 1'b1;
    load_mb(0, 2'd0, 29'h0000_0555, 1'b0, 1'b0, 4'd4, 32'h5555_5555, 32'd0);
    submit_mb(0, 2'd0);
    wait_mb_done(0, 2'd0, 20000, ok_flag); check_bit(ok_flag, 1'b1, "CRC err auto-retry TX done");
    inject_crc_arm = 1'b0;
    pop_and_check_rx(1, 29'h0000_0555, 1'b0, 1'b0, 4'd4, 32'h5555_5555, 32'd0, cur_ts, "CRC retry RX");

    apb_read(1, ADDR_EVENT_STATUS, evt_b,    slverr); check_bit(evt_b[3], 1'b1, "B EVENT CRC_ERROR=1");
    apb_read(1, ADDR_ERROR_STATUS, err_st_b, slverr); check_eq32({28'd0, err_st_b[7:4]}, 32'd3, "B LAST_ERROR=CRC(3)");
    check_cond(rec_b_peak >= 32'd1, "B REC incremented on CRC err");
    apb_write(1, ADDR_EVENT_STATUS, 32'h0000_007F, 4'hF, slverr);

    // 10B. One-shot Stuff Error on Node B
    reset_monitors();
    inject_stuff_arm = 1'b1;
    load_mb(0, 2'd0, 29'h0000_0000, 1'b0, 1'b0, 4'd4, 32'h0000_0000, 32'd0);
    submit_mb(0, 2'd0);
    wait_mb_done(0, 2'd0, 20000, ok_flag); check_bit(ok_flag, 1'b1, "Stuff err auto-retry TX done");
    inject_stuff_arm = 1'b0;
    pop_and_check_rx(1, 29'h0000_0000, 1'b0, 1'b0, 4'd4, 32'h0000_0000, 32'd0, cur_ts, "Stuff retry RX");

    apb_read(1, ADDR_EVENT_STATUS, evt_b,    slverr); check_bit(evt_b[4], 1'b1, "B EVENT STUFF_ERROR=1");
    apb_read(1, ADDR_ERROR_STATUS, err_st_b, slverr); check_eq32({28'd0, err_st_b[7:4]}, 32'd2, "B LAST_ERROR=STUFF(2)");
    check_cond(rec_b_peak >= 32'd1, "B REC incremented on Stuff err");
    apb_write(1, ADDR_EVENT_STATUS, 32'h0000_007F, 4'hF, slverr);

    // 10C. One-shot Form Error on Node B
    reset_monitors();
    inject_form_arm = 1'b1;
    load_mb(0, 2'd0, 29'h0000_0246, 1'b0, 1'b0, 4'd2, 32'h0000_BEEF, 32'd0);
    submit_mb(0, 2'd0);
    wait_mb_done(0, 2'd0, 20000, ok_flag); check_bit(ok_flag, 1'b1, "Form err auto-retry TX done");
    inject_form_arm = 1'b0;
    pop_and_check_rx(1, 29'h0000_0246, 1'b0, 1'b0, 4'd2, 32'h0000_BEEF, 32'd0, cur_ts, "Form retry RX");

    apb_read(1, ADDR_EVENT_STATUS, evt_b,    slverr); check_bit(evt_b[5], 1'b1, "B EVENT FORM_ERROR=1");
    apb_read(1, ADDR_ERROR_STATUS, err_st_b, slverr); check_eq32({28'd0, err_st_b[7:4]}, 32'd4, "B LAST_ERROR=FORM(4)");
    check_cond(rec_b_peak >= 32'd1, "B REC incremented on Form err");

    // 10D. REC Fault Confinement -> ERROR_PASSIVE (never BUS_OFF) + Passive Flag + Bosch Rule 8
    apply_reset();
    setup_node_nominal(0, 3'b001);
    setup_node_nominal(1, 3'b001);

    rx_only_isolate_b = 1'b1;
    inject_ack_en     = 1'b1;
    inject_form_cont  = 1'b1;
    load_mb(0, 2'd0, 29'h0000_01AA, 1'b0, 1'b0, 4'd0, 32'd0, 32'd0);

    ok_flag = 1'b0;
    for (idx = 0; idx < 160; idx = idx + 1) begin
      submit_mb(0, 2'd0);
      wait_mb_done(0, 2'd0, 20000, ok_flag2);
      repeat (240) @(posedge can_clk_A); // ~20 bit times @ 12 TQ/bit
      apb_read(1, ADDR_ERROR_STATUS, err_st_b, slverr);
      if (err_st_b[1:0] == 2'd1) begin
        ok_flag = 1'b1;
        idx = 160;
      end
    end
    check_bit(ok_flag, 1'b1, "B reached ERROR_PASSIVE via REC");
    apb_read(1, ADDR_REC, rec_b1, slverr);
    check_cond(rec_b1 >= 32'd128, "B REC >= 128 in ERROR_PASSIVE");

    reset_monitors();
    for (idx = 0; idx < 5; idx = idx + 1) begin
      submit_mb(0, 2'd0);
      wait_mb_done(0, 2'd0, 20000, ok_flag2);
      repeat (240) @(posedge can_clk_A);
    end
    apb_read(1, ADDR_ERROR_STATUS, err_st_b, slverr);
    check_eq32({30'd0, err_st_b[1:0]}, 32'd1, "B stays ERROR_PASSIVE (never BUS_OFF)");
    check_bit(tx_b_saw_dom, 1'b0, "B passive error flags stayed recessive");

    inject_form_cont  = 1'b0;
    inject_ack_en     = 1'b0;
    rx_only_isolate_b = 1'b0;
    repeat (60) @(posedge can_clk_A);

    send_and_verify(0, 1, 29'h0000_01AB, 1'b0, 1'b0, 4'd2, 32'h0000_CAFE, 32'd0, "REC Rule8 #1");
    repeat (10) @(posedge pclk);
    apb_read(1, ADDR_REC,          rec_b1,   slverr);
    apb_read(1, ADDR_ERROR_STATUS, err_st_b, slverr);
    check_cond((rec_b1 >= 32'd119) && (rec_b1 <= 32'd127), "B REC jumped to 119..127 (Rule 8)");
    check_eq32({30'd0, err_st_b[1:0]}, 32'd0, "B returned to ERROR_ACTIVE");

    send_and_verify(0, 1, 29'h0000_01AC, 1'b0, 1'b0, 4'd2, 32'h0000_BABE, 32'd0, "REC Rule8 #2");
    repeat (10) @(posedge pclk);
    apb_read(1, ADDR_REC, rec_b2, slverr);
    check_eq32(rec_b2, rec_b1 - 32'd1, "B REC decremented by 1");

    // 10E. Error-Passive TX: Bosch Rule 3 Exc 1 (ACK hold), SUSPEND_TRANSMISSION & Recovery w/o Bus-Off
    apply_reset();
    setup_node_nominal(0, 3'b001);
    setup_node_nominal(1, 3'b001);

    bus_b_connected = 1'b0;
    load_mb(0, 2'd0, 29'h0000_0260, 1'b0, 1'b0, 4'd2, 32'h0000_FFFF, 32'd0);
    submit_mb(0, 2'd0);

    ok_flag = 1'b0;
    for (poll = 0; poll < 35000; poll = poll + 1) begin
      apb_read(0, ADDR_ERROR_STATUS, err_st_a, slverr);
      if (err_st_a[1:0] == 2'd1) begin
        ok_flag = 1'b1;
        poll = 35000;
      end
    end
    check_bit(ok_flag, 1'b1, "10E A reached ERROR_PASSIVE");

    repeat (4800) @(posedge can_clk_A); // 400 bit times @ 12 TQ/bit
    apb_read(0, ADDR_ERROR_STATUS, err_st_a, slverr);
    apb_read(0, ADDR_TEC,          tec_a,    slverr);
    check_eq32({30'd0, err_st_a[1:0]}, 32'd1, "Rule3 Exc1: A stays ERROR_PASSIVE on ACK");
    check_cond(tec_a < 32'd256, "Rule3 Exc1: A TEC < 256");

    inject_bit_err_en = 1'b1;
    for (poll = 0; poll < 15000; poll = poll + 1) begin
      apb_read(0, ADDR_TEC, tec_a, slverr);
      if (tec_a >= 32'd136)
        poll = 15000;
    end
    inject_bit_err_en = 1'b0;
    check_cond((tec_a >= 32'd136) && (tec_a < 32'd256), "10E A TEC nudged to 136..255");

    reset_monitors();
    bus_b_connected = 1'b1;
    wait_mb_done(0, 2'd0, 20000, ok_flag); check_bit(ok_flag, 1'b1, "10E A passive TX completed");
    pop_and_check_rx(1, 29'h0000_0260, 1'b0, 1'b0, 4'd2, 32'h0000_FFFF, 32'd0, cur_ts, "10E B RX");
    repeat (180) @(posedge can_clk_A); // 15 bit times @ 12 TQ/bit (3 intermission + 8 suspend)
    check_bit(suspend_a_seen, 1'b1, "10E A entered SUSPEND_TRANSMISSION");

    ok_flag = 1'b0;
    for (idx = 0; idx < 40; idx = idx + 1) begin
      send_and_verify(0, 1, 29'h0000_0270 + idx, 1'b0, 1'b0, 4'd1, 32'h0000_0055, 32'd0, "10E dec");
      repeat (10) @(posedge pclk);
      apb_read(0, ADDR_ERROR_STATUS, err_st_a, slverr);
      if (err_st_a[1:0] == 2'd0) begin
        ok_flag = 1'b1;
        idx = 40;
      end
    end
    check_bit(ok_flag, 1'b1, "10E A recovered ERROR_PASSIVE->ACTIVE");
    apb_read(0, ADDR_TEC, tec_a, slverr);
    check_eq32(tec_a, 32'd127, "10E A TEC == 127 on recovery");
    end_suite("SUITE 10");

    // ================================================================
    // SUITE 11: Advanced Bus Arbitration, 6-Frame Burst & Filter Corner Cases
    // ================================================================
    begin_suite("SUITE 11: ARB_PHASE_2, Tie-Breaks, 6-Frame Burst & Filters");
    apply_reset();
    setup_node_nominal(0, 3'b001);
    setup_node_nominal(1, 3'b001);

    // 11A. Live ARB_PHASE_2 collision
    load_mb(0, 2'd0, {11'h2AA, 18'h00020}, 1'b1, 1'b0, 4'd4, 32'hAAAA_0020, 32'd0);
    load_mb(1, 2'd0, {11'h2AA, 18'h00010}, 1'b1, 1'b0, 4'd4, 32'hBBBB_0010, 32'd0);
    apb_write_both(ADDR_TX_COMMAND, 32'd1, ADDR_TX_COMMAND, 32'd1, slverr, slverr2);
    check_bit(slverr, 1'b0, "11A A submit"); check_bit(slverr2, 1'b0, "11A B submit");
    wait_mb_done(1, 2'd0, 20000, ok_flag); check_bit(ok_flag, 1'b1, "11A B wins ARB_PHASE_2");
    wait_mb_done(0, 2'd0, 20000, ok_flag); check_bit(ok_flag, 1'b1, "11A A retries cleanly");
    pop_and_check_rx(0, {11'h2AA, 18'h00010}, 1'b1, 1'b0, 4'd4, 32'hBBBB_0010, 32'd0, cur_ts, "11A A RX B");
    pop_and_check_rx(1, {11'h2AA, 18'h00020}, 1'b1, 1'b0, 4'd4, 32'hAAAA_0020, 32'd0, cur_ts, "11A B RX A");
    apb_read(0, ADDR_TX_STATUS, st_a, slverr); check_bit(st_a[4], 1'b1, "11A A ARB_LOST=1");
    apb_read(1, ADDR_TX_STATUS, st_b, slverr); check_bit(st_b[4], 1'b0, "11A B ARB_LOST=0");

    // 11B. Live STD Data vs EXT Data collision
    load_mb(0, 2'd0, {11'h155, 18'h00001}, 1'b1, 1'b0, 4'd4, 32'hEEEE_0155, 32'd0);
    load_mb(1, 2'd0, 29'h0000_0155,        1'b0, 1'b0, 4'd4, 32'h57D0_0155, 32'd0);
    apb_write_both(ADDR_TX_COMMAND, 32'd1, ADDR_TX_COMMAND, 32'd1, slverr, slverr2);
    wait_mb_done(1, 2'd0, 20000, ok_flag); check_bit(ok_flag, 1'b1, "11B STD wins over EXT");
    wait_mb_done(0, 2'd0, 20000, ok_flag); check_bit(ok_flag, 1'b1, "11B EXT retries cleanly");
    pop_and_check_rx(0, 29'h0000_0155,        1'b0, 1'b0, 4'd4, 32'h57D0_0155, 32'd0, cur_ts, "11B A RX STD");
    pop_and_check_rx(1, {11'h155, 18'h00001}, 1'b1, 1'b0, 4'd4, 32'hEEEE_0155, 32'd0, cur_ts, "11B B RX EXT");
    apb_read(0, ADDR_TX_STATUS, st_a, slverr); check_bit(st_a[4], 1'b1, "11B EXT A ARB_LOST=1");
    apb_read(1, ADDR_TX_STATUS, st_b, slverr); check_bit(st_b[4], 1'b0, "11B STD B ARB_LOST=0");

    // 11C. Live STD Data vs STD Remote collision
    load_mb(0, 2'd0, 29'h0000_0166, 1'b0, 1'b1, 4'd4, 32'd0,         32'd0);
    load_mb(1, 2'd0, 29'h0000_0166, 1'b0, 1'b0, 4'd4, 32'hDA7A_0166, 32'd0);
    apb_write_both(ADDR_TX_COMMAND, 32'd1, ADDR_TX_COMMAND, 32'd1, slverr, slverr2);
    wait_mb_done(1, 2'd0, 20000, ok_flag); check_bit(ok_flag, 1'b1, "11C Data wins over RTR");
    wait_mb_done(0, 2'd0, 20000, ok_flag); check_bit(ok_flag, 1'b1, "11C RTR retries cleanly");
    pop_and_check_rx(0, 29'h0000_0166, 1'b0, 1'b0, 4'd4, 32'hDA7A_0166, 32'd0, cur_ts, "11C A RX Data");
    pop_and_check_rx(1, 29'h0000_0166, 1'b0, 1'b1, 4'd4, 32'd0,         32'd0, cur_ts, "11C B RX RTR");
    apb_read(0, ADDR_TX_STATUS, st_a, slverr); check_bit(st_a[4], 1'b1, "11C RTR A ARB_LOST=1");
    apb_read(1, ADDR_TX_STATUS, st_b, slverr); check_bit(st_b[4], 1'b0, "11C Data B ARB_LOST=0");

    // 11D. Exact-Priority Mailbox Index Tie-Break
    load_mb(0, 2'd0, 29'h0000_0502, 1'b0, 1'b0, 4'd8, 32'hAAAA_AAAA, 32'hBBBB_BBBB);
    load_mb(0, 2'd1, 29'h0000_0180, 1'b0, 1'b0, 4'd4, 32'h1111_BBBB, 32'd0);
    load_mb(0, 2'd2, 29'h0000_0180, 1'b0, 1'b0, 4'd4, 32'h2222_CCCC, 32'd0);
    submit_mb(0, 2'd0);
    repeat (4) @(posedge pclk);
    submit_mb(0, 2'd2);
    submit_mb(0, 2'd1);
    pop_and_check_rx(1, 29'h0000_0502, 1'b0, 1'b0, 4'd8, 32'hAAAA_AAAA, 32'hBBBB_BBBB, cur_ts, "11D filler");
    pop_and_check_rx(1, 29'h0000_0180, 1'b0, 1'b0, 4'd4, 32'h1111_BBBB, 32'd0,         cur_ts, "11D MB1 wins tie");
    pop_and_check_rx(1, 29'h0000_0180, 1'b0, 1'b0, 4'd4, 32'h2222_CCCC, 32'd0,         cur_ts, "11D MB2 second");
    wait_node_idle(0, 4000);

    // 11E. Full-Duplex 6-Frame Burst (All 3 Mailboxes on Both Nodes Simultaneously; covers DLC 2 & 6)
    load_mb(0, 2'd0, 29'h0000_0310,        1'b0, 1'b0, 4'd2, 32'h0000_BEEF, 32'd0);
    load_mb(0, 2'd1, 29'h0000_0210,        1'b0, 1'b0, 4'd6, 32'h5678_9ABC, 32'h0000_1234);
    load_mb(0, 2'd2, {11'h110, 18'h12345}, 1'b1, 1'b0, 4'd8, 32'hCAFE_0110, 32'hFEED_0110);

    load_mb(1, 2'd0, 29'h0000_0320,        1'b0, 1'b0, 4'd2, 32'h0000_F00D, 32'd0);
    load_mb(1, 2'd1, 29'h0000_0220,        1'b0, 1'b1, 4'd4, 32'd0,         32'd0);
    load_mb(1, 2'd2, {11'h120, 18'h23456}, 1'b1, 1'b0, 4'd4, 32'hDEAD_0120, 32'd0);

    apb_write_both(ADDR_TX_COMMAND, 32'd1, ADDR_TX_COMMAND, 32'd1, slverr, slverr2);
    apb_write_both(ADDR_MB1_CMD,    32'd1, ADDR_MB1_CMD,    32'd1, slverr, slverr2);
    apb_write_both(ADDR_MB2_CMD,    32'd1, ADDR_MB2_CMD,    32'd1, slverr, slverr2);

    wait_mb_done(0, 2'd0, 30000, ok_flag); check_bit(ok_flag, 1'b1, "11E A MB0 done");
    wait_mb_done(0, 2'd1, 30000, ok_flag); check_bit(ok_flag, 1'b1, "11E A MB1 done");
    wait_mb_done(0, 2'd2, 30000, ok_flag); check_bit(ok_flag, 1'b1, "11E A MB2 done");
    wait_mb_done(1, 2'd0, 30000, ok_flag); check_bit(ok_flag, 1'b1, "11E B MB0 done");
    wait_mb_done(1, 2'd1, 30000, ok_flag); check_bit(ok_flag, 1'b1, "11E B MB1 done");
    wait_mb_done(1, 2'd2, 30000, ok_flag); check_bit(ok_flag, 1'b1, "11E B MB2 done");

    pop_and_check_rx(1, 29'h0000_0310,        1'b0, 1'b0, 4'd2, 32'h0000_BEEF, 32'd0,         cur_ts, "11E B RX A-MB0");
    pop_and_check_rx(1, {11'h110, 18'h12345}, 1'b1, 1'b0, 4'd8, 32'hCAFE_0110, 32'hFEED_0110, cur_ts, "11E B RX A-MB2");
    pop_and_check_rx(1, 29'h0000_0210,        1'b0, 1'b0, 4'd6, 32'h5678_9ABC, 32'h0000_1234, cur_ts, "11E B RX A-MB1");

    pop_and_check_rx(0, 29'h0000_0320,        1'b0, 1'b0, 4'd2, 32'h0000_F00D, 32'd0,         cur_ts, "11E A RX B-MB0");
    pop_and_check_rx(0, {11'h120, 18'h23456}, 1'b1, 1'b0, 4'd4, 32'hDEAD_0120, 32'd0,         cur_ts, "11E A RX B-MB2");
    pop_and_check_rx(0, 29'h0000_0220,        1'b0, 1'b1, 4'd4, 32'd0,         32'd0,         cur_ts, "11E A RX B-MB1");

    apb_read(0, ADDR_TEC, rdata, slverr); check_eq32(rdata, 32'd0, "11E A TEC==0");
    apb_read(1, ADDR_TEC, rdata, slverr); check_eq32(rdata, 32'd0, "11E B TEC==0");

    // 11F. Dual Filter Overlap & Wildcard STD-Only Filter
    wait_node_idle(0, 4000);
    wait_node_idle(1, 4000);
    cfg_write(1, ADDR_CONTROL,      32'd0);
    cfg_write(1, ADDR_FILTER0_ID,   32'h0000_0200);
    cfg_write(1, ADDR_FILTER0_MASK, 32'h0000_07FF);
    cfg_write(1, ADDR_FILTER0_CTRL, 32'h0000_0001);
    cfg_write(1, ADDR_FILTER1_ID,   32'h0000_0200);
    cfg_write(1, ADDR_FILTER1_MASK, 32'h0000_07F0);
    cfg_write(1, ADDR_FILTER1_CTRL, 32'h0000_0001);
    cfg_write(1, ADDR_CONTROL,      32'd1);
    repeat (4) @(posedge can_clk_A);

    load_mb(0, 2'd0, 29'h0000_0200, 1'b0, 1'b0, 4'd2, 32'h0000_2000, 32'd0);
    submit_mb(0, 2'd0);
    wait_mb_done(0, 2'd0, 20000, ok_flag); check_bit(ok_flag, 1'b1, "11F overlap TX done");
    repeat (30) @(posedge pclk);
    apb_read(1, ADDR_RX_STATUS, st_b, slverr);
    check_eq32({24'd0, st_b[7:0]}, 32'd1, "11F overlap pushed ONCE (not 2)");
    pop_and_check_rx(1, 29'h0000_0200, 1'b0, 1'b0, 4'd2, 32'h0000_2000, 32'd0, cur_ts, "11F overlap RX");

    wait_node_idle(1, 4000);
    cfg_write(1, ADDR_CONTROL,      32'd0);
    cfg_write(1, ADDR_FILTER0_ID,   32'd0);
    cfg_write(1, ADDR_FILTER0_MASK, 32'd0);
    cfg_write(1, ADDR_FILTER0_CTRL, 32'd1);
    cfg_write(1, ADDR_FILTER1_CTRL, 32'd0);
    cfg_write(1, ADDR_CONTROL,      32'd1);
    repeat (4) @(posedge can_clk_A);

    send_and_verify(0, 1, 29'h0000_07FF, 1'b0, 1'b0, 4'd1, 32'h0000_007F, 32'd0, "11F wildcard STD hit");
    load_mb(0, 2'd0, 29'h1234_5678, 1'b1, 1'b0, 4'd1, 32'h0000_00EE, 32'd0);
    submit_mb(0, 2'd0);
    wait_mb_done(0, 2'd0, 20000, ok_flag); check_bit(ok_flag, 1'b1, "11F wildcard EXT TX done");
    repeat (30) @(posedge pclk);
    apb_read(1, ADDR_RX_STATUS, st_b, slverr); check_bit(st_b[8], 1'b1, "11F wildcard rejects EXT");
    end_suite("SUITE 11");

    // ================================================================
    // SUITE 12: Zero-Gap RX_POP, PSTRB Edge, RX-Busy Lock & Mid-Frame Reset
    // ================================================================
    begin_suite("SUITE 12: Zero-Gap RX_POP, RX-Busy Lock & Mid-Frame Reset");
    apply_reset();
    setup_node_nominal(0, 3'b001);
    setup_node_nominal(1, 3'b001);

    // 12A. Partial upper-byte PSTRB reserved-bit guard on TX_ID
    apb_write(0, ADDR_TX_ID, 32'h0000_0401, 4'b1111, slverr); check_bit(slverr, 1'b0, "12A TX_ID init ok");
    apb_write(0, ADDR_TX_ID, 32'h2000_0000, 4'b1000, slverr); check_bit(slverr, 1'b1, "12A TX_ID PSTRB[3] rsvd err=1");
    apb_write(0, ADDR_TX_ID, 32'h0000_0000, 4'b1000, slverr); check_bit(slverr, 1'b0, "12A TX_ID PSTRB[3] clean ok");
    apb_read (0, ADDR_TX_ID, rdata, slverr); check_eq32(rdata, 32'h0000_0401, "12A TX_ID lower bytes intact");

    // 12B. Zero-gap back-to-back RX_POP -> immediate RX_ID read
    load_mb(0, 2'd0, 29'h0000_0401, 1'b0, 1'b0, 4'd4, 32'h1111_1111, 32'd0);
    submit_mb(0, 2'd0);
    wait_mb_done(0, 2'd0, 20000, ok_flag); check_bit(ok_flag, 1'b1, "12B frame1 TX done");

    load_mb(0, 2'd0, 29'h0000_0402, 1'b0, 1'b0, 4'd4, 32'h2222_2222, 32'd0);
    submit_mb(0, 2'd0);
    wait_mb_done(0, 2'd0, 20000, ok_flag); check_bit(ok_flag, 1'b1, "12B frame2 TX done");
    repeat (40) @(posedge pclk);

    apb_read(1, ADDR_RX_ID, rdata, slverr); check_eq32(rdata, 32'h0000_0401, "12B head is frame1");
    apb_b2b_pop_then_read_rx_id(1, slverr, rdata, slverr2);
    check_bit(slverr,  1'b0, "12B pop1 err=0");
    check_bit(slverr2, 1'b0, "12B immediate RD frame2 err=0");
    check_eq32(rdata, 32'h0000_0402, "12B immediate RD returns frame2 (no stale lag)");

    apb_b2b_pop_then_read_rx_id(1, slverr, rdata, slverr2);
    check_bit(slverr,  1'b0, "12B pop2 err=0");
    check_bit(slverr2, 1'b1, "12B immediate RD empty err=1");
    check_eq32(rdata, 32'd0, "12B immediate RD empty returns 0");

    // 12C. CONTROL disable & mode-change rejected while Node B is RX-busy
    load_mb(0, 2'd0, 29'h0000_0455, 1'b0, 1'b0, 4'd8, 32'h1234_5678, 32'h9ABC_DEF0);
    submit_mb(0, 2'd0);
    ok_flag = 1'b0;
    for (poll = 0; poll < 5000; poll = poll + 1) begin
      apb_read(1, ADDR_STATUS, st_b, slverr);
      if (st_b[0]) begin
        ok_flag = 1'b1;
        poll = 5000;
      end
    end
    check_bit(ok_flag, 1'b1, "12C B saw RX line_busy=1");
    apb_write(1, ADDR_CONTROL, 32'b000, 4'hF, slverr); check_bit(slverr, 1'b1, "12C disable while RX busy err=1");
    apb_write(1, ADDR_CONTROL, 32'b101, 4'hF, slverr); check_bit(slverr, 1'b1, "12C mode chg while RX busy err=1");
    pop_and_check_rx(1, 29'h0000_0455, 1'b0, 1'b0, 4'd8, 32'h1234_5678, 32'h9ABC_DEF0, cur_ts, "12C B RX intact");

    // 12D. Partial W1C clear on EVENT_STATUS
    load_mb(0, 2'd0, 29'h0000_0299, 1'b0, 1'b0, 4'd2, 32'h0000_2990, 32'd0);
    load_mb(1, 2'd0, 29'h0000_0199, 1'b0, 1'b0, 4'd2, 32'h0000_1990, 32'd0);
    apb_write_both(ADDR_TX_COMMAND, 32'd1, ADDR_TX_COMMAND, 32'd1, slverr, slverr2);
    wait_mb_done(0, 2'd0, 20000, ok_flag);
    wait_mb_done(1, 2'd0, 20000, ok_flag);
    pop_and_check_rx(0, 29'h0000_0199, 1'b0, 1'b0, 4'd2, 32'h0000_1990, 32'd0, cur_ts, "12D A RX");
    pop_and_check_rx(1, 29'h0000_0299, 1'b0, 1'b0, 4'd2, 32'h0000_2990, 32'd0, cur_ts, "12D B RX");
    apb_read(0, ADDR_EVENT_STATUS, evt_a, slverr);
    check_eq32({30'd0, evt_a[1:0]}, 32'b11, "12D both TX_DONE & ARB_LOST set");
    apb_write(0, ADDR_EVENT_STATUS, 32'h0000_0002, 4'hF, slverr);
    apb_read(0, ADDR_EVENT_STATUS, evt_a, slverr);
    check_eq32({30'd0, evt_a[1:0]}, 32'b01, "12D W1C cleared ARB_LOST only");

    // 12E. Mid-Frame Async Reset & Immediate Clean Recovery
    load_mb(0, 2'd0, 29'h0000_0333, 1'b0, 1'b0, 4'd8, 32'h5555_AAAA, 32'hAAAA_5555);
    submit_mb(0, 2'd0);
    poll = 0;
    while ((dut_A.u_can_controller.frame_state != FRAME_DATA) && (poll < 5000)) begin
      @(posedge can_clk_A);
      poll = poll + 1;
    end
    check_cond(dut_A.u_can_controller.frame_state == FRAME_DATA, "12E reached mid-DATA before async reset");

    #3; // Deliberately asynchronous to both pclk and can_clk
    rst_n = 1'b0;
    #2;
    check_bit(can_tx_A, 1'b1, "12E can_tx_A recessive immediately on rst_n=0");
    check_bit(can_tx_B, 1'b1, "12E can_tx_B recessive immediately on rst_n=0");
    apply_reset();

    apb_read(0, ADDR_TX_MB_STATUS, rdata, slverr); check_eq32(rdata, 32'd0, "12E A TX_MB_STATUS=0 post-reset");
    apb_read(1, ADDR_RX_STATUS,    rdata, slverr); check_eq32(rdata, 32'h0000_0100, "12E B RX_STATUS=empty post-reset");
    setup_node_nominal(0, 3'b001);
    setup_node_nominal(1, 3'b001);
    send_and_verify(0, 1, 29'h0000_0444, 1'b0, 1'b0, 4'd4, 32'hABCD_1234, 32'd0, "12E post-reset A->B");
    send_and_verify(1, 0, 29'h0000_0445, 1'b0, 1'b0, 4'd4, 32'h4321_DCBA, 32'd0, "12E post-reset B->A");
    end_suite("SUITE 12");

    // ================================================================
    // SUITE 13: Multi-Clock CDC, Interop, Drift Resync & TQ=25 Bounds
    // ================================================================
    begin_suite("SUITE 13: Inverted CDC, 100M/8M Interop, Drift & TQ=25");

    // 13A. 10:1 Inverted Clock Ratio (pclk = 10 MHz < can_clk = 100 MHz)
    clk_profile = 2'd1;
    apply_reset();
    setup_node_custom(0, 32'd5, 32'h0004_0807, 32'd2, 3'b001); // 100M/(5*20)=1 Mbps
    setup_node_custom(1, 32'd5, 32'h0004_0807, 32'd2, 3'b001);

    load_mb(0, 2'd0, 29'h0000_0600, 1'b0, 1'b0, 4'd4, 32'hC001_0000, 32'd0);
    load_mb(0, 2'd1, 29'h0000_0601, 1'b0, 1'b0, 4'd4, 32'hC001_0001, 32'd0);
    load_mb(0, 2'd2, 29'h0000_0602, 1'b0, 1'b0, 4'd4, 32'hC001_0002, 32'd0);
    submit_mb(0, 2'd0);
    submit_mb(0, 2'd1);
    submit_mb(0, 2'd2);
    wait_mb_done(0, 2'd2, 20000, ok_flag); check_bit(ok_flag, 1'b1, "13A slow-PCLK 3-frame burst done");
    pop_and_check_rx(1, 29'h0000_0600, 1'b0, 1'b0, 4'd4, 32'hC001_0000, 32'd0, cur_ts, "13A burst #1");
    pop_and_check_rx(1, 29'h0000_0601, 1'b0, 1'b0, 4'd4, 32'hC001_0001, 32'd0, cur_ts, "13A burst #2");
    pop_and_check_rx(1, 29'h0000_0602, 1'b0, 1'b0, 4'd4, 32'hC001_0002, 32'd0, cur_ts, "13A burst #3");
    apb_read(0, ADDR_EVENT_STATUS, evt_a, slverr); check_bit(evt_a[0], 1'b1, "13A fast-to-slow TX_DONE captured");

    // 13B. Heterogeneous Node Clocks: Node A @ 100 MHz (BRP=5, 20 TQ) vs Node B @ 8 MHz (BRP=1, 8 TQ)
    clk_profile = 2'd2;
    apply_reset();
    setup_node_custom(0, 32'd5, 32'h0004_0807, 32'd2, 3'b001); // 100 MHz -> 1 Mbps (80% SP)
    setup_node_custom(1, 32'd1, 32'h0002_0302, 32'd2, 3'b001); //   8 MHz -> 1 Mbps (75% SP)

    send_and_verify(0, 1, 29'h0000_0701, 1'b0, 1'b0, 4'd8, 32'h1122_3344, 32'h5566_7788, "13B 100M->8M STD");
    send_and_verify(1, 0, 29'h1702_ABCD, 1'b1, 1'b0, 4'd8, 32'h8877_6655, 32'h4433_2211, "13B 8M->100M EXT");

    // 13C. Soft Resynchronization Under -1.5% Oscillator Drift (50.00 MHz vs 49.26 MHz)
    clk_profile = 2'd3;
    apply_reset();
    setup_node_custom(0, 32'd2, 32'h0004_0605, 32'd3, 3'b001); // 1+5+6+4 = 16 TQ, SJW=3
    setup_node_custom(1, 32'd2, 32'h0004_0605, 32'd3, 3'b001);

    send_and_verify(0, 1, 29'h0000_0710, 1'b0, 1'b0, 4'd8, 32'h8181_8181, 32'h7E7E_7E7E, "13C drift A->B");
    send_and_verify(1, 0, 29'h1711_8181, 1'b1, 1'b0, 4'd8, 32'hF00F_0FF0, 32'h0FF0_F00F, "13C drift B->A");

    // 13D. Extreme Legal Timing Bounds (TQ_BIT = 25: PROP=8, PH1=8, PH2=8, SJW=4, BRP=4)
    clk_profile = 2'd0;
    apply_reset();
    setup_node_custom(0, 32'd4, 32'h0008_0808, 32'd4, 3'b001);
    setup_node_custom(1, 32'd4, 32'h0008_0808, 32'd4, 3'b001);
    send_and_verify(0, 1, 29'h0000_0725, 1'b0, 1'b0, 4'd8, 32'h2525_2525, 32'hAAAA_5555, "13D TQ=25 SJW=4");
    end_suite("SUITE 13");

    // ================================================================
    // Final Report
    // ================================================================
    $display("\n======================================================================");
    $display("  EXHAUSTIVE TOP-LEVEL VERIFICATION COMPLETE (SUITES 1 - 13)");
    $display("  TOTAL PASS = %0d", pass_count);
    $display("  TOTAL FAIL = %0d", fail_count);
    if (fail_count == 0)
      $display("  RESULT: ALL TESTS PASSED");
    else
      $display("  RESULT: FAILURES DETECTED");
    $display("======================================================================");
    $finish;
  end
always @(posedge can_clk_B or negedge rst_n) begin
    if (!rst_n || clr_monitors)
      tx_b_saw_dom <= 1'b0;
    else if (can_tx_B === 1'b0) begin
      if (!tx_b_saw_dom && inject_form_cont)
        $display("[DBG 10D] can_tx_B=0 at t=%0t state=%0d err_st=%0d form_err=%b is_tx=%b",
                 $time,
                 dut_B.u_can_controller.frame_state,
                 dut_B.u_can_controller.error_state,
                 dut_B.u_can_controller.form_error,
                 dut_B.u_can_controller.is_transmitting);
      tx_b_saw_dom <= 1'b1;
    end
  end
endmodule
