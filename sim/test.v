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

  // Frame controller states used for surgical bus fault/ACK injection
  localparam [4:0] FRAME_DATA = 5'd8;
  localparam [4:0] FRAME_ACK  = 5'd11;

  // ------------------------------------------------------------------
  // Clocks, Single Reset & APB4 Signals
  // ------------------------------------------------------------------
  reg pclk;
  reg can_clk;
  reg rst_n;

  reg  [11:0] PADDR_A,  PADDR_B;
  reg         PSEL_A,   PSEL_B;
  reg         PENABLE_A, PENABLE_B;
  reg         PWRITE_A, PWRITE_B;
  reg  [31:0] PWDATA_A, PWDATA_B;
  reg  [3:0]  PSTRB_A,  PSTRB_B;

  wire [31:0] PRDATA_A,  PRDATA_B;
  wire        PREADY_A,  PREADY_B;
  wire        PSLVERR_A, PSLVERR_B;

  wire can_tx_A, can_tx_B;

  // Bus switch & surgical fault/ACK injectors
  reg bus_b_connected;
  reg inject_ack_en;
  reg inject_bit_err_en;

  wire inject_ack_dom     = inject_ack_en     && (dut_A.u_can_controller.frame_state == FRAME_ACK);
  wire inject_bit_err_dom = inject_bit_err_en && (dut_A.u_can_controller.frame_state == FRAME_DATA)
                                              && (can_tx_A === 1'b1);
  wire bus_inject_n       = ~(inject_ack_dom | inject_bit_err_dom);

  wire can_bus  = can_tx_A & (bus_b_connected ? can_tx_B : 1'b1) & bus_inject_n;
  wire can_rx_A = can_bus;
  wire can_rx_B = bus_b_connected ? can_bus : 1'b1;

  // Asynchronous clocks: pclk = 100 MHz (10 ns), can_clk ~= 38.46 MHz (26 ns)
  initial pclk = 1'b0;
  always #5 pclk = ~pclk;

  initial can_clk = 1'b0;
  always #13 can_clk = ~can_clk;

  // ------------------------------------------------------------------
  // DUT Instantiations (2 CAN Nodes Connected via Shared Bus)
  // ------------------------------------------------------------------
  can_controller_top #(
    .FIFO_DEPTH   (8),
    .FIFO_WIDTH   (131),
    .ADDR_WIDTH   (12)
  ) dut_A (
    .pclk    (pclk),
    .can_clk (can_clk),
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
    .can_clk (can_clk),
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
  // Pin-Level Monitors (Verify Passive/Isolated Pin Behavior)
  // ------------------------------------------------------------------
  reg tx_a_saw_dom;
  reg tx_b_saw_dom;
  always @(posedge can_clk or negedge rst_n) begin
    if (!rst_n) begin
      tx_a_saw_dom <= 1'b0;
      tx_b_saw_dom <= 1'b0;
    end else begin
      if (can_tx_A === 1'b0) tx_a_saw_dom <= 1'b1;
      if (can_tx_B === 1'b0) tx_b_saw_dom <= 1'b1;
    end
  end

  // ------------------------------------------------------------------
  // Scoreboard & Shared Scratch Variables
  // ------------------------------------------------------------------
  integer pass_count;
  integer fail_count;
  integer suite_pass;
  integer suite_fail;

  reg [31:0] rdata, rdata2;
  reg        slverr, slverr2;
  reg [31:0] prev_ts, cur_ts;
  integer    idx;

  // Global simulation watchdog (50 ms)
  initial begin
    #50_000_000;
    $display("\n[FATAL] GLOBAL WATCHDOG TIMEOUT at t=%0t", $time);
    $display("PASS=%0d FAIL=%0d", pass_count, fail_count);
    $finish;
  end

  // Optional VCD dump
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

      #1; // Sample pre-commit ACCESS-phase PSLVERR cleanly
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
    input        node; // 0 = A, 1 = B
    input [11:0] addr;
    output [31:0] data;
    output       err;
    begin
      @(posedge pclk);
      if (!node) begin
        PADDR_A   <= addr;
        PWRITE_A  <= 1'b0;
        PSEL_A    <= 1'b1;
        PENABLE_A <= 1'b0;
        PSTRB_A   <= 4'b0000; // APB4: PSTRB must be 0 on reads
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

      #1; // Sample settled ACCESS-phase PRDATA & PSLVERR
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
    input [11:0] addr_a;
    input [31:0] data_a;
    input [11:0] addr_b;
    input [31:0] data_b;
    output       err_a;
    output       err_b;
    begin
      @(posedge pclk);
      PADDR_A   <= addr_a; PWDATA_A <= data_a; PWRITE_A <= 1'b1; PSEL_A <= 1'b1; PENABLE_A <= 1'b0; PSTRB_A <= 4'hF;
      PADDR_B   <= addr_b; PWDATA_B <= data_b; PWRITE_B <= 1'b1; PSEL_B <= 1'b1; PENABLE_B <= 1'b0; PSTRB_B <= 4'hF;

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

  // ------------------------------------------------------------------
  // High-Level Controller Helpers
  // ------------------------------------------------------------------
  task apply_reset;
    begin
      PADDR_A = 12'd0; PSEL_A = 1'b0; PENABLE_A = 1'b0; PWRITE_A = 1'b0; PWDATA_A = 32'd0; PSTRB_A = 4'd0;
      PADDR_B = 12'd0; PSEL_B = 1'b0; PENABLE_B = 1'b0; PWRITE_B = 1'b0; PWDATA_B = 32'd0; PSTRB_B = 4'd0;
      bus_b_connected   = 1'b1;
      inject_ack_en     = 1'b0;
      inject_bit_err_en = 1'b0;
      rst_n             = 1'b0;
      repeat (6) @(posedge can_clk);
      repeat (6) @(posedge pclk);
      rst_n             = 1'b1;
      repeat (6) @(posedge can_clk);
      repeat (10) @(posedge pclk);
    end
  endtask

  task wait_cfg_sync;
    input node;
    reg [31:0] st;
    reg        e;
    integer    t;
    begin
      // Wait 3 pclk edges so p_update -> p_update_pending -> tx_mb_status_reg[10] settles
      repeat (3) @(posedge pclk);
      t = 0;
      apb_read(node, ADDR_TX_MB_STATUS, st, e);
      while (st[10] && (t < 200)) begin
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

  // Configure fast standard timing (BRP=1, PROP=2, PH1=3, PH2=2 => 8 TQ, SJW=2), bypass filters, enable
  task setup_node_nominal;
    input       node;
    input [2:0] ctrl_val;
    begin
      cfg_write(node, ADDR_BRP,          32'd1);
      cfg_write(node, ADDR_SEGMENTS,     32'h0002_0302); // PH2=2, PH1=3, PROP=2 => 8 TQ
      cfg_write(node, ADDR_SJW_CONTROL,  32'd2);
      cfg_write(node, ADDR_FILTER0_ID,   32'd0);
      cfg_write(node, ADDR_FILTER0_MASK, 32'd0);
      cfg_write(node, ADDR_FILTER0_CTRL, 32'd0);
      cfg_write(node, ADDR_FILTER1_ID,   32'd0);
      cfg_write(node, ADDR_FILTER1_MASK, 32'd0);
      cfg_write(node, ADDR_FILTER1_CTRL, 32'd0);
      cfg_write(node, ADDR_CONTROL,      {29'd0, ctrl_val});
      repeat (4) @(posedge can_clk);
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
        2'd0: begin a_id = ADDR_TX_ID;  a_ctrl = ADDR_TX_CTRL;  a_lo = ADDR_TX_DATA_LO;  a_hi = ADDR_TX_DATA_HI;  end
        2'd1: begin a_id = ADDR_MB1_ID; a_ctrl = ADDR_MB1_CTRL; a_lo = ADDR_MB1_DATA_LO; a_hi = ADDR_MB1_DATA_HI; end
        default: begin a_id = ADDR_MB2_ID; a_ctrl = ADDR_MB2_CTRL; a_lo = ADDR_MB2_DATA_LO; a_hi = ADDR_MB2_DATA_HI; end
      endcase
      apb_write(node, a_id,   {3'd0, id},              4'hF, e); check_bit(e, 1'b0, "load_mb ID ok");
      apb_write(node, a_ctrl, {26'd0, dlc, rtr, ide},  4'hF, e); check_bit(e, 1'b0, "load_mb CTRL ok");
      apb_write(node, a_lo,   data_lo,                 4'hF, e); check_bit(e, 1'b0, "load_mb LO ok");
      apb_write(node, a_hi,   data_hi,                 4'hF, e); check_bit(e, 1'b0, "load_mb HI ok");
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
    input        node;
    input [1:0]  mb;
    input integer max_polls;
    output       done_ok;
    reg [31:0]   st;
    reg          e;
    integer      t;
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
    input        node;
    input integer max_polls;
    reg [31:0]   st, mbst;
    reg          e;
    integer      t;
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
    input        node;
    input integer max_polls;
    output       rx_ok;
    reg [31:0]   st;
    reg          e;
    integer      t;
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

  // Pop and verify RX frame (masks payload according to right-justified DLC-relative order)
  task pop_and_check_rx;
    input            node;
    input [28:0]     exp_id;
    input            exp_ide;
    input            exp_rtr;
    input [3:0]      exp_dlc;
    input [31:0]     exp_lo;
    input [31:0]     exp_hi;
    output [31:0]    out_ts;
    input [8*40-1:0] tag;
    reg [31:0]       id_v, ctrl_v, lo_v, hi_v, ts_v;
    reg              e;
    reg [63:0]       mask64, exp64, act64;
    reg              ok;
    begin
      wait_rx_available(node, 4000, ok);
      check_bit(ok, 1'b1, {tag, " RX avail"});
      out_ts = 32'd0;
      if (ok) begin
        apb_read(node, ADDR_RX_ID,        id_v,   e); check_bit(e, 1'b0, {tag, " RD ID ok"});
        apb_read(node, ADDR_RX_CTRL,      ctrl_v, e); check_bit(e, 1'b0, {tag, " RD CTRL ok"});
        apb_read(node, ADDR_RX_DATA_LO,   lo_v,   e); check_bit(e, 1'b0, {tag, " RD LO ok"});
        apb_read(node, ADDR_RX_DATA_HI,   hi_v,   e); check_bit(e, 1'b0, {tag, " RD HI ok"});
        apb_read(node, ADDR_RX_TIMESTAMP, ts_v,   e); check_bit(e, 1'b0, {tag, " RD TS ok"});
        out_ts = ts_v;

        check_eq32(id_v,   {3'd0, exp_id},                 {tag, " ID"});
        check_eq32(ctrl_v, {26'd0, exp_dlc, exp_rtr, exp_ide}, {tag, " CTRL"});

        if (!exp_rtr && (exp_dlc != 4'd0)) begin
          case (exp_dlc)
            4'd1: mask64 = 64'h0000_0000_0000_00FF;
            4'd2: mask64 = 64'h0000_0000_0000_FFFF;
            4'd3: mask64 = 64'h0000_0000_00FF_FFFF;
            4'd4: mask64 = 64'h0000_0000_FFFF_FFFF;
            4'd5: mask64 = 64'h0000_00FF_FFFF_FFFF;
            4'd6: mask64 = 64'h0000_FFFF_FFFF_FFFF;
            4'd7: mask64 = 64'h00FF_FFFF_FFFF_FFFF;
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
      wait_mb_done(src, 2'd0, 4000, tx_ok);
      check_bit(tx_ok, 1'b1, {tag, " TX done"});
      pop_and_check_rx(dst, id, ide, rtr, dlc, lo, hi, ts_dummy, tag);
    end
  endtask

  // ------------------------------------------------------------------
  // Main Test Sequence (9 Exhaustive Suites)
  // ------------------------------------------------------------------
  reg        ok_flag;
  reg [31:0] st_a, st_b, mbst_a, evt_a, err_st_a, tec_a;
  integer    poll;

  initial begin
    pass_count = 0;
    fail_count = 0;

    // ================================================================
    // SUITE 1: Reset Defaults & Backdoor Register Mirror Verification
    // ================================================================
    begin_suite("SUITE 1: Reset State & Backdoor Register Mirrors");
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

    // Backdoor direct register peek checks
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

    // 2A. Unmapped & unaligned addresses
    apb_read (0, 12'h0A0, rdata, slverr);       check_bit(slverr, 1'b1, "RD unmapped 0x0A0 err=1"); check_eq32(rdata, 32'd0, "RD unmapped=0");
    apb_write(0, 12'h0A0, 32'hDEAD, 4'hF, slverr); check_bit(slverr, 1'b1, "WR unmapped 0x0A0 err=1");
    apb_read (0, 12'hFFC, rdata, slverr);       check_bit(slverr, 1'b1, "RD unmapped 0xFFC err=1");
    apb_write(0, 12'h001, 32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "WR unaligned 0x001 err=1");
    apb_read (0, 12'h012, rdata, slverr);       check_bit(slverr, 1'b1, "RD unaligned 0x012 err=1");

    // 2B. PSTRB == 4'b0000 (must succeed with PSLVERR=0 and no write)
    apb_write(0, ADDR_VERSION, 32'hFFFF_FFFF, 4'b0000, slverr); check_bit(slverr, 1'b0, "WR RO w/ PSTRB=0 err=0");
    apb_write(0, ADDR_BRP,     32'hFFFF_FFFF, 4'b0000, slverr); check_bit(slverr, 1'b0, "WR BRP w/ PSTRB=0 err=0");
    apb_read (0, ADDR_BRP, rdata, slverr); check_eq32(rdata, 32'd0, "BRP unchanged after PSTRB=0");

    // 2C. RO register writes rejected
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

    // 2D. WO register reads (standard APB4: PSLVERR=0, PRDATA=0)
    apb_read(0, ADDR_TX_COMMAND, rdata, slverr); check_bit(slverr, 1'b0, "RD TX_COMMAND err=0"); check_eq32(rdata, 32'd0, "RD TX_COMMAND=0");
    apb_read(0, ADDR_RX_COMMAND, rdata, slverr); check_bit(slverr, 1'b0, "RD RX_COMMAND err=0"); check_eq32(rdata, 32'd0, "RD RX_COMMAND=0");
    apb_read(0, ADDR_MB1_CMD,    rdata, slverr); check_bit(slverr, 1'b0, "RD MB1_CMD err=0");    check_eq32(rdata, 32'd0, "RD MB1_CMD=0");
    apb_read(0, ADDR_MB2_CMD,    rdata, slverr); check_bit(slverr, 1'b0, "RD MB2_CMD err=0");    check_eq32(rdata, 32'd0, "RD MB2_CMD=0");

    // 2E. Empty RX FIFO read & pop errors
    apb_read (0, ADDR_RX_ID,        rdata, slverr); check_bit(slverr, 1'b1, "RD empty RX_ID err=1");
    apb_read (0, ADDR_RX_CTRL,      rdata, slverr); check_bit(slverr, 1'b1, "RD empty RX_CTRL err=1");
    apb_read (0, ADDR_RX_DATA_LO,   rdata, slverr); check_bit(slverr, 1'b1, "RD empty RX_DATA_LO err=1");
    apb_read (0, ADDR_RX_DATA_HI,   rdata, slverr); check_bit(slverr, 1'b1, "RD empty RX_DATA_HI err=1");
    apb_read (0, ADDR_RX_TIMESTAMP, rdata, slverr); check_bit(slverr, 1'b1, "RD empty RX_TS err=1");
    apb_write(0, ADDR_RX_COMMAND, 32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "WR empty RX_POP err=1");
    apb_write(0, ADDR_RX_COMMAND, 32'd0, 4'hF, slverr); check_bit(slverr, 1'b0, "WR empty RX_POP=0 err=0");

    // 2F. Reserved-bit write rejections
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

    // 2G. Timing field range checks & partial PSTRB writes
    apb_write(0, ADDR_BRP,         32'd0,          4'hF, slverr); check_bit(slverr, 1'b1, "BRP=0 err=1");
    apb_write(0, ADDR_BRP,         32'd1025,       4'hF, slverr); check_bit(slverr, 1'b1, "BRP=1025 err=1");
    apb_write(0, ADDR_SEGMENTS,    32'h0002_0300,  4'hF, slverr); check_bit(slverr, 1'b1, "PROP=0 err=1");
    apb_write(0, ADDR_SEGMENTS,    32'h0002_0902,  4'hF, slverr); check_bit(slverr, 1'b1, "PH1=9 err=1");
    apb_write(0, ADDR_SEGMENTS,    32'h0009_0302,  4'hF, slverr); check_bit(slverr, 1'b1, "PH2=9 err=1");
    apb_write(0, ADDR_SJW_CONTROL, 32'd0,          4'hF, slverr); check_bit(slverr, 1'b1, "SJW=0 err=1");
    apb_write(0, ADDR_SJW_CONTROL, 32'd5,          4'hF, slverr); check_bit(slverr, 1'b1, "SJW=5 err=1");

    // Partial byte-lane PSTRB write to SEGMENTS (one segment at a time)
    apb_write(0, ADDR_SEGMENTS, 32'h0000_0002, 4'b0001, slverr); check_bit(slverr, 1'b0, "SEG PSTRB[0] ok"); wait_cfg_sync(0);
    apb_write(0, ADDR_SEGMENTS, 32'h0000_0200, 4'b0010, slverr); check_bit(slverr, 1'b0, "SEG PSTRB[1] ok"); wait_cfg_sync(0);
    apb_write(0, ADDR_SEGMENTS, 32'h0002_0000, 4'b0100, slverr); check_bit(slverr, 1'b0, "SEG PSTRB[2] ok"); wait_cfg_sync(0);
    apb_read (0, ADDR_SEGMENTS, rdata, slverr); check_eq32(rdata, 32'h0002_0202, "SEG partial PSTRB merged");

    // Partial byte-lane PSTRB write to TX_DATA_LO
    apb_write(0, ADDR_TX_DATA_LO, 32'h1122_3344, 4'b1111, slverr); check_bit(slverr, 1'b0, "TX_LO full ok");
    apb_write(0, ADDR_TX_DATA_LO, 32'hAABB_CCDD, 4'b0101, slverr); check_bit(slverr, 1'b0, "TX_LO partial ok");
    apb_read (0, ADDR_TX_DATA_LO, rdata, slverr); check_eq32(rdata, 32'h11BB_33DD, "TX_LO partial merged");

    // 2H. Combined timing checks on CAN_ENABLE 0 -> 1
    cfg_write(0, ADDR_BRP,         32'd1);
    cfg_write(0, ADDR_SJW_CONTROL, 32'd1);
    // Currently SEGMENTS = 2+2+2 -> TQ_BIT = 7 (< 8)
    apb_write(0, ADDR_CONTROL, 32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "EN w/ TQ_BIT=7 err=1");
    // SJW > PH1 / PH2
    cfg_write(0, ADDR_SEGMENTS,    32'h0002_0302); // 8 TQ, PH1=3, PH2=2
    cfg_write(0, ADDR_SJW_CONTROL, 32'd3);         // SJW=3 > PH2=2
    apb_write(0, ADDR_CONTROL, 32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "EN w/ SJW>PH2 err=1");
    cfg_write(0, ADDR_SJW_CONTROL, 32'd2);         // Valid SJW=2 <= min(3,2)
    // Illegal LOOPBACK + LISTEN_ONLY simultaneous
    apb_write(0, ADDR_CONTROL, 32'b111, 4'hF, slverr); check_bit(slverr, 1'b1, "LOOPBACK+LISTEN err=1");

    // 2I. TX DLC > 8 & TX command while disabled
    apb_write(0, ADDR_TX_CTRL,   {26'd0, 4'd9,  2'b00}, 4'hF, slverr); check_bit(slverr, 1'b1, "MB0 DLC=9 err=1");
    apb_write(0, ADDR_MB1_CTRL,  {26'd0, 4'd15, 2'b00}, 4'hF, slverr); check_bit(slverr, 1'b1, "MB1 DLC=15 err=1");
    apb_write(0, ADDR_MB2_CTRL,  {26'd0, 4'd10, 2'b01}, 4'hF, slverr); check_bit(slverr, 1'b1, "MB2 DLC=10 err=1");
    apb_write(0, ADDR_TX_COMMAND, 32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "MB0 CMD while disabled err=1");
    apb_write(0, ADDR_MB1_CMD,    32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "MB1 CMD while disabled err=1");

    // 2J. CDC-busy back-to-back config write rejection (pclk is faster than can_clk)
    apb_write(0, ADDR_BRP, 32'd1, 4'hF, slverr); check_bit(slverr, 1'b0, "BRP first write ok");
    apb_write(0, ADDR_BRP, 32'd2, 4'hF, slverr); check_bit(slverr, 1'b1, "BRP back-to-back CDC busy err=1");
    wait_cfg_sync(0);
    apb_read (0, ADDR_BRP, rdata, slverr); check_eq32(rdata, 32'd1, "BRP kept first value");

    // 2K. Config lock while CAN_ENABLE == 1
    cfg_write(0, ADDR_CONTROL, 32'd1);
    apb_write(0, ADDR_BRP,          32'd2, 4'hF, slverr); check_bit(slverr, 1'b1, "BRP locked when EN=1");
    apb_write(0, ADDR_SEGMENTS,     32'h0002_0302, 4'hF, slverr); check_bit(slverr, 1'b1, "SEG locked when EN=1");
    apb_write(0, ADDR_SJW_CONTROL,  32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "SJW locked when EN=1");
    apb_write(0, ADDR_FILTER0_ID,   32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "F0_ID locked when EN=1");
    apb_write(0, ADDR_FILTER0_MASK, 32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "F0_MASK locked when EN=1");
    apb_write(0, ADDR_FILTER0_CTRL, 32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "F0_CTRL locked when EN=1");
    apb_write(0, ADDR_FILTER1_ID,   32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "F1_ID locked when EN=1");
    apb_write(0, ADDR_FILTER1_MASK, 32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "F1_MASK locked when EN=1");
    apb_write(0, ADDR_FILTER1_CTRL, 32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "F1_CTRL locked when EN=1");
    end_suite("SUITE 2");

    // ================================================================
    // SUITE 3: Frame Formats, DLCs 0-8, Bit Stuffing, Remote, W1C
    // ================================================================
    begin_suite("SUITE 3: STD/EXT, DLC 0-8, Bit Stuffing, Remote & W1C");
    apply_reset();
    setup_node_nominal(0, 3'b001);
    setup_node_nominal(1, 3'b001);

    // Right-justified DLC-relative payloads across STD DLCs 0, 1, 3, 5, 7, 8
    send_and_verify(0, 1, 29'h0000_0100, 1'b0, 1'b0, 4'd0, 32'h0000_0000, 32'h0000_0000, "STD DLC=0");
    send_and_verify(0, 1, 29'h0000_0101, 1'b0, 1'b0, 4'd1, 32'h0000_00A5, 32'h0000_0000, "STD DLC=1");
    send_and_verify(0, 1, 29'h0000_0103, 1'b0, 1'b0, 4'd3, 32'h0011_2233, 32'h0000_0000, "STD DLC=3");
    send_and_verify(0, 1, 29'h0000_0105, 1'b0, 1'b0, 4'd5, 32'hBBCC_DDEE, 32'h0000_00AA, "STD DLC=5");
    send_and_verify(0, 1, 29'h0000_0107, 1'b0, 1'b0, 4'd7, 32'h4455_6677, 32'h0011_2233, "STD DLC=7");
    send_and_verify(0, 1, 29'h0000_07FE, 1'b0, 1'b0, 4'd8, 32'h89AB_CDEF, 32'h0123_4567, "STD DLC=8");

    // EXT Data frames + bit-stuffing torture (all-0s and all-1s)
    send_and_verify(0, 1, 29'h1ABC_DEF1, 1'b1, 1'b0, 4'd4, 32'hCAFE_BABE, 32'h0000_0000, "EXT DLC=4");
    send_and_verify(0, 1, 29'h0000_0000, 1'b0, 1'b0, 4'd8, 32'h0000_0000, 32'h0000_0000, "STD STUFF 0s");
    send_and_verify(0, 1, 29'h1FFF_FFFF, 1'b1, 1'b0, 4'd8, 32'hFFFF_FFFF, 32'hFFFF_FFFF, "EXT STUFF 1s");

    // STD & EXT Remote frames (RTR=1)
    send_and_verify(0, 1, 29'h0000_0321, 1'b0, 1'b1, 4'd4, 32'h0000_0000, 32'h0000_0000, "STD RTR=1 DLC=4");
    send_and_verify(0, 1, 29'h1234_5678, 1'b1, 1'b1, 4'd8, 32'h0000_0000, 32'h0000_0000, "EXT RTR=1 DLC=8");

    // Reverse direction (Node B -> Node A) + backdoor mirror check before pop
    load_mb(1, 2'd0, 29'h0000_05A5, 1'b0, 1'b0, 4'd8, 32'hFACE_FEED, 32'hDEAD_BEEF);
    submit_mb(1, 2'd0);
    wait_mb_done(1, 2'd0, 4000, ok_flag); check_bit(ok_flag, 1'b1, "B->A TX done");
    wait_rx_available(0, 4000, ok_flag);  check_bit(ok_flag, 1'b1, "B->A RX avail");
    check_eq32(dut_A.u_can_apb_slave.rx_id_reg,      32'h0000_05A5, "BD A rx_id_reg match");
    check_eq32(dut_A.u_can_apb_slave.rx_data_lo_reg, 32'hFACE_FEED, "BD A rx_data_lo_reg match");
    check_eq32(dut_A.u_can_apb_slave.rx_data_hi_reg, 32'hDEAD_BEEF, "BD A rx_data_hi_reg match");
    pop_and_check_rx(0, 29'h0000_05A5, 1'b0, 1'b0, 4'd8, 32'hFACE_FEED, 32'hDEAD_BEEF, cur_ts, "B->A");

    // EVENT_STATUS W1C verification on Node A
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

    // Configure Node B: Filter 0 = STD 0x120 / mask 0x7F0 (accepts 0x120..0x12F)
    //                   Filter 1 = EXT 0x1ABC_0000 / mask 0x1FFF_0000
    cfg_write(1, ADDR_BRP,          32'd1);
    cfg_write(1, ADDR_SEGMENTS,     32'h0002_0302);
    cfg_write(1, ADDR_SJW_CONTROL,  32'd2);
    cfg_write(1, ADDR_FILTER0_ID,   32'h0000_0120);
    cfg_write(1, ADDR_FILTER0_MASK, 32'h0000_07F0);
    cfg_write(1, ADDR_FILTER0_CTRL, 32'h0000_0001); // EN=1, IDE=0 (STD)
    cfg_write(1, ADDR_FILTER1_ID,   32'h1ABC_0000);
    cfg_write(1, ADDR_FILTER1_MASK, 32'h1FFF_0000);
    cfg_write(1, ADDR_FILTER1_CTRL, 32'h0000_0003); // EN=1, IDE=1 (EXT)
    cfg_write(1, ADDR_CONTROL,      32'h0000_0001);
    repeat (4) @(posedge can_clk);

    // 1. STD match Filter 0 -> ACCEPTED
    send_and_verify(0, 1, 29'h0000_012A, 1'b0, 1'b0, 4'd2, 32'h0000_1234, 32'd0, "F0 STD HIT");

    // 2. STD miss -> REJECTED (TX still ACKed, FIFO stays empty)
    load_mb(0, 2'd0, 29'h0000_0135, 1'b0, 1'b0, 4'd2, 32'h0000_9999, 32'd0);
    submit_mb(0, 2'd0);
    wait_mb_done(0, 2'd0, 4000, ok_flag); check_bit(ok_flag, 1'b1, "F0 STD MISS TX done");
    repeat (30) @(posedge pclk);
    apb_read(1, ADDR_RX_STATUS, st_b, slverr); check_bit(st_b[8], 1'b1, "F0 STD MISS rejected");

    // 3. EXT with matching lower bits 0x12A (wrong IDE for F0, miss for F1) -> REJECTED
    load_mb(0, 2'd0, 29'h0000_012A, 1'b1, 1'b0, 4'd2, 32'h0000_8888, 32'd0);
    submit_mb(0, 2'd0);
    wait_mb_done(0, 2'd0, 4000, ok_flag); check_bit(ok_flag, 1'b1, "EXT wrong-IDE TX done");
    repeat (30) @(posedge pclk);
    apb_read(1, ADDR_RX_STATUS, st_b, slverr); check_bit(st_b[8], 1'b1, "EXT wrong-IDE rejected");

    // 4. EXT match Filter 1 -> ACCEPTED
    send_and_verify(0, 1, 29'h1ABC_5A5A, 1'b1, 1'b0, 4'd4, 32'h1357_2468, 32'd0, "F1 EXT HIT");

    // 5. EXT miss Filter 1 -> REJECTED
    load_mb(0, 2'd0, 29'h1ABD_5A5A, 1'b1, 1'b0, 4'd4, 32'h0000_1111, 32'd0);
    submit_mb(0, 2'd0);
    wait_mb_done(0, 2'd0, 4000, ok_flag); check_bit(ok_flag, 1'b1, "F1 EXT MISS TX done");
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

    // 5A. Launch MB0 (0x300, DLC=8), then while MB0 is on wire:
    //     - Verify busy-slot & busy-CONTROL PSLVERR guards
    //     - Queue MB1 (0x200) and MB2 (0x100) -> MB2 must beat MB1
    load_mb(0, 2'd0, 29'h0000_0300, 1'b0, 1'b0, 4'd8, 32'h0000_0300, 32'hAAA0_0000);
    load_mb(0, 2'd1, 29'h0000_0200, 1'b0, 1'b0, 4'd4, 32'h0000_0200, 32'd0);
    load_mb(0, 2'd2, 29'h0000_0100, 1'b0, 1'b0, 4'd4, 32'h0000_0100, 32'd0);

    submit_mb(0, 2'd0);
    // Wait until MB0 is active in flight
    repeat (4) @(posedge pclk);
    // Busy-MB0 modification & resubmit must throw PSLVERR=1
    apb_write(0, ADDR_TX_ID,      32'h0000_0301, 4'hF, slverr); check_bit(slverr, 1'b1, "Edit active MB0 ID err=1");
    apb_write(0, ADDR_TX_DATA_LO, 32'hDEAD_BEEF, 4'hF, slverr); check_bit(slverr, 1'b1, "Edit active MB0 LO err=1");
    apb_write(0, ADDR_TX_COMMAND, 32'd1,         4'hF, slverr); check_bit(slverr, 1'b1, "Resubmit active MB0 err=1");
    // Disabling or switching mode while tx_in_flight must throw PSLVERR=1
    apb_write(0, ADDR_CONTROL,    32'b000,       4'hF, slverr); check_bit(slverr, 1'b1, "Disable while TX busy err=1");
    apb_write(0, ADDR_CONTROL,    32'b011,       4'hF, slverr); check_bit(slverr, 1'b1, "Mode chg while TX busy err=1");

    // Queue lower-priority MB1 first, then higher-priority MB2
    submit_mb(0, 2'd1);
    submit_mb(0, 2'd2);
    // Pending MB1/MB2 must also reject edits & resubmits
    apb_write(0, ADDR_MB1_ID,  32'h0000_0201, 4'hF, slverr); check_bit(slverr, 1'b1, "Edit pending MB1 err=1");
    apb_write(0, ADDR_MB2_CMD, 32'd1,         4'hF, slverr); check_bit(slverr, 1'b1, "Resubmit pending MB2 err=1");

    // Verify exact arrival order at Node B: MB0 (0x300) -> MB2 (0x100) -> MB1 (0x200)
    pop_and_check_rx(1, 29'h0000_0300, 1'b0, 1'b0, 4'd8, 32'h0000_0300, 32'hAAA0_0000, cur_ts, "PRIO #1 MB0");
    pop_and_check_rx(1, 29'h0000_0100, 1'b0, 1'b0, 4'd4, 32'h0000_0100, 32'd0,          cur_ts, "PRIO #2 MB2");
    pop_and_check_rx(1, 29'h0000_0200, 1'b0, 1'b0, 4'd4, 32'h0000_0200, 32'd0,          cur_ts, "PRIO #3 MB1");
    wait_node_idle(0, 2000);

    // 5B. Exact CAN 2.0B Wire-Order Tie-Break: STD Remote (IDE=0) beats EXT Data (IDE=1) for same 11-bit Base ID
    load_mb(0, 2'd0, 29'h0000_0500, 1'b0, 1'b0, 4'd8, 32'h1111_1111, 32'h2222_2222); // filler
    load_mb(0, 2'd1, {11'h123, 18'h00001}, 1'b1, 1'b0, 4'd4, 32'hEEEE_EEEE, 32'd0);  // EXT Data base=0x123
    load_mb(0, 2'd2, 29'h0000_0123,        1'b0, 1'b1, 4'd4, 32'd0,         32'd0);  // STD Remote base=0x123
    submit_mb(0, 2'd0);
    repeat (4) @(posedge pclk);
    submit_mb(0, 2'd1);
    submit_mb(0, 2'd2);

    pop_and_check_rx(1, 29'h0000_0500,        1'b0, 1'b0, 4'd8, 32'h1111_1111, 32'h2222_2222, cur_ts, "TIE1 filler");
    pop_and_check_rx(1, 29'h0000_0123,        1'b0, 1'b1, 4'd4, 32'd0,         32'd0,         cur_ts, "TIE1 STD_RTR wins");
    pop_and_check_rx(1, {11'h123, 18'h00001}, 1'b1, 1'b0, 4'd4, 32'hEEEE_EEEE, 32'd0,         cur_ts, "TIE1 EXT_DATA 2nd");
    wait_node_idle(0, 2000);

    // 5C. Same ID: STD Data (RTR=0) beats STD Remote (RTR=1)
    load_mb(0, 2'd0, 29'h0000_0501, 1'b0, 1'b0, 4'd8, 32'h3333_3333, 32'h4444_4444); // filler
    load_mb(0, 2'd1, 29'h0000_0124, 1'b0, 1'b1, 4'd2, 32'd0,         32'd0);         // STD Remote
    load_mb(0, 2'd2, 29'h0000_0124, 1'b0, 1'b0, 4'd2, 32'h0000_DADA, 32'd0);         // STD Data
    submit_mb(0, 2'd0);
    repeat (4) @(posedge pclk);
    submit_mb(0, 2'd1);
    submit_mb(0, 2'd2);

    pop_and_check_rx(1, 29'h0000_0501, 1'b0, 1'b0, 4'd8, 32'h3333_3333, 32'h4444_4444, cur_ts, "TIE2 filler");
    pop_and_check_rx(1, 29'h0000_0124, 1'b0, 1'b0, 4'd2, 32'h0000_DADA, 32'd0,         cur_ts, "TIE2 DATA wins");
    pop_and_check_rx(1, 29'h0000_0124, 1'b0, 1'b1, 4'd2, 32'd0,         32'd0,         cur_ts, "TIE2 RTR 2nd");
    wait_node_idle(0, 2000);
    end_suite("SUITE 5");

    // ================================================================
    // SUITE 6: Live Bus Arbitration Loss & Hardware Auto-Retransmission
    // ================================================================
    begin_suite("SUITE 6: Live Bus Arbitration Loss & HW Auto-Retry");
    apply_reset();
    setup_node_nominal(0, 3'b001);
    setup_node_nominal(1, 3'b001);

    // Node A sends lower-priority 0x222, Node B sends higher-priority 0x111 simultaneously
    load_mb(0, 2'd0, 29'h0000_0222, 1'b0, 1'b0, 4'd4, 32'hAAAA_2222, 32'd0);
    load_mb(1, 2'd0, 29'h0000_0111, 1'b0, 1'b0, 4'd4, 32'hBBBB_1111, 32'd0);

    apb_write_both(ADDR_TX_COMMAND, 32'd1, ADDR_TX_COMMAND, 32'd1, slverr, slverr2);
    check_bit(slverr,  1'b0, "ARB A submit ok");
    check_bit(slverr2, 1'b0, "ARB B submit ok");

    // Node B wins first; Node A receives 0x111 AND auto-retries 0x222
    wait_mb_done(1, 2'd0, 5000, ok_flag); check_bit(ok_flag, 1'b1, "ARB winner B TX done");
    wait_mb_done(0, 2'd0, 8000, ok_flag); check_bit(ok_flag, 1'b1, "ARB loser A auto-retry done");

    pop_and_check_rx(0, 29'h0000_0111, 1'b0, 1'b0, 4'd4, 32'hBBBB_1111, 32'd0, cur_ts, "A RX winner 0x111");
    pop_and_check_rx(1, 29'h0000_0222, 1'b0, 1'b0, 4'd4, 32'hAAAA_2222, 32'd0, cur_ts, "B RX retried 0x222");

    // Verify Node A recorded arbitration loss cleanly without incrementing TEC/REC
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

    // 7A. Internal LOOPBACK on Node A with Node B disconnected
    bus_b_connected = 1'b0;
    setup_node_nominal(0, 3'b011); // CAN_ENABLE=1, LOOPBACK=1
    tx_a_saw_dom = 1'b0;

    load_mb(0, 2'd0, 29'h0000_0444, 1'b0, 1'b0, 4'd4, 32'h1234_5678, 32'd0);
    submit_mb(0, 2'd0);
    wait_mb_done(0, 2'd0, 4000, ok_flag); check_bit(ok_flag, 1'b1, "LB STD TX done");
    pop_and_check_rx(0, 29'h0000_0444, 1'b0, 1'b0, 4'd4, 32'h1234_5678, 32'd0, prev_ts, "LB STD self-RX");

    load_mb(0, 2'd1, 29'h1555_AAAA, 1'b1, 1'b0, 4'd8, 32'h55AA_55AA, 32'hAA55_AA55);
    submit_mb(0, 2'd1);
    wait_mb_done(0, 2'd1, 4000, ok_flag); check_bit(ok_flag, 1'b1, "LB EXT TX done");
    pop_and_check_rx(0, 29'h1555_AAAA, 1'b1, 1'b0, 4'd8, 32'h55AA_55AA, 32'hAA55_AA55, cur_ts, "LB EXT self-RX");
    check_cond(cur_ts > prev_ts, "LB timestamp monotonic");
    check_bit(tx_a_saw_dom, 1'b0, "LB external can_tx_A stayed recessive");

    // 7B. LISTEN_ONLY on Node B
    apply_reset();
    setup_node_nominal(0, 3'b001); // Node A: NORMAL
    setup_node_nominal(1, 3'b101); // Node B: LISTEN_ONLY

    // TX submission in LISTEN_ONLY must be rejected with PSLVERR=1
    apb_write(1, ADDR_TX_COMMAND, 32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "LISTEN_ONLY TX_CMD err=1");
    apb_write(1, ADDR_MB1_CMD,    32'd1, 4'hF, slverr); check_bit(slverr, 1'b1, "LISTEN_ONLY MB1_CMD err=1");

    tx_b_saw_dom = 1'b0;
    load_mb(0, 2'd0, 29'h0000_0666, 1'b0, 1'b0, 4'd3, 32'h00AB_CDEF, 32'd0);
    submit_mb(0, 2'd0);

    // Wait for Node A to experience ACK_ERROR because Node B in LISTEN_ONLY does not ACK
    ok_flag = 1'b0;
    for (poll = 0; poll < 3000; poll = poll + 1) begin
      apb_read(0, ADDR_EVENT_STATUS, evt_a, slverr);
      if (evt_a[2]) begin
        ok_flag = 1'b1;
        poll = 3000;
      end
    end
    check_bit(ok_flag, 1'b1, "Node A sees ACK_ERROR (B silent)");
    check_bit(tx_b_saw_dom, 1'b0, "LISTEN_ONLY can_tx_B never drove 0");

    // Now supply an external ACK pulse so Node A's auto-retry completes & Node B receives silently
    inject_ack_en = 1'b1;
    wait_mb_done(0, 2'd0, 6000, ok_flag); check_bit(ok_flag, 1'b1, "Node A completes w/ ext ACK");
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

    // Fill Node B's 8-deep RX FIFO without popping
    for (idx = 0; idx < 8; idx = idx + 1) begin
      load_mb(0, 2'd0, 29'h0000_0300 + idx, 1'b0, 1'b0, 4'd4, 32'hF1F0_0000 + idx, 32'd0);
      submit_mb(0, 2'd0);
      wait_mb_done(0, 2'd0, 4000, ok_flag);
      check_bit(ok_flag, 1'b1, "FIFO fill TX done");
    end
    repeat (40) @(posedge pclk);

    apb_read(1, ADDR_RX_STATUS, st_b, slverr);
    check_eq32({24'd0, st_b[7:0]}, 32'd8, "B FIFO_COUNT == 8");
    check_bit(st_b[8],  1'b0, "B RX_EMPTY == 0");
    check_bit(st_b[9],  1'b1, "B RX_FIFO_FULL == 1");
    check_bit(st_b[10], 1'b0, "B RX_OVERFLOW == 0 before 9th");

    // Send 9th frame -> triggers up to 2 overload frames then sticky RX_OVERFLOW
    load_mb(0, 2'd0, 29'h0000_0308, 1'b0, 1'b0, 4'd4, 32'hF1F0_0008, 32'd0);
    submit_mb(0, 2'd0);
    wait_mb_done(0, 2'd0, 8000, ok_flag);
    check_bit(ok_flag, 1'b1, "9th frame TX done (post-overload)");
    repeat (40) @(posedge pclk);

    apb_read(1, ADDR_RX_STATUS, st_b, slverr);
    check_bit(st_b[10], 1'b1, "B RX_STATUS.RX_OVERFLOW == 1");
    check_eq32({24'd0, st_b[7:0]}, 32'd8, "B FIFO_COUNT still 8");
    apb_read(1, ADDR_STATUS, rdata, slverr);
    check_bit(rdata[10], 1'b1, "B STATUS.RX_OVERFLOW == 1");

    // Drain all 8 frames and verify strict FIFO order + strictly increasing 32-bit timestamps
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

    // Soft-disable both nodes while idle -> clears core state (incl. RX_OVERFLOW), reprogram alternate timing (BRP=2, 10 TQ)
    wait_node_idle(0, 2000);
    wait_node_idle(1, 2000);
    cfg_write(0, ADDR_CONTROL, 32'd0);
    cfg_write(1, ADDR_CONTROL, 32'd0);
    repeat (10) @(posedge can_clk);
    repeat (10) @(posedge pclk);

    apb_read(1, ADDR_RX_STATUS, st_b, slverr);
    check_bit(st_b[10], 1'b0, "B RX_OVERFLOW cleared on CAN_ENABLE=0");

    cfg_write(0, ADDR_BRP,         32'd2);
    cfg_write(0, ADDR_SEGMENTS,    32'h0002_0205); // 1+5+2+2 = 10 TQ
    cfg_write(0, ADDR_SJW_CONTROL, 32'd1);
    cfg_write(0, ADDR_CONTROL,     32'd1);

    cfg_write(1, ADDR_BRP,         32'd2);
    cfg_write(1, ADDR_SEGMENTS,    32'h0002_0205);
    cfg_write(1, ADDR_SJW_CONTROL, 32'd1);
    cfg_write(1, ADDR_CONTROL,     32'd1);
    repeat (6) @(posedge can_clk);

    send_and_verify(0, 1, 29'h0000_0777, 1'b0, 1'b0, 4'd4, 32'h5A5A_A5A5, 32'd0, "Reconfig BRP=2 10TQ");
    end_suite("SUITE 8");

    // ================================================================
    // SUITE 9: Fault Confinement (Passive -> Bus-Off -> Queue -> Recovery)
    // ================================================================
    begin_suite("SUITE 9: Error-Passive, Bus-Off, Queuing & 128x11 Recovery");
    apply_reset();
    setup_node_nominal(0, 3'b001);
    setup_node_nominal(1, 3'b001);

    // 9A. Isolate Node A -> ACK_ERROR auto-retries drive TEC >= 128 (ERROR_PASSIVE)
    bus_b_connected = 1'b0;
    load_mb(0, 2'd0, 29'h0000_0255, 1'b0, 1'b0, 4'd2, 32'h0000_FFFF, 32'd0);
    submit_mb(0, 2'd0);

    ok_flag = 1'b0;
    for (poll = 0; poll < 25000; poll = poll + 1) begin
      apb_read(0, ADDR_ERROR_STATUS, err_st_a, slverr);
      if (err_st_a[1:0] == 2'd1) begin
        ok_flag = 1'b1;
        poll = 25000;
      end
    end
    check_bit(ok_flag, 1'b1, "Node A reached ERROR_PASSIVE");
    apb_read(0, ADDR_TEC, tec_a, slverr);
    check_cond(tec_a >= 32'd128, "Node A TEC >= 128 in ERROR_PASSIVE");
    check_eq32({28'd0, err_st_a[7:4]}, 32'd5, "Node A LAST_ERROR_TYPE=ACK(5)");

    // 9B. Inject surgical BIT_ERROR on recessive DATA bits -> drive TEC >= 256 (BUS_OFF)
    inject_bit_err_en = 1'b1;
    ok_flag = 1'b0;
    for (poll = 0; poll < 40000; poll = poll + 1) begin
      apb_read(0, ADDR_ERROR_STATUS, err_st_a, slverr);
      if (err_st_a[1:0] == 2'd2) begin
        ok_flag = 1'b1;
        poll = 40000;
      end
    end
    inject_bit_err_en = 1'b0;

    check_bit(ok_flag, 1'b1, "Node A reached BUS_OFF");
    check_bit(err_st_a[2], 1'b1, "Node A RECOVERY_ACTIVE=1 in BUS_OFF");
    apb_read(0, ADDR_TEC, tec_a, slverr);
    check_cond(tec_a >= 32'd256, "Node A TEC >= 256 in BUS_OFF");

    // 9C. Queue MB1 (0x190) and MB2 (0x090, higher priority) while in BUS_OFF:
    //     Must be ACCEPTED (PSLVERR=0) and held in MB_PENDING until recovery finishes
    load_mb(0, 2'd1, 29'h0000_0190, 1'b0, 1'b0, 4'd4, 32'h0000_0190, 32'd0);
    load_mb(0, 2'd2, 29'h0000_0090, 1'b0, 1'b0, 4'd4, 32'h0000_0090, 32'd0);
    submit_mb(0, 2'd1);
    submit_mb(0, 2'd2);

    apb_read(0, ADDR_TX_MB_STATUS, mbst_a, slverr);
    check_bit(mbst_a[1], 1'b1, "MB1 queued in BUS_OFF");
    check_bit(mbst_a[2], 1'b1, "MB2 queued in BUS_OFF");

    // Reconnect Node B and wait for 128 x 11 recessive-bit recovery
    bus_b_connected = 1'b1;
    ok_flag = 1'b0;
    for (poll = 0; poll < 50000; poll = poll + 1) begin
      apb_read(0, ADDR_ERROR_STATUS, err_st_a, slverr);
      if (err_st_a[1:0] == 2'd0) begin
        ok_flag = 1'b1;
        poll = 50000;
      end
    end
    check_bit(ok_flag, 1'b1, "Node A recovered to ERROR_ACTIVE");
    check_bit(err_st_a[2], 1'b0, "Node A RECOVERY_ACTIVE=0 post-recovery");
    apb_read(0, ADDR_TEC, tec_a, slverr); check_eq32(tec_a, 32'd0, "Node A TEC cleared post-recovery");

    // Active MB0 (0x255) completes first, then arbiter dispatches MB2 (0x090) before MB1 (0x190)
    pop_and_check_rx(1, 29'h0000_0255, 1'b0, 1'b0, 4'd2, 32'h0000_FFFF, 32'd0, cur_ts, "POST-BO MB0");
    pop_and_check_rx(1, 29'h0000_0090, 1'b0, 1'b0, 4'd4, 32'h0000_0090, 32'd0, cur_ts, "POST-BO MB2 prio");
    pop_and_check_rx(1, 29'h0000_0190, 1'b0, 1'b0, 4'd4, 32'h0000_0190, 32'd0, cur_ts, "POST-BO MB1 2nd");
    end_suite("SUITE 9");

    // ================================================================
    // Final Report
    // ================================================================
    $display("\n======================================================================");
    $display("  EXHAUSTIVE TOP-LEVEL VERIFICATION COMPLETE");
    $display("  TOTAL PASS = %0d", pass_count);
    $display("  TOTAL FAIL = %0d", fail_count);
    if (fail_count == 0)
      $display("  RESULT: ALL TESTS PASSED");
    else
      $display("  RESULT: FAILURES DETECTED");
    $display("======================================================================");
    $finish;
  end

endmodule
