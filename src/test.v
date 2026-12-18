`timescale 1ns/1ps

module tb_rx_datapath;

  // Frame states (matching rx_datapath)
  localparam IDLE                 = 5'd0;
  localparam SOF                  = 5'd1;
  localparam ARB_PHASE_1          = 5'd2;
  localparam ARB_PHASE_2          = 5'd3;
  localparam RX_ONLY_STD          = 5'd4;
  localparam RX_ONLY_EXT          = 5'd5;
  localparam CONTROL_STD          = 5'd6;
  localparam CONTROL_EXT          = 5'd7;
  localparam DATA                 = 5'd8;
  localparam CRC                  = 5'd9;
  localparam CRC_DELIM            = 5'd10;
  localparam ACK                  = 5'd11;
  localparam ACK_DELIM            = 5'd12;
  localparam EOF                  = 5'd13;
  localparam INTERMISSION         = 5'd14;
  localparam ERROR_FLAG           = 5'd15;
  localparam WAIT_RECESSIVE       = 5'd16;
  localparam ERR_DELIM            = 5'd17;
  localparam SUSPEND_TRANSMISSION = 5'd18;

  // DUT inputs
  reg        clk, rst_n;
  reg        bit_en;
  reg        rx_bit;
  reg        rx_valid;
  reg [4:0]  frame_state;
  reg [5:0]  bit_count;
  reg [2:0]  byte_idx;

  // DUT outputs
  wire        rx_rtr, rx_ide;
  wire [28:0] rx_identifier;
  wire [3:0]  rx_dlc;
  wire [63:0] rx_data;

  integer pass_count = 0;
  integer fail_count = 0;

  rx_datapath dut (
    .clk           (clk),
    .rst_n         (rst_n),
    .bit_en        (bit_en),
    .rx_bit        (rx_bit),
    .rx_valid      (rx_valid),
    .frame_state   (frame_state),
    .bit_count     (bit_count),
    .byte_idx      (byte_idx),
    .rx_rtr        (rx_rtr),
    .rx_ide        (rx_ide),
    .rx_identifier (rx_identifier),
    .rx_dlc        (rx_dlc),
    .rx_data       (rx_data)
  );

  // 100 MHz system clock
  initial clk = 0;
  always #5 clk = ~clk;

  task check;
    input cond;
    input [8*96-1:0] msg;
    begin
      if (cond) begin
        $display("[PASS] %0s", msg);
        pass_count = pass_count + 1;
      end else begin
        $display("[FAIL] %0s (id=%h, ide=%0b, rtr=%0b, dlc=%0d, data=%h)",
                 msg, rx_identifier, rx_ide, rx_rtr, rx_dlc, rx_data);
        fail_count = fail_count + 1;
      end
    end
  endtask

  task reset_dut;
    begin
      rst_n       = 0;
      bit_en      = 0;
      rx_bit      = 1;
      rx_valid    = 1;
      frame_state = IDLE;
      bit_count   = 0;
      byte_idx    = 0;
      repeat (3) @(posedge clk);
      #1 rst_n = 1;
      @(posedge clk);
      #1;
    end
  endtask

  task step_bit;
    input [4:0] st;
    input [5:0] bcnt;
    input [2:0] bidx;
    input       rbit;
    input       valid;
    begin
      @(negedge clk);
      frame_state = st;
      bit_count   = bcnt;
      byte_idx    = bidx;
      rx_bit      = rbit;
      rx_valid    = valid;
      bit_en      = 1;
      @(posedge clk);
      #1 bit_en = 0;
      @(posedge clk);
      #1;
    end
  endtask

  reg [10:0] std_id;
  reg [28:0] ext_id;
  reg [3:0]  exp_dlc;
  reg [63:0] exp_data;
  reg [12:0] arb1;
  reg [18:0] arb2;
  reg [7:0]  cur_byte;
  integer i, b;

  initial begin
    // =========================================================================
    // TEST 1: Standard Frame (11-bit ID, RTR=1, IDE=0, DLC=4, 4 Data Bytes)
    // =========================================================================
    $display("\n--- TEST 1: Standard Frame Reception ---");
    reset_dut();
    std_id   = 11'h5C3;             // 101_1100_0011
    exp_dlc  = 4'd4;
    exp_data = 64'hDEADBEEF_00000000;
    arb1     = {std_id, 1'b1, 1'b0}; // ID[10:0], RTR=1, IDE=0

    // SOF clears registers
    step_bit(SOF, 6'd1, 3'd0, 1'b0, 1'b1);

    // ARB_PHASE_1 / RX_ONLY_STD (13..1)
    for (i = 13; i >= 1; i = i - 1) begin
      step_bit(RX_ONLY_STD, i[5:0], 3'd0, arb1[i - 1], 1'b1);
    end
    check(rx_identifier == {std_id, 18'd0} && rx_rtr == 1'b1 && rx_ide == 1'b0,
          "Std frame: rx_identifier left-aligned to [28:18], rx_rtr=1, rx_ide=0");

    // CONTROL_STD (r0=0 ignored, DLC=4 captured)
    step_bit(CONTROL_STD, 6'd5, 3'd0, 1'b1, 1'b1); // r0 forced to 1 to verify it is ignored
    for (i = 4; i >= 1; i = i - 1) begin
      step_bit(CONTROL_STD, i[5:0], 3'd0, exp_dlc[i - 1], 1'b1);
    end
    check(rx_dlc == exp_dlc, "Std frame: CONTROL_STD captures DLC=4 and ignores r0");

    // DATA (4 bytes, MSB-first per byte, byte 0 -> [63:56])
    for (b = 0; b < 4; b = b + 1) begin
      cur_byte = exp_data[63 - (b * 8) -: 8];
      for (i = 8; i >= 1; i = i - 1) begin
        step_bit(DATA, i[5:0], b[2:0], cur_byte[i - 1], 1'b1);
      end
    end
    check(rx_data == exp_data, "Std frame: DATA captures 4 bytes MSB-first into [63:32]");

    // =========================================================================
    // TEST 2: Extended Frame (29-bit ID, SRR=1 overwritten by RTR=0, IDE=1, 8 Bytes)
    // =========================================================================
    $display("\n--- TEST 2: Extended Frame Reception (with Arbitration Loss) ---");
    reset_dut();
    ext_id   = 29'h1A5_3C9F1;
    exp_dlc  = 4'd8;
    exp_data = 64'h0123_4567_89AB_CDEF;
    arb1     = {ext_id[28:18], 1'b1, 1'b1}; // Base ID, SRR=1, IDE=1
    arb2     = {ext_id[17:0], 1'b0};        // Ext ID, RTR=0

    step_bit(SOF, 6'd1, 3'd0, 1'b0, 1'b1);

    // Split across ARB_PHASE_1 (13..8) and RX_ONLY_STD (7..1) to simulate arb loss
    for (i = 13; i >= 1; i = i - 1) begin
      step_bit((i >= 8) ? ARB_PHASE_1 : RX_ONLY_STD, i[5:0], 3'd0, arb1[i - 1], 1'b1);
    end
    check(rx_ide == 1'b1 && rx_rtr == 1'b1 && rx_identifier[28:18] == ext_id[28:18],
          "Ext frame Phase 1: captured Base ID, SRR=1, IDE=1 across arb loss");

    // ARB_PHASE_2 / RX_ONLY_EXT (19..1)
    for (i = 19; i >= 1; i = i - 1) begin
      step_bit(RX_ONLY_EXT, i[5:0], 3'd0, arb2[i - 1], 1'b1);
    end
    check(rx_identifier == ext_id && rx_rtr == 1'b0 && rx_ide == 1'b1,
          "Ext frame Phase 2: full 29-bit ID captured and RTR=0 overwrote SRR=1");

    // CONTROL_EXT (r1=1, r0=1 ignored, DLC=8)
    step_bit(CONTROL_EXT, 6'd6, 3'd0, 1'b1, 1'b1);
    step_bit(CONTROL_EXT, 6'd5, 3'd0, 1'b1, 1'b1);
    for (i = 4; i >= 1; i = i - 1) begin
      step_bit(CONTROL_EXT, i[5:0], 3'd0, exp_dlc[i - 1], 1'b1);
    end
    check(rx_dlc == 4'd8, "Ext frame: CONTROL_EXT captures DLC=8 and ignores r1/r0");

    // DATA (all 8 bytes)
    for (b = 0; b < 8; b = b + 1) begin
      cur_byte = exp_data[63 - (b * 8) -: 8];
      for (i = 8; i >= 1; i = i - 1) begin
        step_bit(DATA, i[5:0], b[2:0], cur_byte[i - 1], 1'b1);
      end
    end
    check(rx_data == exp_data, "Ext frame: all 8 DATA bytes match 0x0123456789ABCDEF");

    // =========================================================================
    // TEST 3: Stuffed Bit Ignored (rx_valid = 0) & Values Held in CRC/EOF
    // =========================================================================
    $display("\n--- TEST 3: Destuffing Mask (rx_valid=0) & Hold Behavior ---");
    // Corrupt bit 63 with rx_valid=0 -> must be ignored
    step_bit(DATA, 6'd8, 3'd0, 1'b1, 1'b0);
    check(rx_data == exp_data, "Stuffed bit (rx_valid=0) ignored without corrupting rx_data");

    // Advance through CRC/ACK/EOF -> captured fields must remain held for RX FIFO latch
    step_bit(CRC, 6'd15, 3'd0, 1'b1, 1'b1);
    step_bit(ACK, 6'd1,  3'd0, 1'b0, 1'b1);
    step_bit(EOF, 6'd7,  3'd0, 1'b1, 1'b1);
    check(rx_identifier == ext_id && rx_dlc == 4'd8 && rx_data == exp_data,
          "Captured ID/DLC/DATA held steady through CRC, ACK, and EOF");

    // =========================================================================
    // TEST 4: SOF Clears Previous Extended Frame Before New Standard Frame
    // =========================================================================
    $display("\n--- TEST 4: Clean Clear on New Frame SOF ---");
    step_bit(SOF, 6'd1, 3'd0, 1'b0, 1'b1);
    check(rx_identifier == 29'd0 && rx_ide == 1'b0 && rx_rtr == 1'b0 &&
          rx_dlc == 4'd0 && rx_data == 64'd0,
          "SOF clears all RX fields so no stale Extended ID bits linger");

    $display("\n==========================================");
    $display("SUMMARY: %0d PASSED, %0d FAILED", pass_count, fail_count);
    $display("==========================================\n");
    $finish;
  end

endmodule
