`timescale 1ns/1ps

module tb_can_frame_controller;

  reg clk;
  reg rst_n;
  reg bit_en;

  reg        rx_bit;
  reg        sof_detected;
  reg        tx_request;
  reg        tx_rtr;
  reg        tx_ide;
  reg  [3:0] tx_dlc;

  reg        rx_request;
  reg        rx_rtr;
  reg        rx_ide;
  reg  [3:0] rx_dlc;

  reg        arbitration_loss;
  reg        error_transmitting;
  reg  [2:0] error_state;
  reg        fifo_full;

  reg        tx_stuffed;
  reg        rx_valid;

  wire       is_transmitting;
  wire       line_busy;
  wire       is_overload;
  wire       tx_done;
  wire       rx_done;
  wire [4:0] frame_state;
  wire [5:0] bit_count;
  wire [2:0] byte_idx;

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

  localparam ERROR_ACTIVE  = 3'd0;
  localparam ERROR_PASSIVE = 3'd1;
  localparam BUS_OFF       = 3'd2;

  integer errors;
  reg [4:0] saved_state;
  reg [5:0] saved_cnt;

  can_frame_controller dut (
    .clk                (clk),
    .rst_n              (rst_n),
    .bit_en             (bit_en),
    .rx_bit             (rx_bit),
    .sof_detected       (sof_detected),
    .tx_request         (tx_request),
    .tx_rtr             (tx_rtr),
    .tx_ide             (tx_ide),
    .tx_dlc             (tx_dlc),
    .rx_rtr             (rx_rtr),
    .rx_ide             (rx_ide),
    .rx_dlc             (rx_dlc),
    .arbitration_loss   (arbitration_loss),
    .error_transmitting (error_transmitting),
    .error_state        (error_state),
    .fifo_full          (fifo_full),
    .tx_stuffed         (tx_stuffed),
    .rx_valid           (rx_valid),
    .is_transmitting    (is_transmitting),
    .line_busy          (line_busy),
    .is_overload        (is_overload),
    .tx_done            (tx_done),
    .rx_done            (rx_done),
    .frame_state        (frame_state),
    .bit_count          (bit_count),
    .byte_idx           (byte_idx)
  );

  initial clk = 1'b0;
  always #5 clk = ~clk;

  task step_bit;
    input rx_val;
    begin
      @(negedge clk);
      rx_bit = rx_val;
      bit_en = 1'b1;
      @(negedge clk);
      bit_en = 1'b0;
    end
  endtask

  task step_n_bits;
    input integer n;
    input rx_val;
    integer k;
    begin
      for (k = 0; k < n; k = k + 1)
        step_bit(rx_val);
    end
  endtask

  task expect_state;
    input [4:0] exp_state;
    input [5:0] exp_cnt;
    input [255:0] msg;
    begin
      if (frame_state !== exp_state || bit_count !== exp_cnt) begin
        $display("[FAIL] %0s | Got state=%0d cnt=%0d, Expected state=%0d cnt=%0d @ %0t",
                 msg, frame_state, bit_count, exp_state, exp_cnt, $time);
        errors = errors + 1;
      end
    end
  endtask

  task reset_dut;
    begin
      rst_n              = 1'b0;
      bit_en             = 1'b0;
      rx_bit             = 1'b1;
      sof_detected       = 1'b0;
      tx_request         = 1'b0;
      tx_rtr             = 1'b0;
      tx_ide             = 1'b0;
      tx_dlc             = 4'd0;
      rx_request         = 1'b0;
      rx_rtr             = 1'b0;
      rx_ide             = 1'b0;
      rx_dlc             = 4'd0;
      arbitration_loss   = 1'b0;
      error_transmitting = 1'b0;
      error_state        = ERROR_ACTIVE;
      fifo_full          = 1'b0;
      tx_stuffed         = 1'b0;
      rx_valid           = 1'b1;
      repeat (3) @(negedge clk);
      rst_n = 1'b1;
      @(negedge clk);
    end
  endtask

  initial begin
    errors = 0;
    reset_dut();

    // =========================================================================
    // TEST 1: Standard Data Frame TX (IDE=0, RTR=0, DLC=2) + Stuff Stall
    // =========================================================================
    $display("--- TEST 1: Standard Data Frame TX (DLC=2) ---");
    tx_request = 1'b1;
    tx_ide     = 1'b0;
    tx_rtr     = 1'b0;
    tx_dlc     = 4'd2;

    step_bit(1'b0);
    expect_state(SOF, 6'd0, "T1: Enter SOF");
    if (!is_transmitting || !line_busy) begin
      $display("[FAIL] T1: is_transmitting/line_busy not asserted in SOF");
      errors = errors + 1;
    end
    tx_request = 1'b0;

    step_bit(1'b0);
    expect_state(ARB_PHASE_1, 6'd13, "T1: Enter ARB_PHASE_1");

    saved_state = frame_state;
    saved_cnt   = bit_count;
    tx_stuffed  = 1'b1;
    step_bit(1'b0);
    expect_state(saved_state, saved_cnt, "T1: tx_stuffed stall check");
    tx_stuffed  = 1'b0;

    step_n_bits(13, 1'b0);
    expect_state(CONTROL_STD, 6'd5, "T1: Enter CONTROL_STD");

    step_n_bits(5, 1'b0);
    expect_state(DATA, 6'd8, "T1: Enter DATA byte 0");
    if (byte_idx !== 3'd0) begin
      $display("[FAIL] T1: byte_idx expected 0, got %0d", byte_idx);
      errors = errors + 1;
    end

    step_n_bits(8, 1'b1);
    expect_state(DATA, 6'd8, "T1: Enter DATA byte 1");
    if (byte_idx !== 3'd1) begin
      $display("[FAIL] T1: byte_idx expected 1, got %0d", byte_idx);
      errors = errors + 1;
    end

    step_n_bits(8, 1'b0);
    expect_state(CRC, 6'd15, "T1: Enter CRC");

    step_n_bits(15, 1'b1);
    expect_state(CRC_DELIM, 6'd0, "T1: Enter CRC_DELIM");
    step_bit(1'b1);
    expect_state(ACK, 6'd0, "T1: Enter ACK");
    step_bit(1'b0);
    expect_state(ACK_DELIM, 6'd0, "T1: Enter ACK_DELIM");
    step_bit(1'b1);
    expect_state(EOF, 6'd7, "T1: Enter EOF");

    step_n_bits(6, 1'b1);
    expect_state(EOF, 6'd1, "T1: EOF bit 7");

    @(negedge clk);
    rx_bit = 1'b1;
    bit_en = 1'b1;
    @(negedge clk);
    bit_en = 1'b0;
    if (tx_done !== 1'b1) begin
      $display("[FAIL] T1: tx_done did not pulse on EOF bit 7");
      errors = errors + 1;
    end
    expect_state(INTERMISSION, 6'd3, "T1: Enter INTERMISSION");
    @(negedge clk);
    if (tx_done !== 1'b0) begin
      $display("[FAIL] T1: tx_done stayed high > 1 clock");
      errors = errors + 1;
    end

    step_n_bits(3, 1'b1);
    expect_state(IDLE, 6'd0, "T1: Return to IDLE");
    if (is_transmitting !== 1'b0) begin
      $display("[FAIL] T1: is_transmitting did not clear in IDLE");
      errors = errors + 1;
    end

    // =========================================================================
    // TEST 2: Extended Remote Frame RX (IDE=1, RTR=1, DLC=5 -> skips DATA)
    // =========================================================================
    $display("--- TEST 2: Extended Remote Frame RX ---");
    rx_dlc = 4'd5;
    rx_rtr = 1'b1;
    rx_ide = 1'b1;

    sof_detected = 1'b1;
    step_bit(1'b0);
    sof_detected = 1'b0;
    expect_state(ARB_PHASE_1, 6'd13, "T2: RX Enter ARB_PHASE_1");
    if (is_transmitting !== 1'b0) begin
      $display("[FAIL] T2: is_transmitting should be 0 on RX");
      errors = errors + 1;
    end

    rx_valid = 1'b0;
    step_bit(1'b1);
    expect_state(ARB_PHASE_1, 6'd13, "T2: rx_valid=0 stall check");
    rx_valid = 1'b1;

    step_n_bits(12, 1'b0);
    step_bit(1'b1);
    expect_state(ARB_PHASE_2, 6'd19, "T2: Enter ARB_PHASE_2");

    step_n_bits(19, 1'b0);
    expect_state(CONTROL_EXT, 6'd6, "T2: Enter CONTROL_EXT");

    step_n_bits(6, 1'b1);
    expect_state(CRC, 6'd15, "T2: Remote frame skips DATA -> CRC");

    step_n_bits(15, 1'b1);
    step_n_bits(3, 1'b1);
    expect_state(EOF, 6'd7, "T2: RX Enter EOF");

    step_n_bits(5, 1'b1);
    expect_state(EOF, 6'd2, "T2: RX EOF bit 6");
    @(negedge clk);
    rx_bit = 1'b1;
    bit_en = 1'b1;
    @(negedge clk);
    bit_en = 1'b0;
    if (rx_done !== 1'b1) begin
      $display("[FAIL] T2: rx_done did not pulse on EOF bit 6");
      errors = errors + 1;
    end
    @(negedge clk);
    if (rx_done !== 1'b0) begin
      $display("[FAIL] T2: rx_done stayed high > 1 clock");
      errors = errors + 1;
    end
    step_bit(1'b1);
    step_n_bits(3, 1'b1);
    expect_state(IDLE, 6'd0, "T2: Return to IDLE");

    // =========================================================================
    // TEST 3: Arbitration Loss in ARB_PHASE_1 -> RX_ONLY_STD
    // =========================================================================
    $display("--- TEST 3: Arbitration Loss ---");
    rx_rtr = 1'b0;
    rx_dlc = 4'd0;
    tx_request = 1'b1;
    tx_dlc     = 4'd4;
    step_bit(1'b0);
    tx_request = 1'b0;
    step_bit(1'b0);
    step_n_bits(4, 1'b0);

    arbitration_loss = 1'b1;
    step_bit(1'b0);
    arbitration_loss = 1'b0;
    expect_state(RX_ONLY_STD, 6'd8, "T3: Switch to RX_ONLY_STD");
    if (is_transmitting !== 1'b0) begin
      $display("[FAIL] T3: is_transmitting still 1 after arbitration_loss");
      errors = errors + 1;
    end

    step_n_bits(8, 1'b0);
    expect_state(CONTROL_STD, 6'd5, "T3: Enter CONTROL_STD as receiver");
    step_n_bits(5 + 15 + 3 + 7 + 3, 1'b1);
    expect_state(IDLE, 6'd0, "T3: Return to IDLE");

    // =========================================================================
    // TEST 4: Error Passive Transmitter -> SUSPEND_TRANSMISSION (8 bits)
    // =========================================================================
    $display("--- TEST 4: Error Passive SUSPEND_TRANSMISSION ---");
    error_state = ERROR_PASSIVE;
    tx_request  = 1'b1;
    tx_dlc      = 4'd0;
    step_bit(1'b0);
    tx_request  = 1'b0;
    step_bit(1'b0);
    step_n_bits(13 + 5 + 15 + 3 + 7, 1'b1);
    expect_state(INTERMISSION, 6'd3, "T4: Enter INTERMISSION as Error Passive TX");

    step_n_bits(3, 1'b1);
    expect_state(SUSPEND_TRANSMISSION, 6'd8, "T4: Enter SUSPEND_TRANSMISSION");

    step_n_bits(8, 1'b1);
    expect_state(IDLE, 6'd0, "T4: Exit SUSPEND_TRANSMISSION -> IDLE");

    // =========================================================================
    // TEST 5: Error Active & Error Passive Error Frame Handling
    // =========================================================================
    $display("--- TEST 5: Error Active & Error Passive Error Frames ---");
    error_state = ERROR_ACTIVE;
    sof_detected = 1'b1;
    step_bit(1'b0);
    sof_detected = 1'b0;

    error_transmitting = 1'b1;
    step_bit(1'b0);
    error_transmitting = 1'b0;
    expect_state(ERROR_FLAG, 6'd6, "T5a: Error Active ERROR_FLAG");

    step_n_bits(6, 1'b0);
    expect_state(WAIT_RECESSIVE, 6'd0, "T5a: Enter WAIT_RECESSIVE");

    step_n_bits(3, 1'b0);
    expect_state(WAIT_RECESSIVE, 6'd0, "T5a: Hold WAIT_RECESSIVE while rx_bit=0");
    step_bit(1'b1);
    expect_state(ERR_DELIM, 6'd8, "T5a: Exit WAIT_RECESSIVE -> ERR_DELIM");
    step_n_bits(8 + 3, 1'b1);
    expect_state(IDLE, 6'd0, "T5a: Return to IDLE");

    error_state = ERROR_PASSIVE;
    sof_detected = 1'b1;
    step_bit(1'b0);
    sof_detected = 1'b0;

    error_transmitting = 1'b1;
    step_bit(1'b0);
    error_transmitting = 1'b0;
    expect_state(ERROR_FLAG, 6'd6, "T5b: Error Passive ERROR_FLAG");

    step_n_bits(2, 1'b0);
    step_bit(1'b1);
    expect_state(ERROR_FLAG, 6'd5, "T5b: Polarity flip reloads ERROR_FLAG to 5");
    step_n_bits(5, 1'b1);
    expect_state(ERR_DELIM, 6'd8, "T5b: 6 equal-polarity bits -> ERR_DELIM directly");
    step_n_bits(8 + 3, 1'b1);
    expect_state(IDLE, 6'd0, "T5b: Return to IDLE");

    // =========================================================================
    // TEST 6: Overload Frame Cap (Max 2 Consecutive on fifo_full)
    // =========================================================================
    $display("--- TEST 6: Overload Frame Max-2 Cap ---");
    error_state  = ERROR_ACTIVE;
    rx_dlc       = 4'd0;
    rx_rtr       = 1'b0;
    fifo_full    = 1'b1;
    sof_detected = 1'b1;
    step_bit(1'b0);
    sof_detected = 1'b0;

    // 13 bits of ARB_PHASE_1 with IDE=0 (Standard Frame), then CONTROL -> EOF bit 7
    step_n_bits(13, 1'b0);
    step_n_bits(5 + 15 + 3 + 6, 1'b1);
    expect_state(EOF, 6'd1, "T6: At EOF bit 7 with fifo_full=1");

    // Overload #1
    step_bit(1'b1);
    expect_state(ERROR_FLAG, 6'd6, "T6: Overload #1 ERROR_FLAG");
    if (is_overload !== 1'b1) begin
      $display("[FAIL] T6: is_overload not asserted on Overload #1");
      errors = errors + 1;
    end
    step_n_bits(6, 1'b0); // -> WAIT_RECESSIVE
    step_bit(1'b1);       // -> ERR_DELIM (8 bits)
    step_n_bits(7, 1'b1); // cnt=1 of ERR_DELIM

    // Overload #2
    step_bit(1'b1);
    expect_state(ERROR_FLAG, 6'd6, "T6: Overload #2 ERROR_FLAG");
    step_n_bits(6, 1'b0); // -> WAIT_RECESSIVE
    step_bit(1'b1);       // -> ERR_DELIM (8 bits)
    step_n_bits(7, 1'b1); // cnt=1 of ERR_DELIM

    // 3rd attempt must NOT trigger Overload #3 -> must enter INTERMISSION
    step_bit(1'b1);
    expect_state(INTERMISSION, 6'd3, "T6: Cap at 2 Overloads -> INTERMISSION");
    if (is_overload !== 1'b0) begin
      $display("[FAIL] T6: is_overload did not clear in INTERMISSION");
      errors = errors + 1;
    end
    fifo_full = 1'b0;
    step_n_bits(3, 1'b1);
    expect_state(IDLE, 6'd0, "T6: Return to IDLE");

    if (errors == 0)
      $display("=== ALL TESTS PASSED ===");
    else
      $display("=== FAILED WITH %0d ERRORS ===", errors);

    $finish;
  end

endmodule
