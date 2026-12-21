`timescale 1ns/1ps

module tb_can_controller_1mbps;

  reg clk;
  reg rst_n;

  // Bus injection controls
  reg force_dom;       // 1 = force bus dominant (0) for error injection
  reg disconnect_b;    // 1 = disconnect Node B from bus (for ACK error test)

  wire can_tx_a, can_tx_b;
  wire can_bus_ab = can_tx_a & (disconnect_b ? 1'b1 : can_tx_b);
  wire can_bus    = can_bus_ab & (force_dom ? 1'b0 : 1'b1);

  // ------------------------------------------------------------------
  // Constant Bit Timing Configuration for 1 Mbit/s @ 100 MHz clk
  //   10 clk/TQ (brp = 9), 10 TQ/bit = 100 clk/bit = 1000 ns = 1 Mbit/s
  //   SYNC=1, PROP=2 (1), PHASE1=5 (4), PHASE2=2 (1) -> 80% sample point
  //   SJW=2 (1)
  // ------------------------------------------------------------------
  localparam [9:0] CFG_BRP    = 10'd9;
  localparam [2:0] CFG_PROP   = 3'd1;
  localparam [2:0] CFG_PHASE1 = 3'd4;
  localparam [2:0] CFG_PHASE2 = 3'd1;
  localparam [1:0] CFG_SJW    = 2'd1;

  // Node A interface
  reg         tx_req_a;
  reg  [28:0] tx_id_a;
  reg         tx_ide_a, tx_rtr_a;
  reg  [3:0]  tx_dlc_a;
  reg  [63:0] tx_data_a;
  wire        tx_done_a;
  wire [28:0] rx_id_a;
  wire        rx_ide_a, rx_rtr_a;
  wire [3:0]  rx_dlc_a;
  wire [63:0] rx_data_a;
  wire        rx_done_a;
  reg         fifo_full_a;
  wire        busy_a;
  wire [2:0]  err_state_a;
  wire [8:0]  tec_a, rec_a;
  wire        arb_loss_a, crc_err_a, form_err_a, bit_err_a, stuff_err_a, ack_err_a;

  // Node B interface
  reg         tx_req_b;
  reg  [28:0] tx_id_b;
  reg         tx_ide_b, tx_rtr_b;
  reg  [3:0]  tx_dlc_b;
  reg  [63:0] tx_data_b;
  wire        tx_done_b;
  wire [28:0] rx_id_b;
  wire        rx_ide_b, rx_rtr_b;
  wire [3:0]  rx_dlc_b;
  wire [63:0] rx_data_b;
  wire        rx_done_b;
  reg         fifo_full_b;
  wire        busy_b;
  wire [2:0]  err_state_b;
  wire [8:0]  tec_b, rec_b;
  wire        arb_loss_b, crc_err_b, form_err_b, bit_err_b, stuff_err_b, ack_err_b;

  // Sticky pulse capture
  reg got_tx_done_a, got_rx_done_a, got_arb_loss_a;
  reg got_crc_err_a, got_form_err_a, got_bit_err_a, got_stuff_err_a, got_ack_err_a;
  reg got_tx_done_b, got_rx_done_b, got_arb_loss_b;
  reg got_crc_err_b, got_form_err_b, got_bit_err_b, got_stuff_err_b, got_ack_err_b;
  reg got_overload_b;

  wire got_any_err_a = got_crc_err_a | got_form_err_a | got_bit_err_a | got_stuff_err_a | got_ack_err_a;
  wire got_any_err_b = got_crc_err_b | got_form_err_b | got_bit_err_b | got_stuff_err_b | got_ack_err_b;

  integer pass_cnt, fail_cnt;
  integer i;
  integer rand_seed;

  // ------------------------------------------------------------------
  // DUT Instantiations (identical constant 1 Mbit/s bit timing)
  // ------------------------------------------------------------------
  can_controller u_node_a (
    .clk              (clk),
    .rst_n            (rst_n),
    .can_rx           (can_bus),
    .can_tx           (can_tx_a),
    .brp              (CFG_BRP),
    .prop_seg         (CFG_PROP),
    .phase_seg1       (CFG_PHASE1),
    .phase_seg2       (CFG_PHASE2),
    .sjw              (CFG_SJW),
    .tx_request       (tx_req_a),
    .tx_id            (tx_id_a),
    .tx_ide           (tx_ide_a),
    .tx_rtr           (tx_rtr_a),
    .tx_dlc           (tx_dlc_a),
    .tx_data          (tx_data_a),
    .tx_done          (tx_done_a),
    .rx_id            (rx_id_a),
    .rx_ide           (rx_ide_a),
    .rx_rtr           (rx_rtr_a),
    .rx_dlc           (rx_dlc_a),
    .rx_data          (rx_data_a),
    .rx_done          (rx_done_a),
    .rx_fifo_full     (fifo_full_a),
    .line_busy        (busy_a),
    .error_state      (err_state_a),
    .tec              (tec_a),
    .rec              (rec_a),
    .arbitration_loss (arb_loss_a),
    .crc_error        (crc_err_a),
    .form_error       (form_err_a),
    .bit_error        (bit_err_a),
    .stuff_error      (stuff_err_a),
    .ack_error        (ack_err_a)
  );

  can_controller u_node_b (
    .clk              (clk),
    .rst_n            (rst_n),
    .can_rx           (disconnect_b ? 1'b1 : can_bus),
    .can_tx           (can_tx_b),
    .brp              (CFG_BRP),
    .prop_seg         (CFG_PROP),
    .phase_seg1       (CFG_PHASE1),
    .phase_seg2       (CFG_PHASE2),
    .sjw              (CFG_SJW),
    .tx_request       (tx_req_b),
    .tx_id            (tx_id_b),
    .tx_ide           (tx_ide_b),
    .tx_rtr           (tx_rtr_b),
    .tx_dlc           (tx_dlc_b),
    .tx_data          (tx_data_b),
    .tx_done          (tx_done_b),
    .rx_id            (rx_id_b),
    .rx_ide           (rx_ide_b),
    .rx_rtr           (rx_rtr_b),
    .rx_dlc           (rx_dlc_b),
    .rx_data          (rx_data_b),
    .rx_done          (rx_done_b),
    .rx_fifo_full     (fifo_full_b),
    .line_busy        (busy_b),
    .error_state      (err_state_b),
    .tec              (tec_b),
    .rec              (rec_b),
    .arbitration_loss (arb_loss_b),
    .crc_error        (crc_err_b),
    .form_error       (form_err_b),
    .bit_error        (bit_err_b),
    .stuff_error      (stuff_err_b),
    .ack_error        (ack_err_b)
  );

  // 100 MHz system clock (10 ns period)
  initial clk = 1'b0;
  always #5 clk = ~clk;

  // Latch single-cycle pulses
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      got_tx_done_a   <= 0; got_rx_done_a   <= 0; got_arb_loss_a <= 0;
      got_crc_err_a   <= 0; got_form_err_a  <= 0; got_bit_err_a  <= 0;
      got_stuff_err_a <= 0; got_ack_err_a   <= 0;
      got_tx_done_b   <= 0; got_rx_done_b   <= 0; got_arb_loss_b <= 0;
      got_crc_err_b   <= 0; got_form_err_b  <= 0; got_bit_err_b  <= 0;
      got_stuff_err_b <= 0; got_ack_err_b   <= 0;
      got_overload_b  <= 0;
    end else begin
      if (tx_done_a)   got_tx_done_a   <= 1;
      if (rx_done_a)   got_rx_done_a   <= 1;
      if (arb_loss_a)  got_arb_loss_a  <= 1;
      if (crc_err_a)   got_crc_err_a   <= 1;
      if (form_err_a)  got_form_err_a  <= 1;
      if (bit_err_a)   got_bit_err_a   <= 1;
      if (stuff_err_a) got_stuff_err_a <= 1;
      if (ack_err_a)   got_ack_err_a   <= 1;

      if (tx_done_b)   got_tx_done_b   <= 1;
      if (rx_done_b)   got_rx_done_b   <= 1;
      if (arb_loss_b)  got_arb_loss_b  <= 1;
      if (crc_err_b)   got_crc_err_b   <= 1;
      if (form_err_b)  got_form_err_b  <= 1;
      if (bit_err_b)   got_bit_err_b   <= 1;
      if (stuff_err_b) got_stuff_err_b <= 1;
      if (ack_err_b)   got_ack_err_b   <= 1;
      if (u_node_b.u_frame_ctrl.is_overload) got_overload_b <= 1;
    end
  end

  // ------------------------------------------------------------------
  // Helper Tasks
  // ------------------------------------------------------------------
  task automatic clear_flags;
    begin
      @(negedge clk);
      got_tx_done_a   = 0; got_rx_done_a   = 0; got_arb_loss_a = 0;
      got_crc_err_a   = 0; got_form_err_a  = 0; got_bit_err_a  = 0;
      got_stuff_err_a = 0; got_ack_err_a   = 0;
      got_tx_done_b   = 0; got_rx_done_b   = 0; got_arb_loss_b = 0;
      got_crc_err_b   = 0; got_form_err_b  = 0; got_bit_err_b  = 0;
      got_stuff_err_b = 0; got_ack_err_b   = 0;
      got_overload_b  = 0;
    end
  endtask

  task automatic check_eq(
    input [255:0] name,
    input [63:0]  actual,
    input [63:0]  expected
  );
    begin
      if (actual === expected) begin
        $display("[PASS] %0s | actual=0x%0h", name, actual);
        pass_cnt = pass_cnt + 1;
      end else begin
        $display("[FAIL] %0s | actual=0x%0h expected=0x%0h (t=%0t)", name, actual, expected, $time);
        fail_cnt = fail_cnt + 1;
      end
    end
  endtask

  task automatic apply_reset;
    begin
      rst_n        = 0;
      force_dom    = 0;
      disconnect_b = 0;
      fifo_full_a  = 0;
      fifo_full_b  = 0;
      tx_req_a = 0; tx_id_a = 0; tx_ide_a = 0; tx_rtr_a = 0; tx_dlc_a = 0; tx_data_a = 0;
      tx_req_b = 0; tx_id_b = 0; tx_ide_b = 0; tx_rtr_b = 0; tx_dlc_b = 0; tx_data_b = 0;
      repeat (10) @(posedge clk);
      rst_n = 1;
      repeat (20) @(posedge clk);
    end
  endtask

  task automatic wait_bus_idle(input integer max_clks);
    integer k;
    begin
      for (k = 0; k < max_clks; k = k + 1) begin
        @(posedge clk);
        if (!busy_a && !busy_b && k > 120)
          k = max_clks;
      end
      repeat (50) @(posedge clk);
    end
  endtask

  // Hold tx_req until busy asserts so the request is never missed between bit_en ticks
  task automatic send_a(
    input [28:0] id, input ide, input rtr, input [3:0] dlc, input [63:0] data
  );
    begin
      @(negedge clk);
      tx_id_a = id; tx_ide_a = ide; tx_rtr_a = rtr; tx_dlc_a = dlc; tx_data_a = data;
      tx_req_a = 1'b1;
      wait (busy_a == 1'b1);
      @(negedge clk);
      tx_req_a = 1'b0;
    end
  endtask

  task automatic send_b(
    input [28:0] id, input ide, input rtr, input [3:0] dlc, input [63:0] data
  );
    begin
      @(negedge clk);
      tx_id_b = id; tx_ide_b = ide; tx_rtr_b = rtr; tx_dlc_b = dlc; tx_data_b = data;
      tx_req_b = 1'b1;
      wait (busy_b == 1'b1);
      @(negedge clk);
      tx_req_b = 1'b0;
    end
  endtask

  task automatic send_both(
    input [28:0] id_a, input ide_a, input rtr_a, input [3:0] dlc_a, input [63:0] data_a,
    input [28:0] id_b, input ide_b, input rtr_b, input [3:0] dlc_b, input [63:0] data_b
  );
    begin
      @(negedge clk);
      tx_id_a = id_a; tx_ide_a = ide_a; tx_rtr_a = rtr_a; tx_dlc_a = dlc_a; tx_data_a = data_a;
      tx_id_b = id_b; tx_ide_b = ide_b; tx_rtr_b = rtr_b; tx_dlc_b = dlc_b; tx_data_b = data_b;
      tx_req_a = 1'b1;
      tx_req_b = 1'b1;
      wait (busy_a && busy_b);
      @(negedge clk);
      tx_req_a = 1'b0;
      tx_req_b = 1'b0;
    end
  endtask

  // Data-mask helper so we only compare the active DLC bytes (MSB-first)
  function automatic [63:0] dlc_mask(input [3:0] dlc);
    reg [3:0] eff;
    begin
      eff = (dlc > 8) ? 4'd8 : dlc;
      case (eff)
        4'd0: dlc_mask = 64'h0000_0000_0000_0000;
        4'd1: dlc_mask = 64'hFF00_0000_0000_0000;
        4'd2: dlc_mask = 64'hFFFF_0000_0000_0000;
        4'd3: dlc_mask = 64'hFFFF_FF00_0000_0000;
        4'd4: dlc_mask = 64'hFFFF_FFFF_0000_0000;
        4'd5: dlc_mask = 64'hFFFF_FFFF_FF00_0000;
        4'd6: dlc_mask = 64'hFFFF_FFFF_FFFF_0000;
        4'd7: dlc_mask = 64'hFFFF_FFFF_FFFF_FF00;
        default: dlc_mask = 64'hFFFF_FFFF_FFFF_FFFF;
      endcase
    end
  endfunction

  // ------------------------------------------------------------------
  // Main Test Sequence (all timeouts scaled for 100 clk/bit @ 1 Mbit/s)
  // ------------------------------------------------------------------
  reg [28:0] r_id;
  reg        r_ide, r_rtr;
  reg [3:0]  r_dlc;
  reg [63:0] r_data;
  reg        dir_a_to_b;
  reg [8:0]  tec_before, rec_before;

  initial begin
    $dumpfile("tb_can_controller_1mbps.vcd");
    $dumpvars(0, tb_can_controller_1mbps);

    pass_cnt  = 0;
    fail_cnt  = 0;
    rand_seed = 32'h2026_C4A5;

    apply_reset();

    // TEST 1: STD Data Frame (A -> B, DLC=4)
    $display("\n--- TEST 1: STD Data Frame (A -> B, DLC=4) @ 1 Mbit/s ---");
    clear_flags();
    send_a(29'h0000_02A5, 0, 0, 4'd4, 64'hDEADBEEF_00000000);
    wait_bus_idle(25000);
    check_eq("T1_tx_done_a", got_tx_done_a, 1);
    check_eq("T1_rx_done_b", got_rx_done_b, 1);
    check_eq("T1_no_err_ab", got_any_err_a | got_any_err_b, 0);
    check_eq("T1_rx_id_b",   rx_id_b[10:0], 11'h2A5);
    check_eq("T1_rx_data_b", rx_data_b & dlc_mask(4), 64'hDEADBEEF_00000000);

    // TEST 2: STD Data Frame (DLC=0)
    $display("\n--- TEST 2: STD Data Frame (DLC=0) ---");
    clear_flags();
    send_a(29'h0000_0111, 0, 0, 4'd0, 64'hCAFEBABE_12345678);
    wait_bus_idle(20000);
    check_eq("T2_tx_done_a", got_tx_done_a, 1);
    check_eq("T2_rx_done_b", got_rx_done_b, 1);
    check_eq("T2_no_err_ab", got_any_err_a | got_any_err_b, 0);
    check_eq("T2_rx_dlc_b",  rx_dlc_b, 0);

    // TEST 3: STD DLC Clamping (DLC=12 -> 8)
    $display("\n--- TEST 3: STD DLC Clamping (DLC=12 -> 8) ---");
    clear_flags();
    send_a(29'h0000_0333, 0, 0, 4'd12, 64'h1122_3344_5566_7788);
    wait_bus_idle(30000);
    check_eq("T3_tx_done_a", got_tx_done_a, 1);
    check_eq("T3_rx_done_b", got_rx_done_b, 1);
    check_eq("T3_rx_dlc_b",  rx_dlc_b, 8);
    check_eq("T3_rx_data_b", rx_data_b, 64'h1122_3344_5566_7788);

    // TEST 4: EXT Data Frame (B -> A, 29-bit ID, DLC=8)
    $display("\n--- TEST 4: EXT Data Frame (B -> A, DLC=8) ---");
    clear_flags();
    send_b(29'h1A2B_3C4D, 1, 0, 4'd8, 64'h0123_4567_89AB_CDEF);
    wait_bus_idle(35000);
    check_eq("T4_tx_done_b", got_tx_done_b, 1);
    check_eq("T4_rx_done_a", got_rx_done_a, 1);
    check_eq("T4_no_err_ab", got_any_err_a | got_any_err_b, 0);
    check_eq("T4_rx_ide_a",  rx_ide_a, 1);
    check_eq("T4_rx_id_a",   rx_id_a, 29'h1A2B_3C4D);
    check_eq("T4_rx_data_a", rx_data_a, 64'h0123_4567_89AB_CDEF);

    // TEST 5: EXT Remote Frame (B -> A, RTR=1, DLC=5)
    $display("\n--- TEST 5: EXT Remote Frame (B -> A) ---");
    clear_flags();
    send_b(29'h0F0E_0D0C, 1, 1, 4'd5, 64'h0);
    wait_bus_idle(25000);
    check_eq("T5_tx_done_b", got_tx_done_b, 1);
    check_eq("T5_rx_done_a", got_rx_done_a, 1);
    check_eq("T5_rx_ide_a",  rx_ide_a, 1);
    check_eq("T5_rx_rtr_a",  rx_rtr_a, 1);
    check_eq("T5_rx_dlc_a",  rx_dlc_a, 5);

    // TEST 6: Bit-Stuffing Stress (All-0s & All-1s alternating, DLC=8)
    $display("\n--- TEST 6: Bit-Stuffing Stress ---");
    clear_flags();
    send_a(29'h0000_0000, 0, 0, 4'd8, 64'h00FF_00FF_00FF_00FF);
    wait_bus_idle(35000);
    check_eq("T6_tx_done_a", got_tx_done_a, 1);
    check_eq("T6_rx_done_b", got_rx_done_b, 1);
    check_eq("T6_no_err_ab", got_any_err_a | got_any_err_b, 0);
    check_eq("T6_rx_data_b", rx_data_b, 64'h00FF_00FF_00FF_00FF);

    // TEST 7: STD Simultaneous Arbitration (B wins: 0x105 < 0x123)
    $display("\n--- TEST 7: STD Arbitration (B wins) ---");
    clear_flags();
    send_both(
      29'h0000_0123, 0, 0, 4'd1, 64'hAA00_0000_0000_0000,
      29'h0000_0105, 0, 0, 4'd1, 64'h5500_0000_0000_0000
    );
    wait_bus_idle(25000);
    check_eq("T7_arb_loss_a", got_arb_loss_a, 1);
    check_eq("T7_no_arb_b",   got_arb_loss_b, 0);
    check_eq("T7_tx_done_b",  got_tx_done_b, 1);
    check_eq("T7_rx_done_a",  got_rx_done_a, 1);
    check_eq("T7_rx_id_a",    rx_id_a[10:0], 11'h105);

    // Right after T7 wait_bus_idle:
$display("DBG T7: err_a=%b%b%b%b%b err_b=%b%b%b%b%b",
  got_crc_err_a, got_form_err_a, got_bit_err_a, got_stuff_err_a, got_ack_err_a,
  got_crc_err_b, got_form_err_b, got_bit_err_b, got_stuff_err_b, got_ack_err_b);

    // TEST 8: EXT vs STD Arbitration (Same Base ID 0x200 -> STD A wins on IDE bit)
    $display("\n--- TEST 8: STD vs EXT Arbitration (STD A wins) ---");
    clear_flags();
    send_both(
      29'h0000_0200, 0, 0, 4'd1, 64'hC100_0000_0000_0000,
      {11'h200, 18'h00001}, 1, 0, 4'd1, 64'hD200_0000_0000_0000
    );
    wait_bus_idle(25000);
    check_eq("T8_arb_loss_b", got_arb_loss_b, 1);
    check_eq("T8_tx_done_a",  got_tx_done_a, 1);
    check_eq("T8_rx_done_b",  got_rx_done_b, 1);
    check_eq("T8_rx_ide_b",   rx_ide_b, 0);

    // TEST 9: EXT vs EXT Arbitration (Differs in ARB_PHASE_2 -> A wins)
    $display("\n--- TEST 9: EXT vs EXT Arbitration (A wins in Phase 2) ---");
    clear_flags();
    send_both(
      {11'h300, 18'h00010}, 1, 0, 4'd1, 64'hE100_0000_0000_0000,
      {11'h300, 18'h00020}, 1, 0, 4'd1, 64'hF200_0000_0000_0000
    );
    wait_bus_idle(30000);
    check_eq("T9_arb_loss_b", got_arb_loss_b, 1);
    check_eq("T9_tx_done_a",  got_tx_done_a, 1);
    check_eq("T9_rx_done_b",  got_rx_done_b, 1);
    check_eq("T9_rx_id_b",    rx_id_b, {11'h300, 18'h00010});

    // TEST 10: No-ACK Error (disconnect Node B)
    $display("\n--- TEST 10: No-ACK Error Injection ---");
    clear_flags();
    tec_before   = tec_a;
    disconnect_b = 1;
    send_a(29'h0000_0444, 0, 0, 4'd1, 64'h9900_0000_0000_0000);
    wait_bus_idle(25000);
    disconnect_b = 0;
    check_eq("T10_ack_err_a", got_ack_err_a, 1);
    check_eq("T10_tec_inc_a", (tec_a > tec_before), 1);

    // TEST 11: Mid-Frame Dominant Glitch -> Error Detection & Recovery
    $display("\n--- TEST 11: Dominant Glitch Error & Recovery ---");
    clear_flags();
    send_a(29'h0000_0222, 0, 0, 4'd2, 64'h1234_0000_0000_0000);
    wait (u_node_a.u_frame_ctrl.frame_state == 5'd10); // CRC_DELIM
    force_dom = 1;
    repeat (120) @(posedge clk);
    force_dom = 0;
    wait_bus_idle(30000);
    check_eq("T11_form_err_seen", (got_form_err_a | got_form_err_b), 1);

    // Confirm bus recovers cleanly with a valid frame right after
    clear_flags();
    send_a(29'h0000_0223, 0, 0, 4'd2, 64'hABCD_0000_0000_0000);
    wait_bus_idle(25000);
    check_eq("T11_recover_rx_b",  got_rx_done_b, 1);
    check_eq("T11_recover_noerr", (got_any_err_a | got_any_err_b), 0);

    apply_reset();
    // TEST 12: Overload Frame via rx_fifo_full on Node B
    $display("\n--- TEST 12: Overload Frame (rx_fifo_full) ---");
    clear_flags();
    rec_before  = rec_b;
    fifo_full_b = 1;
    send_a(29'h0000_0155, 0, 0, 4'd1, 64'h7700_0000_0000_0000);
    wait_bus_idle(35000);
    fifo_full_b = 0;
    check_eq("T12_overload_b",    got_overload_b, 1);
    check_eq("T12_rec_unchanged", (rec_b <= rec_before), 1);

// Right after T12 wait_bus_idle:
$display("DBG T12: rec_before=%0d rec_b=%0d err_b=%b%b%b%b%b",
  rec_before, rec_b,
  got_crc_err_b, got_form_err_b, got_bit_err_b, got_stuff_err_b, got_ack_err_b);

    // TEST 13: Back-to-Back Burst (5 Frames)
    $display("\n--- TEST 13: Back-to-Back Burst (5 Frames) ---");
    for (i = 0; i < 5; i = i + 1) begin
      clear_flags();
      send_a(29'h0000_0100 + i, 0, 0, 4'd2, {16'hA500 + i[15:0], 48'h0});
      wait_bus_idle(25000);
      if (!got_rx_done_b || got_any_err_a || got_any_err_b || rx_id_b[10:0] !== (11'h100 + i)) begin
        $display("[FAIL] T13_burst_%0d | rx_done=%0b id=0x%0h", i, got_rx_done_b, rx_id_b[10:0]);
        fail_cnt = fail_cnt + 1;
      end else begin
        pass_cnt = pass_cnt + 1;
      end
    end
    $display("[INFO] T13 completed 5 back-to-back frames");

    // TEST 14: Randomized Stress (20 Frames)
    $display("\n--- TEST 14: Randomized Stress (20 Frames) ---");
    apply_reset();
    for (i = 0; i < 20; i = i + 1) begin
      clear_flags();
      dir_a_to_b = $random(rand_seed) & 1'b1;
      r_ide      = $random(rand_seed) & 1'b1;
      r_rtr      = ($random(rand_seed) & 3'd7) == 0;
      r_dlc      = {$random(rand_seed)} % 9;
      r_id       = r_ide ? ({$random(rand_seed)} & 29'h1FFF_FFFF)
                         : ({18'h0, ({$random(rand_seed)} & 11'h7FF)});
      r_data     = {$random(rand_seed), $random(rand_seed)};

      if (dir_a_to_b)
        send_a(r_id, r_ide, r_rtr, r_dlc, r_data);
      else
        send_b(r_id, r_ide, r_rtr, r_dlc, r_data);

      wait_bus_idle(35000);

      if (dir_a_to_b) begin
        if (got_tx_done_a && got_rx_done_b && !(got_any_err_a | got_any_err_b) &&
            rx_ide_b === r_ide && rx_rtr_b === r_rtr && rx_dlc_b === r_dlc &&
            (r_ide ? (rx_id_b === r_id) : (rx_id_b[10:0] === r_id[10:0])) &&
            (r_rtr || ((rx_data_b & dlc_mask(r_dlc)) === (r_data & dlc_mask(r_dlc))))) begin
          pass_cnt = pass_cnt + 1;
        end else begin
          $display("[FAIL] T14_rand_%0d (A->B) ide=%0b rtr=%0b dlc=%0d id=0x%0h", i, r_ide, r_rtr, r_dlc, r_id);
          fail_cnt = fail_cnt + 1;
        end
      end else begin
        if (got_tx_done_b && got_rx_done_a && !(got_any_err_a | got_any_err_b) &&
            rx_ide_a === r_ide && rx_rtr_a === r_rtr && rx_dlc_a === r_dlc &&
            (r_ide ? (rx_id_a === r_id) : (rx_id_a[10:0] === r_id[10:0])) &&
            (r_rtr || ((rx_data_a & dlc_mask(r_dlc)) === (r_data & dlc_mask(r_dlc))))) begin
          pass_cnt = pass_cnt + 1;
        end else begin
          $display("[FAIL] T14_rand_%0d (B->A) ide=%0b rtr=%0b dlc=%0d id=0x%0h", i, r_ide, r_rtr, r_dlc, r_id);
          fail_cnt = fail_cnt + 1;
$display("  -> rx_done=%0b err=%0b ide=%0b rtr=%0b dlc=%0d id=0x%0h data=0x%0h exp_data=0x%0h",
  dir_a_to_b ? got_rx_done_b : got_rx_done_a,
  got_any_err_a | got_any_err_b,
  dir_a_to_b ? rx_ide_b : rx_ide_a,
  dir_a_to_b ? rx_rtr_b : rx_rtr_a,
  dir_a_to_b ? rx_dlc_b : rx_dlc_a,
  dir_a_to_b ? rx_id_b : rx_id_a,
  dir_a_to_b ? (rx_data_b & dlc_mask(r_dlc)) : (rx_data_a & dlc_mask(r_dlc)),
  r_data & dlc_mask(r_dlc));
        end
      end
    end
    $display("[INFO] T14 completed 20 randomized frames");
// Inside T14 failure display:
    // ------------------------------------------------------------------
    // Summary
    // ------------------------------------------------------------------
    $display("\n========================================");
    $display("TOTAL: %0d PASSED, %0d FAILED", pass_cnt, fail_cnt);
    $display("========================================");
    $finish;
  end

integer dbg_cnt = 0;
  always @(posedge clk) begin
    if (rst_n && u_node_a.u_frame_ctrl.frame_state == 5'd8 && (u_node_a.bit_en || u_node_b.bit_en) && dbg_cnt < 40) begin
      $display("[t=%0t] A(bc=%2d idx=%0d tx=%0b txs=%0b rxs=%0b stf=%0b rv=%0b) | B(bc=%2d idx=%0d rxs=%0b stf=%0b rv=%0b)",
        $time,
        u_node_a.u_frame_ctrl.bit_count, u_node_a.u_frame_ctrl.byte_idx,
        u_node_a.tx_bit, u_node_a.tx_bit_sampled, u_node_a.rx_sampled_bit,
        u_node_a.tx_stuffed, u_node_a.rx_valid,
        u_node_b.u_frame_ctrl.bit_count, u_node_b.u_frame_ctrl.byte_idx,
        u_node_b.rx_sampled_bit, u_node_b.tx_stuffed, u_node_b.rx_valid);
      dbg_cnt = dbg_cnt + 1;
    end
  end
  always @(posedge clk) begin
    if (rst_n && fifo_full_b && (u_node_a.bit_en || u_node_b.bit_en) &&
        u_node_b.u_frame_ctrl.frame_state >= 5'd9) begin // CRC through EOF/ERROR
      $display("[T12 t=%0t] A(st=%2d bc=%2d tx=%0b rxs=%0b stf=%0b) | B(st=%2d bc=%2d rxs=%0b stf=%0b rv=%0b ovl=%0b crc=%04h crc_e=%0b err=%0b)",
        $time,
        u_node_a.u_frame_ctrl.frame_state, u_node_a.u_frame_ctrl.bit_count,
        u_node_a.tx_bit, u_node_a.rx_sampled_bit, u_node_a.tx_stuffed,
        u_node_b.u_frame_ctrl.frame_state, u_node_b.u_frame_ctrl.bit_count,
        u_node_b.rx_sampled_bit, u_node_b.tx_stuffed, u_node_b.rx_valid,
        u_node_b.u_frame_ctrl.is_overload, u_node_b.u_bus_monitor.crc,
        crc_err_b, u_node_b.error_transmitting);
    end
  end
endmodule
