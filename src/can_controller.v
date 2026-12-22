module can_controller (
  // ------------------------------------------------------------------
  // 1. Clock, Reset & Physical CAN Bus
  // ------------------------------------------------------------------
  input  wire         clk,
  input  wire         rst_n,
  input  wire         can_rx,         // raw async RX pin from transceiver
  output wire         can_tx,         // final TX pin to transceiver (dominant=0, recessive=1)

  input  wire [1:0]   can_mode,       // 0=NORMAL, 1=LOOPBACK, 2=LISTEN_ONLY

  // ------------------------------------------------------------------
  // 2. Bit Timing Configuration (N - 1 encoded; keep static while busy)
  // ------------------------------------------------------------------
  input  wire [9:0]   brp,            // baud rate prescaler (0-1023 -> 1-1024 clk/TQ)
  input  wire [2:0]   prop_seg,       // 0-7 -> 1-8 TQ
  input  wire [2:0]   phase_seg1,     // 0-7 -> 1-8 TQ
  input  wire [2:0]   phase_seg2,     // 0-7 -> 1-8 TQ
  input  wire [1:0]   sjw,            // 0-3 -> 1-4 TQ

  // ------------------------------------------------------------------
  // 3. Acceptance Filter Configuration
  // ------------------------------------------------------------------
  input  wire         filter0_enable,
  input  wire         filter1_enable,
  input  wire         filter0_ide,
  input  wire         filter1_ide,
  input  wire [28:0]  filter0_id,
  input  wire [28:0]  filter1_id,
  input  wire [28:0]  filter0_mask,
  input  wire [28:0]  filter1_mask,

  // ------------------------------------------------------------------
  // 4. TX Frame Interface (from Host / TX CDC)
  // ------------------------------------------------------------------
  input  wire         tx_request,     // start transmission request / latch TX buffer
  input  wire [28:0]  tx_id,          // [10:0] for STD, [28:0] for EXT (tx_buffer aligns STD)
  input  wire         tx_ide,         // 0 = standard, 1 = extended
  input  wire         tx_rtr,         // 0 = data frame, 1 = remote frame
  input  wire [3:0]   tx_dlc,         // 0-8 bytes (clamped to 8 in tx_buffer)
  input  wire [63:0]  tx_data,        // 8-byte payload (MSB-first byte 0 in [63:56])
  output wire         tx_done,        // 1-cycle pulse on successful TX EOF

  // ------------------------------------------------------------------
  // 5. RX Frame & FIFO Write Interface (to async_fifo)
  // ------------------------------------------------------------------
  output wire [28:0]  rx_id,          // parsed 11-bit / 29-bit ID
  output wire         rx_ide,
  output wire         rx_rtr,
  output wire [3:0]   rx_dlc,
  output wire [63:0]  rx_data,        // unpacked payload bytes
  output wire         rx_done,        // 1-cycle pulse at 2nd-last bit of valid RX EOF
  input  wire         rx_fifo_full,   // from async_fifo full (triggers overload & overflow)
  output wire         rx_fifo_wr_en,  // to async_fifo w_en
  output wire [130:0] rx_fifo_wdata,  // to async_fifo w_data ({id,ide,rtr,dlc,data,ts})
  output wire         rx_overflow,    // sticky overflow flag

  // ------------------------------------------------------------------
  // 6. Status, Diagnostics & Error Flags
  // ------------------------------------------------------------------
  output wire         line_busy,      // 1 while frame_state != IDLE
  output wire         is_transmitting,
  output wire [2:0]   error_state,    // 0=ERROR_ACTIVE, 1=ERROR_PASSIVE, 2=BUS_OFF
  output wire [8:0]   tec,            // Transmit Error Counter
  output wire [8:0]   rec,            // Receive Error Counter
  output wire         arbitration_loss,
  output wire         crc_error,
  output wire         form_error,
  output wire         bit_error,
  output wire         stuff_error,
  output wire         ack_error
);

  localparam FRAME_CRC   = 5'd9;
  localparam FRAME_ACK   = 5'd11;
  localparam FRAME_INTERMISSION = 5'd14;
  localparam FRAME_SUSPEND = 5'd18;

  localparam NORMAL      = 2'd0;
  localparam LOOPBACK    = 2'd1;
  localparam LISTEN_ONLY = 2'd2;

  // ------------------------------------------------------------------
  // Internal Interconnect Wires
  // ------------------------------------------------------------------
  wire        buf_ide;
  wire [28:0] buf_id;
  wire [3:0]  buf_dlc;
  wire        buf_rtr;
  wire [7:0]  tx_byte;

  wire        rx_sync_bit;
  wire        rx_sampled_bit;
  wire        sof_detected;
  wire        rx_sample;
  wire        bit_en;

  wire        prev_bit;
  wire        is_first_dominant;
  wire        is_overload;
  wire [4:0]  frame_state;
  wire [5:0]  bit_count;
  wire [2:0]  byte_idx;

  wire        stuff_active;
  wire        rx_valid;
  wire        crc_out;
  wire        error_transmitting;
  wire        tx_stuffed;
  wire        tx_bit;

  wire        tx_raw_data;
  wire        tx_stuffer_in;
  reg         tx_bit_sampled;
  wire [28:0] rx_id_raw;

  // Mode helpers
  wire is_loopback    = (can_mode == LOOPBACK);
  wire is_listen_only = (can_mode == LISTEN_ONLY);
  wire eff_tx_request = tx_request && !is_listen_only;

  // CRC Mux: feed crc_out to bit_stuffer during TX CRC state
  assign tx_stuffer_in = (is_transmitting && (frame_state == FRAME_CRC)) ? crc_out : tx_raw_data;

  // Right-align STD ID into [10:0], keep full 29-bit EXT ID
  assign rx_id = rx_ide ? rx_id_raw : {18'b0, rx_id_raw[28:18]};

  // Physical TX pin: recessive in LISTEN_ONLY and internal LOOPBACK
  assign can_tx = (is_listen_only || is_loopback) ? 1'b1 : tx_bit;

  // Internal RX input: route tx_bit (with self-ACK) in LOOPBACK, else external can_rx
  wire rx_mux_in = is_loopback ? ((frame_state == FRAME_ACK) ? 1'b0 : tx_bit) : can_rx;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
      tx_bit_sampled <= 1'b1;
    else if (rx_sample)
      tx_bit_sampled <= tx_bit;
  end

  // ------------------------------------------------------------------
  // 0. TX Frame Buffer (latches frame, aligns STD ID, slices MSB-first)
  // ------------------------------------------------------------------
  tx_buffer u_tx_buffer (
    .clk            (clk),
    .rst_n          (rst_n),
    .ide            (tx_ide),
    .identifier     (tx_id),
    .dlc            (tx_dlc),
    .data           (tx_data),
    .rtr            (tx_rtr),
    .valid          (eff_tx_request),
    .busy           (is_transmitting && (frame_state != FRAME_INTERMISSION) && (frame_state != FRAME_SUSPEND)),
    .byte_idx       (byte_idx),
    .reg_ide        (buf_ide),
    .reg_identifier (buf_id),
    .reg_dlc        (buf_dlc),
    .reg_rtr        (buf_rtr),
    .tx_byte        (tx_byte)
  );

  // ------------------------------------------------------------------
  // 1. RX Synchronizer & Sample-Point Capture
  // ------------------------------------------------------------------
  can_rx_sample u_rx_sample (
    .clk            (clk),
    .rst_n          (rst_n),
    .sample_en      (rx_sample),
    .rx_raw_bit     (rx_mux_in),
    .rx_sync_bit    (rx_sync_bit),
    .rx_sampled_bit (rx_sampled_bit)
  );

  // ------------------------------------------------------------------
  // 2. Bit Timing & Synchronization Engine
  // ------------------------------------------------------------------
  bit_timing_engine u_bit_timing (
    .clk          (clk),
    .rst_n        (rst_n),
    .rx_sync      (rx_sync_bit),
    .frame_state  (frame_state),
    .is_transmitting (is_transmitting),
    .brp          (brp),
    .prop_seg     (prop_seg),
    .phase_seg1   (phase_seg1),
    .phase_seg2   (phase_seg2),
    .sjw          (sjw),
    .sof_detected (sof_detected),
    .rx_sample    (rx_sample),
    .bit_en       (bit_en)
  );

  // ------------------------------------------------------------------
  // 3. Main Protocol Frame Controller
  // ------------------------------------------------------------------
  can_frame_controller u_frame_ctrl (
    .clk                (clk),
    .rst_n              (rst_n),
    .bit_en             (bit_en),
    .rx_bit             (rx_sampled_bit),
    .sof_detected       (sof_detected),
    .tx_request         (eff_tx_request),
    .tx_rtr             (buf_rtr),
    .tx_ide             (buf_ide),
    .tx_dlc             (buf_dlc),
    .rx_rtr             (rx_rtr),
    .rx_ide             (rx_ide),
    .rx_dlc             (rx_dlc),
    .arbitration_loss   (arbitration_loss),
    .error_transmitting (error_transmitting),
    .error_state        (error_state),
    .fifo_full          (rx_fifo_full),
    .stuff_active       (stuff_active),
    .tx_stuffed         (tx_stuffed),
    .rx_valid           (rx_valid),
    .prev_bit           (prev_bit),
    .is_first_dominant  (is_first_dominant),
    .is_transmitting    (is_transmitting),
    .line_busy          (line_busy),
    .is_overload        (is_overload),
    .tx_done            (tx_done),
    .rx_done            (rx_done),
    .frame_state        (frame_state),
    .bit_count          (bit_count),
    .byte_idx           (byte_idx)
  );

  // ------------------------------------------------------------------
  // 4. Bus Monitor (CRC-15, Error Detection, Fault Confinement)
  // ------------------------------------------------------------------
  bus_monitor u_bus_monitor (
    .clk                (clk),
    .rst_n              (rst_n),
    .bit_en             (bit_en),
    .tx_bit             (tx_bit_sampled),
    .rx_bit             (rx_sampled_bit),
    .frame_state        (frame_state),
    .bit_count          (bit_count),
    .prev_bit           (prev_bit),
    .tx_stuffed         (tx_stuffed),
    .is_overload        (is_overload),
    .is_transmitting    (is_transmitting),
    .is_first_dominant  (is_first_dominant),
    .tx_done            (tx_done),
    .rx_done            (rx_done),
    .stuff_active       (stuff_active),
    .rx_valid           (rx_valid),
    .crc_out            (crc_out),
    .error_transmitting (error_transmitting),
    .arbitration_loss   (arbitration_loss),
    .error_state        (error_state),
    .tec                (tec),
    .rec                (rec),
    .crc_error          (crc_error),
    .form_error         (form_error),
    .bit_error          (bit_error),
    .stuff_error        (stuff_error),
    .ack_error          (ack_error)
  );

  // ------------------------------------------------------------------
  // 5. TX Datapath (Serializer)
  // ------------------------------------------------------------------
  tx_datapath u_tx_datapath (
    .frame_state     (frame_state),
    .error_state     (error_state),
    .bit_count       (bit_count),
    .rtr             (buf_rtr),
    .ide             (buf_ide),
    .identifier      (buf_id),
    .dlc             (buf_dlc),
    .tx_byte         (tx_byte),
    .is_transmitting (is_transmitting),
    .is_overload     (is_overload),
    .tx_raw_data     (tx_raw_data)
  );

  // ------------------------------------------------------------------
  // 6. TX Bit Stuffer
  // ------------------------------------------------------------------
  bit_stuffer u_bit_stuffer (
    .clk          (clk),
    .rst_n        (rst_n),
    .bit_en       (bit_en),
    .tx_raw_data  (tx_stuffer_in),
    .prev_bit     (prev_bit),
    .stuff_active (stuff_active),
    .tx_bit       (tx_bit),
    .tx_stuffed   (tx_stuffed)
  );

  // ------------------------------------------------------------------
  // 7. RX Datapath (Parser)
  // ------------------------------------------------------------------
  rx_datapath u_rx_datapath (
    .clk           (clk),
    .rst_n         (rst_n),
    .bit_en        (bit_en),
    .rx_bit        (rx_sampled_bit),
    .rx_valid      (rx_valid),
    .frame_state   (frame_state),
    .bit_count     (bit_count),
    .byte_idx      (byte_idx),
    .rx_rtr        (rx_rtr),
    .rx_ide        (rx_ide),
    .rx_identifier (rx_id_raw),
    .rx_dlc        (rx_dlc),
    .rx_data       (rx_data)
  );

  // ------------------------------------------------------------------
  // 8. Acceptance Filter & 32-Bit Timestamp Packer
  // ------------------------------------------------------------------
  acceptance_filter u_acceptance_filter (
    .clk             (clk),
    .rst_n           (rst_n),
    .rx_done         (is_loopback ? tx_done : rx_done),
    .rx_ide          (rx_ide),
    .rx_rtr          (rx_rtr),
    .rx_id           (rx_id),
    .rx_dlc          (rx_dlc),
    .rx_data         (rx_data),
    .is_transmitting (is_transmitting),
    .loopback        (is_loopback),
    .filter0_enable  (filter0_enable),
    .filter1_enable  (filter1_enable),
    .filter0_ide     (filter0_ide),
    .filter1_ide     (filter1_ide),
    .filter0_id      (filter0_id),
    .filter1_id      (filter1_id),
    .filter0_mask    (filter0_mask),
    .filter1_mask    (filter1_mask),
    .fifo_full       (rx_fifo_full),
    .write_en        (rx_fifo_wr_en),
    .w_data          (rx_fifo_wdata),
    .rx_overflow     (rx_overflow)
  );

endmodule
