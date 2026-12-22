module can_controller_top #(
  parameter FIFO_DEPTH   = 8,
  parameter FIFO_WIDTH   = 131,         // {id[28:0], ide, rtr, dlc[3:0], data[63:0], ts[31:0]}
  parameter ADDR_WIDTH   = 12
)(
  // ------------------------------------------------------------------
  // 1. Clocks & Single Async Active-Low Reset
  // ------------------------------------------------------------------
  input  wire                  pclk,
  input  wire                  can_clk,
  input  wire                  rst_n,

  // ------------------------------------------------------------------
  // 2. APB4 Slave Interface (PCLK Domain)
  // ------------------------------------------------------------------
  input  wire [ADDR_WIDTH-1:0] PADDR,
  input  wire                  PSEL,
  input  wire                  PENABLE,
  input  wire                  PWRITE,
  input  wire [31:0]           PWDATA,
  input  wire [3:0]            PSTRB,

  output wire [31:0]           PRDATA,
  output wire                  PREADY,
  output wire                  PSLVERR,

  // ------------------------------------------------------------------
  // 3. Physical CAN Bus Interface (CAN_CLK Domain)
  // ------------------------------------------------------------------
  input  wire                  can_rx,
  output wire                  can_tx
);

  // ------------------------------------------------------------------
  // Synchronized Resets
  // ------------------------------------------------------------------
  wire p_rst_sync;
  wire can_rst_sync;
  wire c_can_en;

  // Hold only the CAN protocol core in reset when c_can_en == 0;
  // keep both CDC bridges on can_rst_sync so config writes can re-enable it.
  wire can_core_rst_n = can_rst_sync & c_can_en;

  reset_sync u_pclk_reset_sync (
    .clk    (pclk),
    .arst_n (rst_n),
    .srst_n (p_rst_sync)
  );

  reset_sync u_can_reset_sync (
    .clk    (can_clk),
    .arst_n (rst_n),
    .srst_n (can_rst_sync)
  );

  // ------------------------------------------------------------------
  // PCLK-Domain Wires (can_apb_slave <-> apb_can_cdc / can_apb_cdc)
  // ------------------------------------------------------------------
  wire                        p_update;
  wire                        p_update_pending;

  wire                        p_can_en;
  wire [1:0]                  p_can_mode;
  wire [9:0]                  p_brp;
  wire [2:0]                  p_prop_seg;
  wire [2:0]                  p_phase_seg1;
  wire [2:0]                  p_phase_seg2;
  wire [1:0]                  p_sjw;
  wire                        p_filter0_en;
  wire                        p_filter1_en;
  wire                        p_filter0_ide;
  wire                        p_filter1_ide;
  wire [28:0]                 p_filter0_id;
  wire [28:0]                 p_filter1_id;
  wire [28:0]                 p_filter0_mask;
  wire [28:0]                 p_filter1_mask;

  wire                        p_tx_req;
  wire                        p_tx_pending;
  wire                        p_tx_ide;
  wire [28:0]                 p_tx_id;
  wire                        p_tx_rtr;
  wire [3:0]                  p_tx_dlc;
  wire [63:0]                 p_tx_data;

  wire                        p_read_en;
  wire [FIFO_WIDTH-1:0]       p_r_data;
  wire                        p_fifo_empty;
  wire                        p_fifo_full;
  wire [$clog2(FIFO_DEPTH):0] p_fifo_count;

  wire                        p_line_busy;
  wire                        p_rx_overflow;
  wire                        p_is_transmitting;

  wire [2:0]                  p_error_state;
  wire [8:0]                  p_tec;
  wire [8:0]                  p_rec;

  wire                        p_tx_done;
  wire                        p_arbitration_loss;
  wire                        p_crc_error;
  wire                        p_form_error;
  wire                        p_bit_error;
  wire                        p_stuff_error;
  wire                        p_ack_error;

  // ------------------------------------------------------------------
  // CAN_CLK-Domain Wires (apb_can_cdc / can_apb_cdc <-> can_controller)
  // ------------------------------------------------------------------
  wire [1:0]                  c_can_mode;
  wire [9:0]                  c_brp;
  wire [2:0]                  c_prop_seg;
  wire [2:0]                  c_phase_seg1;
  wire [2:0]                  c_phase_seg2;
  wire [1:0]                  c_sjw;
  wire                        c_filter0_en;
  wire                        c_filter1_en;
  wire                        c_filter0_ide;
  wire                        c_filter1_ide;
  wire [28:0]                 c_filter0_id;
  wire [28:0]                 c_filter1_id;
  wire [28:0]                 c_filter0_mask;
  wire [28:0]                 c_filter1_mask;

  wire                        c_tx_req;
  wire                        c_tx_ide;
  wire [28:0]                 c_tx_id;
  wire                        c_tx_rtr;
  wire [3:0]                  c_tx_dlc;
  wire [63:0]                 c_tx_data;

  wire                        c_rx_fifo_full;
  wire                        c_rx_fifo_wr_en;
  wire [FIFO_WIDTH-1:0]       c_rx_fifo_wdata;
  wire                        c_rx_overflow;

  wire                        c_line_busy;
  wire                        c_is_transmitting;
  wire [2:0]                  c_error_state;
  wire [8:0]                  c_tec;
  wire [8:0]                  c_rec;

  wire                        c_tx_done;
  wire                        c_arbitration_loss;
  wire                        c_crc_error;
  wire                        c_form_error;
  wire                        c_bit_error;
  wire                        c_stuff_error;
  wire                        c_ack_error;

  // ------------------------------------------------------------------
  // 1. APB4 Register Block & Multi-TX Priority Arbiter (PCLK Domain)
  // ------------------------------------------------------------------
  can_apb_slave #(
    .ADDR_WIDTH (ADDR_WIDTH),
    .FIFO_WIDTH (FIFO_WIDTH),
    .FIFO_DEPTH (FIFO_DEPTH)
  ) u_can_apb_slave (
    .pclk               (pclk),
    .p_rst_n            (p_rst_sync),

    .PADDR              (PADDR),
    .PSEL               (PSEL),
    .PENABLE            (PENABLE),
    .PWRITE             (PWRITE),
    .PWDATA             (PWDATA),
    .PSTRB              (PSTRB),

    .PRDATA             (PRDATA),
    .PREADY             (PREADY),
    .PSLVERR            (PSLVERR),

    .p_update           (p_update),
    .p_update_pending   (p_update_pending),

    .p_can_en           (p_can_en),
    .p_can_mode         (p_can_mode),
    .p_brp              (p_brp),
    .p_prop_seg         (p_prop_seg),
    .p_phase_seg1       (p_phase_seg1),
    .p_phase_seg2       (p_phase_seg2),
    .p_sjw              (p_sjw),
    .p_filter0_en       (p_filter0_en),
    .p_filter1_en       (p_filter1_en),
    .p_filter0_ide      (p_filter0_ide),
    .p_filter1_ide      (p_filter1_ide),
    .p_filter0_id       (p_filter0_id),
    .p_filter1_id       (p_filter1_id),
    .p_filter0_mask     (p_filter0_mask),
    .p_filter1_mask     (p_filter1_mask),

    .p_tx_req           (p_tx_req),
    .p_tx_pending       (p_tx_pending),
    .p_tx_ide           (p_tx_ide),
    .p_tx_id            (p_tx_id),
    .p_tx_rtr           (p_tx_rtr),
    .p_tx_dlc           (p_tx_dlc),
    .p_tx_data          (p_tx_data),

    .p_read_en          (p_read_en),
    .p_r_data           (p_r_data),
    .p_fifo_empty       (p_fifo_empty),
    .p_fifo_full        (p_fifo_full),
    .p_fifo_count       (p_fifo_count),

    .p_line_busy        (p_line_busy),
    .p_rx_overflow      (p_rx_overflow),
    .p_is_transmitting  (p_is_transmitting),

    .p_error_state      (p_error_state),
    .p_tec              (p_tec),
    .p_rec              (p_rec),

    .p_tx_done          (p_tx_done),
    .p_arbitration_loss (p_arbitration_loss),
    .p_crc_error        (p_crc_error),
    .p_form_error       (p_form_error),
    .p_bit_error        (p_bit_error),
    .p_stuff_error      (p_stuff_error),
    .p_ack_error        (p_ack_error)
  );

  // ------------------------------------------------------------------
  // 2. APB -> CAN CDC Bridge (Config Snapshot + TX Frame Handshake)
  // ------------------------------------------------------------------
  apb_can_cdc u_apb_can_cdc (
    .pclk             (pclk),
    .p_rst_n          (p_rst_sync),
    .can_clk          (can_clk),
    .can_rst_n        (can_rst_sync),

    .p_update         (p_update),
    .p_update_pending (p_update_pending),

    .p_can_en         (p_can_en),
    .p_can_mode       (p_can_mode),
    .p_brp            (p_brp),
    .p_prop_seg       (p_prop_seg),
    .p_phase_seg1     (p_phase_seg1),
    .p_phase_seg2     (p_phase_seg2),
    .p_sjw            (p_sjw),
    .p_filter0_en     (p_filter0_en),
    .p_filter1_en     (p_filter1_en),
    .p_filter0_ide    (p_filter0_ide),
    .p_filter1_ide    (p_filter1_ide),
    .p_filter0_id     (p_filter0_id),
    .p_filter1_id     (p_filter1_id),
    .p_filter0_mask   (p_filter0_mask),
    .p_filter1_mask   (p_filter1_mask),

    .c_can_en         (c_can_en),
    .c_can_mode       (c_can_mode),
    .c_brp            (c_brp),
    .c_prop_seg       (c_prop_seg),
    .c_phase_seg1     (c_phase_seg1),
    .c_phase_seg2     (c_phase_seg2),
    .c_sjw            (c_sjw),
    .c_filter0_en     (c_filter0_en),
    .c_filter1_en     (c_filter1_en),
    .c_filter0_ide    (c_filter0_ide),
    .c_filter1_ide    (c_filter1_ide),
    .c_filter0_id     (c_filter0_id),
    .c_filter1_id     (c_filter1_id),
    .c_filter0_mask   (c_filter0_mask),
    .c_filter1_mask   (c_filter1_mask),

    .p_tx_req         (p_tx_req),
    .p_tx_pending     (p_tx_pending),

    .p_tx_ide         (p_tx_ide),
    .p_tx_id          (p_tx_id),
    .p_tx_rtr         (p_tx_rtr),
    .p_tx_dlc         (p_tx_dlc),
    .p_tx_data        (p_tx_data),

    .c_tx_done        (c_tx_done), // Clears c_tx_req for HW auto-retransmission
    .c_tx_req         (c_tx_req),

    .c_tx_ide         (c_tx_ide),
    .c_tx_id          (c_tx_id),
    .c_tx_rtr         (c_tx_rtr),
    .c_tx_dlc         (c_tx_dlc),
    .c_tx_data        (c_tx_data)
  );

  // ------------------------------------------------------------------
  // 3. CAN -> APB CDC Bridge (Async RX FIFO + Status/Event Sync)
  // ------------------------------------------------------------------
  can_apb_cdc #(
    .FIFO_WIDTH (FIFO_WIDTH),
    .FIFO_DEPTH (FIFO_DEPTH)
  ) u_can_apb_cdc (
    .can_clk            (can_clk),
    .can_rst_n          (can_rst_sync),
    .pclk               (pclk),
    .p_rst_n            (p_rst_sync),

    .c_write_en         (c_rx_fifo_wr_en),
    .c_w_data           (c_rx_fifo_wdata),
    .c_fifo_full        (c_rx_fifo_full),

    .p_read_en          (p_read_en),
    .p_r_data           (p_r_data),
    .p_fifo_empty       (p_fifo_empty),
    .p_fifo_full        (p_fifo_full),
    .p_fifo_count       (p_fifo_count),

    .c_line_busy        (c_line_busy),
    .c_rx_overflow      (c_rx_overflow),
    .c_is_transmitting  (c_is_transmitting),

    .p_line_busy        (p_line_busy),
    .p_rx_overflow      (p_rx_overflow),
    .p_is_transmitting  (p_is_transmitting),

    .c_error_state      (c_error_state),
    .c_tec              (c_tec),
    .c_rec              (c_rec),

    .p_error_state      (p_error_state),
    .p_tec              (p_tec),
    .p_rec              (p_rec),

    .c_tx_done          (c_tx_done),
    .c_arbitration_loss (c_arbitration_loss),
    .c_crc_error        (c_crc_error),
    .c_form_error       (c_form_error),
    .c_bit_error        (c_bit_error),
    .c_stuff_error      (c_stuff_error),
    .c_ack_error        (c_ack_error),

    .p_tx_done          (p_tx_done),
    .p_arbitration_loss (p_arbitration_loss),
    .p_crc_error        (p_crc_error),
    .p_form_error       (p_form_error),
    .p_bit_error        (p_bit_error),
    .p_stuff_error      (p_stuff_error),
    .p_ack_error        (p_ack_error)
  );

  // ------------------------------------------------------------------
  // 4. CAN 2.0B Protocol Engine & Acceptance Filter (CAN_CLK Domain)
  // ------------------------------------------------------------------
  can_controller u_can_controller (
    .clk              (can_clk),
    .rst_n            (can_core_rst_n),
    .can_rx           (can_rx),
    .can_tx           (can_tx),

    .can_mode         (c_can_mode),

    .brp              (c_brp),
    .prop_seg         (c_prop_seg),
    .phase_seg1       (c_phase_seg1),
    .phase_seg2       (c_phase_seg2),
    .sjw              (c_sjw),

    .filter0_enable   (c_filter0_en),
    .filter1_enable   (c_filter1_en),
    .filter0_ide      (c_filter0_ide),
    .filter1_ide      (c_filter1_ide),
    .filter0_id       (c_filter0_id),
    .filter1_id       (c_filter1_id),
    .filter0_mask     (c_filter0_mask),
    .filter1_mask     (c_filter1_mask),

    .tx_request       (c_tx_req),
    .tx_id            (c_tx_id),
    .tx_ide           (c_tx_ide),
    .tx_rtr           (c_tx_rtr),
    .tx_dlc           (c_tx_dlc),
    .tx_data          (c_tx_data),
    .tx_done          (c_tx_done),

    // Parsed fields are packed into rx_fifo_wdata by acceptance_filter
    .rx_id            (),
    .rx_ide           (),
    .rx_rtr           (),
    .rx_dlc           (),
    .rx_data          (),
    .rx_done          (),
    .rx_fifo_full     (c_rx_fifo_full),
    .rx_fifo_wr_en    (c_rx_fifo_wr_en),
    .rx_fifo_wdata    (c_rx_fifo_wdata),
    .rx_overflow      (c_rx_overflow),

    .line_busy        (c_line_busy),
    .is_transmitting  (c_is_transmitting),
    .error_state      (c_error_state),
    .tec              (c_tec),
    .rec              (c_rec),
    .arbitration_loss (c_arbitration_loss),
    .crc_error        (c_crc_error),
    .form_error       (c_form_error),
    .bit_error        (c_bit_error),
    .stuff_error      (c_stuff_error),
    .ack_error        (c_ack_error)
  );

endmodule
