module can_apb_slave #(
  parameter ADDR_WIDTH = 12,
  parameter FIFO_WIDTH = 131,
  parameter FIFO_DEPTH = 8
)(
  // ------------------------------------------------------------------
  // 1. Clock, Reset & APB4 Slave Interface (PCLK Domain)
  // ------------------------------------------------------------------
  input  wire                        pclk,
  input  wire                        p_rst_n,

  input  wire [ADDR_WIDTH-1:0]       PADDR,
  input  wire                        PSEL,
  input  wire                        PENABLE,
  input  wire                        PWRITE,
  input  wire [31:0]                 PWDATA,
  input  wire [3:0]                  PSTRB,

  output reg  [31:0]                 PRDATA,
  output wire                        PREADY,
  output wire                        PSLVERR,

  // ------------------------------------------------------------------
  // 2. Config & TX Interface (to/from apb_can_cdc)
  // ------------------------------------------------------------------
  output reg                         p_update,
  input  wire                        p_update_pending,

  output wire                        p_can_en,
  output wire [1:0]                  p_can_mode,
  output wire [9:0]                  p_brp,
  output wire [2:0]                  p_prop_seg,
  output wire [2:0]                  p_phase_seg1,
  output wire [2:0]                  p_phase_seg2,
  output wire [1:0]                  p_sjw,
  output wire                        p_filter0_en,
  output wire                        p_filter1_en,
  output wire                        p_filter0_ide,
  output wire                        p_filter1_ide,
  output wire [28:0]                 p_filter0_id,
  output wire [28:0]                 p_filter1_id,
  output wire [28:0]                 p_filter0_mask,
  output wire [28:0]                 p_filter1_mask,

  output reg                         p_tx_req,
  input  wire                        p_tx_pending,
  output reg                         p_tx_ide,
  output reg  [28:0]                 p_tx_id,
  output reg                         p_tx_rtr,
  output reg  [3:0]                  p_tx_dlc,
  output reg  [63:0]                 p_tx_data,

  // ------------------------------------------------------------------
  // 3. RX FIFO & Status/Event Interface (to/from can_apb_cdc)
  // ------------------------------------------------------------------
  output wire                        p_read_en,
  input  wire [FIFO_WIDTH-1:0]       p_r_data,
  input  wire                        p_fifo_empty,
  input  wire                        p_fifo_full,
  input  wire [$clog2(FIFO_DEPTH):0] p_fifo_count,

  input  wire                        p_line_busy,
  input  wire                        p_rx_overflow,
  input  wire                        p_is_transmitting,

  input  wire [2:0]                  p_error_state,
  input  wire [8:0]                  p_tec,
  input  wire [7:0]                  p_rec,

  input  wire                        p_tx_done,
  input  wire                        p_arbitration_loss,
  input  wire                        p_crc_error,
  input  wire                        p_form_error,
  input  wire                        p_bit_error,
  input  wire                        p_stuff_error,
  input  wire                        p_ack_error
);

  // ------------------------------------------------------------------
  // Constants & Register Offsets (40 word-aligned regs: 0x000 - 0x09C)
  // ------------------------------------------------------------------
  localparam [31:0] VERSION_VAL = 32'h0100_2001;
  localparam [2:0]  BUS_OFF     = 3'd2;
  localparam        COUNT_W     = $clog2(FIFO_DEPTH) + 1;

  // Legacy V3.0 range (0x000 - 0x068)
  localparam [ADDR_WIDTH-1:0] ADDR_VERSION      = 12'h000;
  localparam [ADDR_WIDTH-1:0] ADDR_CONTROL      = 12'h004;
  localparam [ADDR_WIDTH-1:0] ADDR_STATUS       = 12'h008;
  localparam [ADDR_WIDTH-1:0] ADDR_ERROR_STATUS = 12'h00C;
  localparam [ADDR_WIDTH-1:0] ADDR_BRP          = 12'h010;
  localparam [ADDR_WIDTH-1:0] ADDR_SEGMENTS     = 12'h014;
  localparam [ADDR_WIDTH-1:0] ADDR_SJW_CONTROL  = 12'h018;
  localparam [ADDR_WIDTH-1:0] ADDR_TX_ID        = 12'h01C; // aliases MB0_ID
  localparam [ADDR_WIDTH-1:0] ADDR_TX_CTRL      = 12'h020; // aliases MB0_CTRL
  localparam [ADDR_WIDTH-1:0] ADDR_TX_DATA_LO   = 12'h024; // aliases MB0_DATA_LO
  localparam [ADDR_WIDTH-1:0] ADDR_TX_DATA_HI   = 12'h028; // aliases MB0_DATA_HI
  localparam [ADDR_WIDTH-1:0] ADDR_TX_COMMAND   = 12'h02C; // aliases MB0_CMD
  localparam [ADDR_WIDTH-1:0] ADDR_TX_STATUS    = 12'h030;
  localparam [ADDR_WIDTH-1:0] ADDR_RX_STATUS    = 12'h034;
  localparam [ADDR_WIDTH-1:0] ADDR_RX_ID        = 12'h038;
  localparam [ADDR_WIDTH-1:0] ADDR_RX_CTRL      = 12'h03C;
  localparam [ADDR_WIDTH-1:0] ADDR_RX_DATA_LO   = 12'h040;
  localparam [ADDR_WIDTH-1:0] ADDR_RX_DATA_HI   = 12'h044;
  localparam [ADDR_WIDTH-1:0] ADDR_RX_COMMAND   = 12'h048;
  localparam [ADDR_WIDTH-1:0] ADDR_FILTER0_ID   = 12'h04C;
  localparam [ADDR_WIDTH-1:0] ADDR_FILTER0_MASK = 12'h050;
  localparam [ADDR_WIDTH-1:0] ADDR_FILTER0_CTRL = 12'h054;
  localparam [ADDR_WIDTH-1:0] ADDR_FILTER1_ID   = 12'h058;
  localparam [ADDR_WIDTH-1:0] ADDR_FILTER1_MASK = 12'h05C;
  localparam [ADDR_WIDTH-1:0] ADDR_FILTER1_CTRL = 12'h060;
  localparam [ADDR_WIDTH-1:0] ADDR_TEC          = 12'h064;
  localparam [ADDR_WIDTH-1:0] ADDR_REC          = 12'h068;

  // Extension range (0x06C - 0x09C)
  localparam [ADDR_WIDTH-1:0] ADDR_RX_TIMESTAMP = 12'h06C;
  localparam [ADDR_WIDTH-1:0] ADDR_EVENT_STATUS = 12'h070;
  localparam [ADDR_WIDTH-1:0] ADDR_TX_MB_STATUS = 12'h074;
  localparam [ADDR_WIDTH-1:0] ADDR_MB1_ID       = 12'h078;
  localparam [ADDR_WIDTH-1:0] ADDR_MB1_CTRL     = 12'h07C;
  localparam [ADDR_WIDTH-1:0] ADDR_MB1_DATA_LO  = 12'h080;
  localparam [ADDR_WIDTH-1:0] ADDR_MB1_DATA_HI  = 12'h084;
  localparam [ADDR_WIDTH-1:0] ADDR_MB1_CMD      = 12'h088;
  localparam [ADDR_WIDTH-1:0] ADDR_MB2_ID       = 12'h08C;
  localparam [ADDR_WIDTH-1:0] ADDR_MB2_CTRL     = 12'h090;
  localparam [ADDR_WIDTH-1:0] ADDR_MB2_DATA_LO  = 12'h094;
  localparam [ADDR_WIDTH-1:0] ADDR_MB2_DATA_HI  = 12'h098;
  localparam [ADDR_WIDTH-1:0] ADDR_MB2_CMD      = 12'h09C;

  localparam [ADDR_WIDTH-1:0] ADDR_MAX          = 12'h09C;

  // Reserved-bit masks (strict PSLVERR checking)
  localparam [31:0] RSVD_CONTROL = 32'hFFFF_FFF8;
  localparam [31:0] RSVD_SJW     = 32'hFFFF_FFF0;
  localparam [31:0] RSVD_ID      = 32'hE000_0000;
  localparam [31:0] RSVD_CTRL    = 32'hFFFF_FFC0;
  localparam [31:0] RSVD_CMD     = 32'hFFFF_FFFE;
  localparam [31:0] RSVD_FCTRL   = 32'hFFFF_FFFC;
  localparam [31:0] RSVD_EVENT   = 32'hFFFF_FF80;

  // Last-error type codes
  localparam [3:0] ERR_NONE  = 4'd0;
  localparam [3:0] ERR_BIT   = 4'd1;
  localparam [3:0] ERR_STUFF = 4'd2;
  localparam [3:0] ERR_CRC   = 4'd3;
  localparam [3:0] ERR_FORM  = 4'd4;
  localparam [3:0] ERR_ACK   = 4'd5;
  localparam [3:0] ERR_ARB   = 4'd6;

  // ------------------------------------------------------------------
  // Writable / Config / Mailbox Registers (direct UVM backdoor paths)
  // ------------------------------------------------------------------
  reg [31:0] control_reg;      // 0x004: [2:0] implemented (pulse p_update after poke)
  reg [31:0] brp_reg;          // 0x010: valid 1..1024
  reg [31:0] seg_reg;          // 0x014: [23:0] implemented (PROP/PH1/PH2, 1..8 each)
  reg [31:0] sjw_reg;          // 0x018: [3:0] implemented (1..4)

  reg [31:0] filter0_id_reg;   // 0x04C: [28:0] implemented
  reg [31:0] filter0_mask_reg; // 0x050: [28:0] implemented
  reg [31:0] filter0_ctrl_reg; // 0x054: [1:0] implemented
  reg [31:0] filter1_id_reg;   // 0x058: [28:0] implemented
  reg [31:0] filter1_mask_reg; // 0x05C: [28:0] implemented
  reg [31:0] filter1_ctrl_reg; // 0x060: [1:0] implemented

  // 3 TX mailboxes (right-justified DLC-relative byte order:
  // e.g. DLC=3 -> bytes [23:16], [15:8], [7:0])
  reg [31:0] mb0_id;           // 0x01C: [28:0] implemented (legacy TX_ID)
  reg [31:0] mb0_ctrl;         // 0x020: [5:0] implemented  (legacy TX_CTRL)
  reg [31:0] mb0_data_lo;      // 0x024: [31:0]             (legacy TX_DATA_LO)
  reg [31:0] mb0_data_hi;      // 0x028: [31:0]             (legacy TX_DATA_HI)

  reg [31:0] mb1_id;           // 0x078: [28:0] implemented
  reg [31:0] mb1_ctrl;         // 0x07C: [5:0] implemented
  reg [31:0] mb1_data_lo;      // 0x080: [31:0]
  reg [31:0] mb1_data_hi;      // 0x084: [31:0]

  reg [31:0] mb2_id;           // 0x08C: [28:0] implemented
  reg [31:0] mb2_ctrl;         // 0x090: [5:0] implemented
  reg [31:0] mb2_data_lo;      // 0x094: [31:0]
  reg [31:0] mb2_data_hi;      // 0x098: [31:0]

  // ------------------------------------------------------------------
  // Local RO Mirror Registers (drive PRDATA & support backdoor peeks)
  // ------------------------------------------------------------------
  reg [31:0] status_reg;       // 0x008: [10:0] active
  reg [31:0] error_status_reg; // 0x00C: [7:0] active
  reg [31:0] tx_status_reg;    // 0x030: [5:0] active
  reg [31:0] rx_status_reg;    // 0x034: [10:0] active (reset 0x0100: RX_EMPTY=1)
  reg [31:0] rx_id_reg;        // 0x038: [28:0] active
  reg [31:0] rx_ctrl_reg;      // 0x03C: [5:0] active
  reg [31:0] rx_data_lo_reg;   // 0x040: [31:0]
  reg [31:0] rx_data_hi_reg;   // 0x044: [31:0]
  reg [31:0] tec_reg;          // 0x064: [8:0] active
  reg [31:0] rec_reg;          // 0x068: [7:0] active
  reg [31:0] rx_ts_reg;        // 0x06C: [31:0]
  reg [31:0] tx_mb_status_reg; // 0x074: [17:0] active

  // Internal mailbox arbiter & sticky tracking
  reg [2:0]  mb_pending;
  reg [2:0]  mb_active;
  reg [1:0]  active_mb;
  reg [2:0]  mb_tx_done;
  reg [2:0]  mb_dropped;

  reg        tx0_done;
  reg        tx0_ack_rcvd;
  reg        tx0_arb_lost;
  reg        tx0_err;

  reg [6:0]  event_status;     // 0x070: R/W1C [6:0] active
  reg        last_error_valid;
  reg [3:0]  last_error_type;

  // ------------------------------------------------------------------
  // Direct Outputs & N-1 Timing Translation (for apb_can_cdc)
  // ------------------------------------------------------------------
  assign PREADY = 1'b1; // Zero-wait-state APB4 slave

  wire can_en      = control_reg[0];
  wire listen_only = control_reg[2];

  assign p_can_en   = can_en;
  assign p_can_mode = control_reg[2:1]; // 00=NORMAL, 01=LOOPBACK, 10=LISTEN_ONLY

  wire [31:0] brp_m1  = brp_reg        - 32'd1;
  wire [7:0]  prop_m1 = seg_reg[7:0]   - 8'd1;
  wire [7:0]  ph1_m1  = seg_reg[15:8]  - 8'd1;
  wire [7:0]  ph2_m1  = seg_reg[23:16] - 8'd1;
  wire [3:0]  sjw_m1  = sjw_reg[3:0]   - 4'd1;

  assign p_brp        = brp_m1[9:0];
  assign p_prop_seg   = prop_m1[2:0];
  assign p_phase_seg1 = ph1_m1[2:0];
  assign p_phase_seg2 = ph2_m1[2:0];
  assign p_sjw        = sjw_m1[1:0];

  assign p_filter0_en   = filter0_ctrl_reg[0];
  assign p_filter0_ide  = filter0_ctrl_reg[1];
  assign p_filter0_id   = filter0_id_reg[28:0];
  assign p_filter0_mask = filter0_mask_reg[28:0];

  assign p_filter1_en   = filter1_ctrl_reg[0];
  assign p_filter1_ide  = filter1_ctrl_reg[1];
  assign p_filter1_id   = filter1_id_reg[28:0];
  assign p_filter1_mask = filter1_mask_reg[28:0];

  wire tx_in_flight = (|mb_active);
  wire cfg_cdc_busy = p_update_pending || p_update;
  wire cfg_locked   = can_en || cfg_cdc_busy;

  // RX FIFO unpacking: {id[28:0], ide, rtr, dlc[3:0], data[63:0], ts[31:0]}
  wire [28:0] rx_id_head   = p_r_data[130:102];
  wire        rx_ide_head  = p_r_data[101];
  wire        rx_rtr_head  = p_r_data[100];
  wire [3:0]  rx_dlc_head  = p_r_data[99:96];
  wire [31:0] rx_data_hi_h = p_r_data[95:64];
  wire [31:0] rx_data_lo_h = p_r_data[63:32];
  wire [31:0] rx_ts_head   = p_r_data[31:0];

  wire [7:0] rx_fifo_count_ext;
  generate
    if (COUNT_W >= 8) begin : gen_cnt_trunc
      assign rx_fifo_count_ext = p_fifo_count[7:0];
    end else begin : gen_cnt_pad
      assign rx_fifo_count_ext = {{(8-COUNT_W){1'b0}}, p_fifo_count};
    end
  endgenerate

  // Combined bit-timing validity check (evaluated on CAN_ENABLE 0 -> 1)
  wire [7:0] prop_val = seg_reg[7:0];
  wire [7:0] ph1_val  = seg_reg[15:8];
  wire [7:0] ph2_val  = seg_reg[23:16];
  wire [3:0] sjw_val  = sjw_reg[3:0];
  wire [9:0] tq_bit   = 10'd1 + {2'd0, prop_val} + {2'd0, ph1_val} + {2'd0, ph2_val};

  wire timing_valid =
    (brp_reg  >= 32'd1) && (brp_reg  <= 32'd1024) &&
    (prop_val >= 8'd1)  && (prop_val <= 8'd8)     &&
    (ph1_val  >= 8'd1)  && (ph1_val  <= 8'd8)     &&
    (ph2_val  >= 8'd1)  && (ph2_val  <= 8'd8)     &&
    (tq_bit   >= 10'd8) && (tq_bit   <= 10'd25)   &&
    (sjw_val  >= 4'd1)  && (sjw_val  <= 4'd4)     &&
    ({4'd0, sjw_val} <= ph1_val) &&
    ({4'd0, sjw_val} <= ph2_val);

  // ------------------------------------------------------------------
  // APB4 Address Decode, PSTRB Merge & PSLVERR Validation
  // ------------------------------------------------------------------
  wire apb_access     = PSEL && PENABLE;
  wire apb_write      = apb_access && PWRITE;
  wire apb_read       = apb_access && !PWRITE;

  wire addr_unaligned = (PADDR[1:0] != 2'b00);
  wire addr_err       = addr_unaligned || (PADDR > ADDR_MAX);

  wire [31:0] strb_mask = {
    {8{PSTRB[3]}},
    {8{PSTRB[2]}},
    {8{PSTRB[1]}},
    {8{PSTRB[0]}}
  };
  wire [31:0] cmd_wdata = PWDATA & strb_mask;

  wire seg_lane_err =
    (PSTRB[0] && ((PWDATA[7:0]   == 8'd0) || (PWDATA[7:0]   > 8'd8))) ||
    (PSTRB[1] && ((PWDATA[15:8]  == 8'd0) || (PWDATA[15:8]  > 8'd8))) ||
    (PSTRB[2] && ((PWDATA[23:16] == 8'd0) || (PWDATA[23:16] > 8'd8))) ||
    (PSTRB[3] && (PWDATA[31:24]  != 8'd0));

  reg [31:0] wr_next_data;
  reg        wr_err;
  reg        rd_err;

  always @(*) begin
    wr_next_data = 32'd0;
    wr_err       = 1'b0;
    rd_err       = 1'b0;

    if (!addr_err) begin
      case (PADDR)
        // Read-only registers (writes with |PSTRB rejected)
        ADDR_VERSION,
        ADDR_STATUS,
        ADDR_ERROR_STATUS,
        ADDR_TX_STATUS,
        ADDR_RX_STATUS,
        ADDR_TEC,
        ADDR_REC,
        ADDR_TX_MB_STATUS: begin
          wr_err = 1'b1;
        end

        // RX head registers: rd_err tracks rx_status_reg[8] so PSLVERR matches
        // the exact same snapshot held in rx_id_reg..rx_ts_reg
        ADDR_RX_ID,
        ADDR_RX_CTRL,
        ADDR_RX_DATA_LO,
        ADDR_RX_DATA_HI,
        ADDR_RX_TIMESTAMP: begin
          wr_err = 1'b1;
          rd_err = rx_status_reg[8];
        end

        // CONTROL
        ADDR_CONTROL: begin
          wr_next_data = (control_reg & ~strb_mask) | cmd_wdata;
          wr_err =
            cfg_cdc_busy ||
            ((wr_next_data & RSVD_CONTROL) != 32'd0) ||
            (wr_next_data[2:1] == 2'b11) ||
            (can_en && !wr_next_data[0] && (p_line_busy || tx_in_flight)) ||
            ((wr_next_data[2:1] != control_reg[2:1]) && (p_line_busy || tx_in_flight)) ||
            ((!can_en && wr_next_data[0]) && !timing_valid);
        end

        // Bit timing registers
        ADDR_BRP: begin
          wr_next_data = (brp_reg & ~strb_mask) | cmd_wdata;
          wr_err = cfg_locked || (wr_next_data == 32'd0) || (wr_next_data > 32'd1024);
        end

        ADDR_SEGMENTS: begin
          wr_next_data = (seg_reg & ~strb_mask) | cmd_wdata;
          wr_err = cfg_locked || seg_lane_err;
        end

        ADDR_SJW_CONTROL: begin
          wr_next_data = (sjw_reg & ~strb_mask) | cmd_wdata;
          wr_err =
            cfg_locked ||
            ((wr_next_data & RSVD_SJW) != 32'd0) ||
            (wr_next_data[3:0] == 4'd0) ||
            (wr_next_data[3:0] > 4'd4);
        end

        // Acceptance filters
        ADDR_FILTER0_ID: begin
          wr_next_data = (filter0_id_reg & ~strb_mask) | cmd_wdata;
          wr_err = cfg_locked || ((wr_next_data & RSVD_ID) != 32'd0);
        end
        ADDR_FILTER0_MASK: begin
          wr_next_data = (filter0_mask_reg & ~strb_mask) | cmd_wdata;
          wr_err = cfg_locked || ((wr_next_data & RSVD_ID) != 32'd0);
        end
        ADDR_FILTER0_CTRL: begin
          wr_next_data = (filter0_ctrl_reg & ~strb_mask) | cmd_wdata;
          wr_err = cfg_locked || ((wr_next_data & RSVD_FCTRL) != 32'd0);
        end
        ADDR_FILTER1_ID: begin
          wr_next_data = (filter1_id_reg & ~strb_mask) | cmd_wdata;
          wr_err = cfg_locked || ((wr_next_data & RSVD_ID) != 32'd0);
        end
        ADDR_FILTER1_MASK: begin
          wr_next_data = (filter1_mask_reg & ~strb_mask) | cmd_wdata;
          wr_err = cfg_locked || ((wr_next_data & RSVD_ID) != 32'd0);
        end
        ADDR_FILTER1_CTRL: begin
          wr_next_data = (filter1_ctrl_reg & ~strb_mask) | cmd_wdata;
          wr_err = cfg_locked || ((wr_next_data & RSVD_FCTRL) != 32'd0);
        end

        // TX Mailbox 0 (legacy TX_*; BUS_OFF submission intentionally allowed)
        ADDR_TX_ID: begin
          wr_next_data = (mb0_id & ~strb_mask) | cmd_wdata;
          wr_err = mb_pending[0] || mb_active[0] || ((wr_next_data & RSVD_ID) != 32'd0);
        end
        ADDR_TX_CTRL: begin
          wr_next_data = (mb0_ctrl & ~strb_mask) | cmd_wdata;
          wr_err =
            mb_pending[0] || mb_active[0] ||
            ((wr_next_data & RSVD_CTRL) != 32'd0) ||
            (wr_next_data[5:2] > 4'd8);
        end
        ADDR_TX_DATA_LO: begin
          wr_next_data = (mb0_data_lo & ~strb_mask) | cmd_wdata;
          wr_err = mb_pending[0] || mb_active[0];
        end
        ADDR_TX_DATA_HI: begin
          wr_next_data = (mb0_data_hi & ~strb_mask) | cmd_wdata;
          wr_err = mb_pending[0] || mb_active[0];
        end
        ADDR_TX_COMMAND: begin
          wr_err =
            ((cmd_wdata & RSVD_CMD) != 32'd0) ||
            (cmd_wdata[0] && (mb_pending[0] || mb_active[0] || !can_en || listen_only || (mb0_ctrl[5:2] > 4'd8)));
        end

        // TX Mailbox 1
        ADDR_MB1_ID: begin
          wr_next_data = (mb1_id & ~strb_mask) | cmd_wdata;
          wr_err = mb_pending[1] || mb_active[1] || ((wr_next_data & RSVD_ID) != 32'd0);
        end
        ADDR_MB1_CTRL: begin
          wr_next_data = (mb1_ctrl & ~strb_mask) | cmd_wdata;
          wr_err =
            mb_pending[1] || mb_active[1] ||
            ((wr_next_data & RSVD_CTRL) != 32'd0) ||
            (wr_next_data[5:2] > 4'd8);
        end
        ADDR_MB1_DATA_LO: begin
          wr_next_data = (mb1_data_lo & ~strb_mask) | cmd_wdata;
          wr_err = mb_pending[1] || mb_active[1];
        end
        ADDR_MB1_DATA_HI: begin
          wr_next_data = (mb1_data_hi & ~strb_mask) | cmd_wdata;
          wr_err = mb_pending[1] || mb_active[1];
        end
        ADDR_MB1_CMD: begin
          wr_err =
            ((cmd_wdata & RSVD_CMD) != 32'd0) ||
            (cmd_wdata[0] && (mb_pending[1] || mb_active[1] || !can_en || listen_only || (mb1_ctrl[5:2] > 4'd8)));
        end

        // TX Mailbox 2
        ADDR_MB2_ID: begin
          wr_next_data = (mb2_id & ~strb_mask) | cmd_wdata;
          wr_err = mb_pending[2] || mb_active[2] || ((wr_next_data & RSVD_ID) != 32'd0);
        end
        ADDR_MB2_CTRL: begin
          wr_next_data = (mb2_ctrl & ~strb_mask) | cmd_wdata;
          wr_err =
            mb_pending[2] || mb_active[2] ||
            ((wr_next_data & RSVD_CTRL) != 32'd0) ||
            (wr_next_data[5:2] > 4'd8);
        end
        ADDR_MB2_DATA_LO: begin
          wr_next_data = (mb2_data_lo & ~strb_mask) | cmd_wdata;
          wr_err = mb_pending[2] || mb_active[2];
        end
        ADDR_MB2_DATA_HI: begin
          wr_next_data = (mb2_data_hi & ~strb_mask) | cmd_wdata;
          wr_err = mb_pending[2] || mb_active[2];
        end
        ADDR_MB2_CMD: begin
          wr_err =
            ((cmd_wdata & RSVD_CMD) != 32'd0) ||
            (cmd_wdata[0] && (mb_pending[2] || mb_active[2] || !can_en || listen_only || (mb2_ctrl[5:2] > 4'd8)));
        end

        // RX FIFO pop command (uses live p_fifo_empty to match async_fifo r_en timing)
        ADDR_RX_COMMAND: begin
          wr_err = ((cmd_wdata & RSVD_CMD) != 32'd0) || (cmd_wdata[0] && p_fifo_empty);
        end

        // R/W1C Event Status
        ADDR_EVENT_STATUS: begin
          wr_err = ((cmd_wdata & RSVD_EVENT) != 32'd0);
        end

        default: begin
          wr_err = 1'b1;
        end
      endcase
    end
  end

  wire wr_en     = apb_write && (|PSTRB) && !addr_err;
  wire wr_accept = wr_en && !wr_err;

  assign PSLVERR   = apb_access && (addr_err || (apb_read && rd_err) || (wr_en && wr_err));
  assign p_read_en = wr_accept && (PADDR == ADDR_RX_COMMAND) && cmd_wdata[0];

  // ------------------------------------------------------------------
  // Multi-TX Priority Arbiter (Exact CAN 2.0B Wire-Order Priority)
  // Key = {base_id[10:0], srr_or_rtr, ide, ext_id[17:0], rtr_ext}
  // Lowest unsigned value wins; exact ties break MB0 > MB1 > MB2.
  // ------------------------------------------------------------------
  function automatic [31:0] can_arb_key;
    input [28:0] id;
    input        ide;
    input        rtr;
    begin
      if (!ide)
        can_arb_key = {id[10:0], rtr, 1'b0, 18'd0, 1'b0};
      else
        can_arb_key = {id[28:18], 1'b1, 1'b1, id[17:0], rtr};
    end
  endfunction

  wire [31:0] mb0_key = can_arb_key(mb0_id[28:0], mb0_ctrl[0], mb0_ctrl[1]);
  wire [31:0] mb1_key = can_arb_key(mb1_id[28:0], mb1_ctrl[0], mb1_ctrl[1]);
  wire [31:0] mb2_key = can_arb_key(mb2_id[28:0], mb2_ctrl[0], mb2_ctrl[1]);

  reg        arb_valid;
  reg [1:0]  win_mb;
  wire mb0_beats_1 = !mb_pending[1] || (mb0_key <= mb1_key);
  wire mb0_beats_2 = !mb_pending[2] || (mb0_key <= mb2_key);
  wire mb1_beats_2 = !mb_pending[2] || (mb1_key <= mb2_key);

  always @(*) begin
    if (mb_pending[0] && mb0_beats_1 && mb0_beats_2) begin
      arb_valid = 1'b1;
      win_mb    = 2'd0;
    end else if (mb_pending[1] && mb1_beats_2) begin
      arb_valid = 1'b1;
      win_mb    = 2'd1;
    end else if (mb_pending[2]) begin
      arb_valid = 1'b1;
      win_mb    = 2'd2;
    end else begin
      arb_valid = 1'b0;
      win_mb    = 2'd0;
    end
  end

  wire [6:0] event_pulses = {
    p_bit_error,
    p_form_error,
    p_stuff_error,
    p_crc_error,
    p_ack_error,
    p_arbitration_loss,
    p_tx_done
  };
  wire any_can_error = p_ack_error | p_crc_error | p_stuff_error | p_form_error | p_bit_error;

  wire       w1c_event_hit  = wr_accept && (PADDR == ADDR_EVENT_STATUS);
  wire [6:0] event_clr_mask = w1c_event_hit ? cmd_wdata[6:0] : 7'd0;

  // ------------------------------------------------------------------
  // Next-State Logic for Events, Arbiter & Lockstep RO Mirror Regs
  // ------------------------------------------------------------------
  reg [2:0] mb_pending_next;
  reg [2:0] mb_active_next;
  reg [1:0] active_mb_next;
  reg [2:0] mb_tx_done_next;
  reg [2:0] mb_dropped_next;

  reg       tx0_done_next;
  reg       tx0_ack_rcvd_next;
  reg       tx0_arb_lost_next;
  reg       tx0_err_next;

  reg [6:0] event_status_next;
  reg       last_error_valid_next;
  reg [3:0] last_error_type_next;

  reg       tx_launch_en;

  always @(*) begin
    mb_pending_next       = mb_pending;
    mb_active_next        = mb_active;
    active_mb_next        = active_mb;
    mb_tx_done_next       = mb_tx_done;
    mb_dropped_next       = mb_dropped;

    tx0_done_next         = tx0_done;
    tx0_ack_rcvd_next     = tx0_ack_rcvd;
    tx0_arb_lost_next     = tx0_arb_lost;
    tx0_err_next          = tx0_err;

    last_error_valid_next = last_error_valid;
    last_error_type_next  = last_error_type;

    // R/W1C event status (HW event set wins tie over simultaneous W1C clear)
    event_status_next     = (event_status & ~event_clr_mask) | event_pulses;

    tx_launch_en          = 1'b0;

    // Last-error record (priority: bit > stuff > crc > form > ack > arb_lost)
    if (p_bit_error) begin
      last_error_valid_next = 1'b1;
      last_error_type_next  = ERR_BIT;
    end else if (p_stuff_error) begin
      last_error_valid_next = 1'b1;
      last_error_type_next  = ERR_STUFF;
    end else if (p_crc_error) begin
      last_error_valid_next = 1'b1;
      last_error_type_next  = ERR_CRC;
    end else if (p_form_error) begin
      last_error_valid_next = 1'b1;
      last_error_type_next  = ERR_FORM;
    end else if (p_ack_error) begin
      last_error_valid_next = 1'b1;
      last_error_type_next  = ERR_ACK;
    end else if (p_arbitration_loss) begin
      last_error_valid_next = 1'b1;
      last_error_type_next  = ERR_ARB;
    end

    // Legacy MB0 arbitration-loss and error sticky flags
    if (mb_active[0]) begin
      if (p_arbitration_loss)
        tx0_arb_lost_next = 1'b1;
      if (any_can_error)
        tx0_err_next = 1'b1;
    end

    // Active TX completion, LISTEN_ONLY safety drop, or next mailbox dispatch
    if (p_tx_done && tx_in_flight) begin
      mb_active_next             = 3'b000;
      mb_tx_done_next[active_mb] = 1'b1;
      if (mb_active[0]) begin
        tx0_done_next     = 1'b1;
        tx0_ack_rcvd_next = 1'b1;
      end
    end else if (listen_only && tx_in_flight && !p_tx_pending) begin
      mb_active_next             = 3'b000;
      mb_dropped_next[active_mb] = 1'b1;
    end else if (can_en && !listen_only && (p_error_state != BUS_OFF) &&
                 !tx_in_flight && !p_tx_pending && !p_tx_req && arb_valid) begin
      tx_launch_en            = 1'b1;
      mb_pending_next[win_mb] = 1'b0;
      mb_active_next[win_mb]  = 1'b1;
      active_mb_next          = win_mb;
    end

    // Mailbox submit commands (wr_err ensures submitted mailbox is not busy/pending)
    if (wr_accept && cmd_wdata[0]) begin
      case (PADDR)
        ADDR_TX_COMMAND: begin
          mb_pending_next[0] = 1'b1;
          mb_tx_done_next[0] = 1'b0;
          mb_dropped_next[0] = 1'b0;
          tx0_done_next      = 1'b0;
          tx0_ack_rcvd_next  = 1'b0;
          tx0_arb_lost_next  = 1'b0;
          tx0_err_next       = 1'b0;
        end
        ADDR_MB1_CMD: begin
          mb_pending_next[1] = 1'b1;
          mb_tx_done_next[1] = 1'b0;
          mb_dropped_next[1] = 1'b0;
        end
        ADDR_MB2_CMD: begin
          mb_pending_next[2] = 1'b1;
          mb_tx_done_next[2] = 1'b0;
          mb_dropped_next[2] = 1'b0;
        end
        default:
        begin
          mb_pending_next       = mb_pending;
          mb_active_next        = mb_active;
          active_mb_next        = active_mb;
          mb_tx_done_next       = mb_tx_done;
          mb_dropped_next       = mb_dropped;
        end
      endcase
    end
  end

  // ------------------------------------------------------------------
  // Sequential Register, Mirror & TX Arbiter Updates
  // ------------------------------------------------------------------
  always @(posedge pclk or negedge p_rst_n) begin
    if (!p_rst_n) begin
      control_reg      <= 32'd0;
      brp_reg          <= 32'd0;
      seg_reg          <= 32'd0;
      sjw_reg          <= 32'd0;

      filter0_id_reg   <= 32'd0;
      filter0_mask_reg <= 32'd0;
      filter0_ctrl_reg <= 32'd0;
      filter1_id_reg   <= 32'd0;
      filter1_mask_reg <= 32'd0;
      filter1_ctrl_reg <= 32'd0;

      mb0_id           <= 32'd0;
      mb0_ctrl         <= 32'd0;
      mb0_data_lo      <= 32'd0;
      mb0_data_hi      <= 32'd0;
      mb1_id           <= 32'd0;
      mb1_ctrl         <= 32'd0;
      mb1_data_lo      <= 32'd0;
      mb1_data_hi      <= 32'd0;
      mb2_id           <= 32'd0;
      mb2_ctrl         <= 32'd0;
      mb2_data_lo      <= 32'd0;
      mb2_data_hi      <= 32'd0;

      status_reg       <= 32'd0;
      error_status_reg <= 32'd0;
      tx_status_reg    <= 32'd0;
      rx_status_reg    <= 32'h0000_0100; // RX_EMPTY = 1 at reset
      rx_id_reg        <= 32'd0;
      rx_ctrl_reg      <= 32'd0;
      rx_data_lo_reg   <= 32'd0;
      rx_data_hi_reg   <= 32'd0;
      tec_reg          <= 32'd0;
      rec_reg          <= 32'd0;
      rx_ts_reg        <= 32'd0;
      tx_mb_status_reg <= 32'd0;

      mb_pending       <= 3'b000;
      mb_active        <= 3'b000;
      active_mb        <= 2'd0;
      mb_tx_done       <= 3'b000;
      mb_dropped       <= 3'b000;

      tx0_done         <= 1'b0;
      tx0_ack_rcvd     <= 1'b0;
      tx0_arb_lost     <= 1'b0;
      tx0_err          <= 1'b0;

      event_status     <= 7'd0;
      last_error_valid <= 1'b0;
      last_error_type  <= ERR_NONE;

      p_update         <= 1'b0;

      p_tx_req         <= 1'b0;
      p_tx_ide         <= 1'b0;
      p_tx_id          <= 29'd0;
      p_tx_rtr         <= 1'b0;
      p_tx_dlc         <= 4'd0;
      p_tx_data        <= 64'd0;
    end else begin
      // Default 1-cycle strobes
      p_update <= 1'b0;
      p_tx_req <= 1'b0;

      // Commit next-state event & arbiter flops
      mb_pending       <= mb_pending_next;
      mb_active        <= mb_active_next;
      active_mb        <= active_mb_next;
      mb_tx_done       <= mb_tx_done_next;
      mb_dropped       <= mb_dropped_next;

      tx0_done         <= tx0_done_next;
      tx0_ack_rcvd     <= tx0_ack_rcvd_next;
      tx0_arb_lost     <= tx0_arb_lost_next;
      tx0_err          <= tx0_err_next;

      event_status     <= event_status_next;
      last_error_valid <= last_error_valid_next;
      last_error_type  <= last_error_type_next;

      // Lockstep local RO mirror updates (same pclk edge as internal flags)
      status_reg       <= {21'd0, p_rx_overflow, p_bit_error, p_form_error,
                           p_stuff_error, p_crc_error, p_ack_error,
                           p_arbitration_loss, p_fifo_full, !p_fifo_empty,
                           tx0_done_next, p_line_busy};
      error_status_reg <= {24'd0, last_error_type_next, last_error_valid_next,
                           (p_error_state == BUS_OFF), p_error_state[1:0]};
      tx_status_reg    <= {26'd0, tx0_err_next, tx0_arb_lost_next, tx0_ack_rcvd_next,
                           tx0_done_next, p_line_busy,
                           (mb_pending_next[0] || mb_active_next[0])};
      rx_status_reg    <= {21'd0, p_rx_overflow, p_fifo_full,
                           p_fifo_empty, rx_fifo_count_ext};
      tec_reg          <= {23'd0, p_tec};
      rec_reg          <= {24'd0, p_rec[7:0]};
      tx_mb_status_reg <= {14'd0, mb_dropped_next, mb_tx_done_next, p_tx_pending,
                           p_update_pending, p_is_transmitting, (|mb_active_next),
                           active_mb_next, mb_active_next, mb_pending_next};

      if (!p_fifo_empty) begin
        rx_id_reg      <= {3'd0, rx_id_head};
        rx_ctrl_reg    <= {26'd0, rx_dlc_head, rx_rtr_head, rx_ide_head};
        rx_data_lo_reg <= rx_data_lo_h;
        rx_data_hi_reg <= rx_data_hi_h;
        rx_ts_reg      <= rx_ts_head;
      end else begin
        rx_id_reg      <= 32'd0;
        rx_ctrl_reg    <= 32'd0;
        rx_data_lo_reg <= 32'd0;
        rx_data_hi_reg <= 32'd0;
        rx_ts_reg      <= 32'd0;
      end

      // Launch winning TX mailbox to apb_can_cdc
      if (tx_launch_en) begin
        p_tx_req <= 1'b1;
        case (win_mb)
          2'd0: begin
            p_tx_ide  <= mb0_ctrl[0];
            p_tx_rtr  <= mb0_ctrl[1];
            p_tx_dlc  <= mb0_ctrl[5:2];
            p_tx_id   <= mb0_id[28:0];
            p_tx_data <= {mb0_data_hi, mb0_data_lo};
          end
          2'd1: begin
            p_tx_ide  <= mb1_ctrl[0];
            p_tx_rtr  <= mb1_ctrl[1];
            p_tx_dlc  <= mb1_ctrl[5:2];
            p_tx_id   <= mb1_id[28:0];
            p_tx_data <= {mb1_data_hi, mb1_data_lo};
          end
          default: begin
            p_tx_ide  <= mb2_ctrl[0];
            p_tx_rtr  <= mb2_ctrl[1];
            p_tx_dlc  <= mb2_ctrl[5:2];
            p_tx_id   <= mb2_id[28:0];
            p_tx_data <= {mb2_data_hi, mb2_data_lo};
          end
        endcase
      end

      // Accepted APB writes (commands & EVENT_STATUS handled in next-state logic)
      if (wr_accept) begin
        case (PADDR)
          ADDR_CONTROL: begin
            control_reg <= wr_next_data;
            p_update    <= 1'b1;
          end
          ADDR_BRP: begin
            brp_reg  <= wr_next_data;
            p_update <= 1'b1;
          end
          ADDR_SEGMENTS: begin
            seg_reg  <= wr_next_data;
            p_update <= 1'b1;
          end
          ADDR_SJW_CONTROL: begin
            sjw_reg  <= wr_next_data;
            p_update <= 1'b1;
          end
          ADDR_FILTER0_ID: begin
            filter0_id_reg <= wr_next_data;
            p_update       <= 1'b1;
          end
          ADDR_FILTER0_MASK: begin
            filter0_mask_reg <= wr_next_data;
            p_update         <= 1'b1;
          end
          ADDR_FILTER0_CTRL: begin
            filter0_ctrl_reg <= wr_next_data;
            p_update         <= 1'b1;
          end
          ADDR_FILTER1_ID: begin
            filter1_id_reg <= wr_next_data;
            p_update       <= 1'b1;
          end
          ADDR_FILTER1_MASK: begin
            filter1_mask_reg <= wr_next_data;
            p_update         <= 1'b1;
          end
          ADDR_FILTER1_CTRL: begin
            filter1_ctrl_reg <= wr_next_data;
            p_update         <= 1'b1;
          end

          // MB0 (legacy TX_*)
          ADDR_TX_ID:       mb0_id      <= wr_next_data;
          ADDR_TX_CTRL:     mb0_ctrl    <= wr_next_data;
          ADDR_TX_DATA_LO:  mb0_data_lo <= wr_next_data;
          ADDR_TX_DATA_HI:  mb0_data_hi <= wr_next_data;

          // MB1
          ADDR_MB1_ID:      mb1_id      <= wr_next_data;
          ADDR_MB1_CTRL:    mb1_ctrl    <= wr_next_data;
          ADDR_MB1_DATA_LO: mb1_data_lo <= wr_next_data;
          ADDR_MB1_DATA_HI: mb1_data_hi <= wr_next_data;

          // MB2
          ADDR_MB2_ID:      mb2_id      <= wr_next_data;
          ADDR_MB2_CTRL:    mb2_ctrl    <= wr_next_data;
          ADDR_MB2_DATA_LO: mb2_data_lo <= wr_next_data;
          ADDR_MB2_DATA_HI: mb2_data_hi <= wr_next_data;

        endcase
      end
    end
  end

  // ------------------------------------------------------------------
  // Combinational Read Mux (reads directly from local registers)
  // ------------------------------------------------------------------
  always @(*) begin
    PRDATA = 32'd0;
    if (PSEL && !PWRITE && !addr_err && !rd_err) begin
      case (PADDR)
        ADDR_VERSION:      PRDATA = VERSION_VAL;
        ADDR_CONTROL:      PRDATA = control_reg;
        ADDR_STATUS:       PRDATA = status_reg;
        ADDR_ERROR_STATUS: PRDATA = error_status_reg;
        ADDR_BRP:          PRDATA = brp_reg;
        ADDR_SEGMENTS:     PRDATA = seg_reg;
        ADDR_SJW_CONTROL:  PRDATA = sjw_reg;

        ADDR_TX_ID:        PRDATA = mb0_id;
        ADDR_TX_CTRL:      PRDATA = mb0_ctrl;
        ADDR_TX_DATA_LO:   PRDATA = mb0_data_lo;
        ADDR_TX_DATA_HI:   PRDATA = mb0_data_hi;
        ADDR_TX_COMMAND:   PRDATA = 32'd0; // WO
        ADDR_TX_STATUS:    PRDATA = tx_status_reg;

        ADDR_RX_STATUS:    PRDATA = rx_status_reg;
        ADDR_RX_ID:        PRDATA = rx_id_reg;
        ADDR_RX_CTRL:      PRDATA = rx_ctrl_reg;
        ADDR_RX_DATA_LO:   PRDATA = rx_data_lo_reg;
        ADDR_RX_DATA_HI:   PRDATA = rx_data_hi_reg;
        ADDR_RX_COMMAND:   PRDATA = 32'd0; // WO

        ADDR_FILTER0_ID:   PRDATA = filter0_id_reg;
        ADDR_FILTER0_MASK: PRDATA = filter0_mask_reg;
        ADDR_FILTER0_CTRL: PRDATA = filter0_ctrl_reg;
        ADDR_FILTER1_ID:   PRDATA = filter1_id_reg;
        ADDR_FILTER1_MASK: PRDATA = filter1_mask_reg;
        ADDR_FILTER1_CTRL: PRDATA = filter1_ctrl_reg;

        ADDR_TEC:          PRDATA = tec_reg;
        ADDR_REC:          PRDATA = rec_reg;

        ADDR_RX_TIMESTAMP: PRDATA = rx_ts_reg;
        ADDR_EVENT_STATUS: PRDATA = {25'd0, event_status};
        ADDR_TX_MB_STATUS: PRDATA = tx_mb_status_reg;

        ADDR_MB1_ID:       PRDATA = mb1_id;
        ADDR_MB1_CTRL:     PRDATA = mb1_ctrl;
        ADDR_MB1_DATA_LO:  PRDATA = mb1_data_lo;
        ADDR_MB1_DATA_HI:  PRDATA = mb1_data_hi;
        ADDR_MB1_CMD:      PRDATA = 32'd0; // WO

        ADDR_MB2_ID:       PRDATA = mb2_id;
        ADDR_MB2_CTRL:     PRDATA = mb2_ctrl;
        ADDR_MB2_DATA_LO:  PRDATA = mb2_data_lo;
        ADDR_MB2_DATA_HI:  PRDATA = mb2_data_hi;
        ADDR_MB2_CMD:      PRDATA = 32'd0; // WO

        default:           PRDATA = 32'd0;
      endcase
    end
  end

endmodule
