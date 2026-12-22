module can_apb_cdc#(
parameter FIFO_WIDTH = 131,
parameter FIFO_DEPTH = 8
)(

input wire can_clk,can_rst_n,
input wire pclk,p_rst_n,

//ASYNC FIFO PORTS
input wire c_write_en,
input wire [FIFO_WIDTH-1:0] c_w_data,
output wire c_fifo_full,

input wire p_read_en,
output wire [FIFO_WIDTH-1:0] p_r_data,
output wire p_fifo_empty,p_fifo_full,
output wire [$clog2(FIFO_DEPTH):0] p_fifo_count,

// DIRECT 2 FF SYNCS
input wire c_line_busy,c_rx_overflow,c_is_transmitting,
output wire p_line_busy,p_rx_overflow,p_is_transmitting,

//TOGGLE SNAPSHOT COUNTERS
input wire [2:0] c_error_state,
input wire [8:0] c_tec,c_rec,

output reg [2:0] p_error_state,
output reg [8:0] p_tec,p_rec,

//PULSE CROSSING
input wire c_tx_done,c_arbitration_loss,c_crc_error,c_form_error,c_bit_error,c_stuff_error,c_ack_error,
output wire p_tx_done,p_arbitration_loss,p_crc_error,p_form_error,p_bit_error,p_stuff_error,p_ack_error
);

async_fifo #(
    .WIDTH (FIFO_WIDTH),
    .DEPTH (FIFO_DEPTH)
  ) u_rx_async_fifo (
    .wclk       (can_clk),
    .rclk       (pclk),
    .w_rst_n    (can_rst_n),
    .r_rst_n    (p_rst_n),
    .w_en       (c_write_en),
    .w_data     (c_w_data),
    .full       (c_fifo_full),
    .r_en       (p_read_en),
    .r_data     (p_r_data),
    .empty      (p_fifo_empty),
    .r_full     (p_fifo_full),
    .fifo_count (p_fifo_count)
  );

reg [1:0] line_busy_sync,rx_overflow_sync,is_transmitting_sync;
assign p_line_busy = line_busy_sync[1];
assign p_rx_overflow = rx_overflow_sync[1];
assign p_is_transmitting = is_transmitting_sync[1];

always@(posedge pclk or negedge p_rst_n)
begin
  if(!p_rst_n)
  begin
    line_busy_sync <= 0;
    rx_overflow_sync <= 0;
    is_transmitting_sync <= 0;
  end
  else
  begin
    line_busy_sync <= {line_busy_sync[0],c_line_busy};
    rx_overflow_sync <= {rx_overflow_sync[0],c_rx_overflow};
    is_transmitting_sync <= {is_transmitting_sync[0],c_is_transmitting};
  end
end

wire [6:0] c_event_pulses;
assign c_event_pulses = {c_tx_done,c_arbitration_loss,c_crc_error,c_form_error,c_bit_error,c_stuff_error,c_ack_error};

reg [6:0] c_event_reg,p_event_sync1,p_event_sync2,p_event_sync3;

assign {p_tx_done,p_arbitration_loss,p_crc_error,p_form_error,p_bit_error,p_stuff_error,p_ack_error} = p_event_sync3 ^ p_event_sync2;

always@(posedge can_clk or negedge can_rst_n)
begin
  if(!can_rst_n)
    c_event_reg <= 0;
  else
    c_event_reg <= c_event_reg ^ c_event_pulses;
end

always@(posedge pclk or negedge p_rst_n)
begin
  if(!p_rst_n)
  begin
    p_event_sync1 <= 0;
    p_event_sync2 <= 0;
    p_event_sync3 <= 0;
  end
  else
  begin
    p_event_sync1 <= c_event_reg;
    p_event_sync2 <= p_event_sync1;
    p_event_sync3 <= p_event_sync2;
  end
end

wire [20:0] c_error_data;
assign c_error_data = {c_error_state,c_tec,c_rec};

reg c_error_toggle,p_error_toggle;
reg [20:0] c_error_reg;
reg [1:0] c_error_ack_sync;

wire c_busy;
assign c_busy = (c_error_toggle != c_error_ack_sync[1]);

always@(posedge can_clk or negedge can_rst_n)
begin
  if(!can_rst_n)
  begin
    c_error_reg <= 0;
    c_error_toggle <= 0;
    c_error_ack_sync <= 0;
  end
  else
  begin
    c_error_ack_sync <= {c_error_ack_sync[0],p_error_toggle};
    if(!c_busy  && (c_error_data != c_error_reg))
    begin
      c_error_reg <= c_error_data;
      c_error_toggle <= ~c_error_toggle;
    end
  end
end

reg [2:0] p_error_req_sync;
wire p_error_pulse;
assign p_error_pulse = p_error_req_sync[2] ^ p_error_req_sync[1];

always@(posedge pclk or negedge p_rst_n)
begin
  if(!p_rst_n)
  begin
    p_error_req_sync <= 0;
    p_error_toggle <= 0;
    p_error_state <= 0;
    p_tec <= 0;
    p_rec <= 0;
  end
  else
  begin
    p_error_req_sync <= {p_error_req_sync[1:0],c_error_toggle};
    if(p_error_pulse)
      begin
        {p_error_state,p_tec,p_rec} <= c_error_reg;
        p_error_toggle <= p_error_req_sync[1];
      end
  end
end
endmodule
