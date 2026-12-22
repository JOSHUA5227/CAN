module acceptance_filter(
input wire clk,rst_n,

input wire rx_done,
input wire rx_ide,rx_rtr,
input wire [28:0] rx_id,
input wire [3:0] rx_dlc,
input wire [63:0] rx_data,
input wire is_transmitting,

input wire loopback,

input wire filter0_enable,filter1_enable,
input wire filter0_ide,filter1_ide,
input wire [28:0] filter0_id,filter1_id,
input wire [28:0] filter0_mask,filter1_mask,

input wire fifo_full,
output wire write_en,
output wire [130:0] w_data,

output reg rx_overflow
);

reg [31:0] counter;
wire [28:0] eff_mask0,eff_mask1;
assign eff_mask0 = rx_ide ? filter0_mask : {18'b0,filter0_mask[10:0]};
assign eff_mask1 = rx_ide ? filter1_mask : {18'b0,filter1_mask[10:0]};

wire match0,match1;
assign match0 = filter0_enable && (rx_ide == filter0_ide) && ( (rx_id & eff_mask0) == (filter0_id & eff_mask0));
assign match1 = filter1_enable && (rx_ide == filter1_ide) && ( (rx_id & eff_mask1) == (filter1_id & eff_mask1));

wire accept_frame = (!filter0_enable && !filter1_enable) || match0 || match1;

assign write_en = (accept_frame && !fifo_full && rx_done && (!is_transmitting || loopback));
assign w_data = {rx_id,rx_ide,rx_rtr,rx_dlc,rx_data,counter};

always@(posedge clk or negedge rst_n)
begin
  if(!rst_n)
  begin
    counter <= 0;
    rx_overflow <= 0;
  end
  else
  begin
    counter <= counter + 1;
    rx_overflow <= (fifo_full && rx_done && accept_frame && (!is_transmitting || loopback)) ? 1 : rx_overflow;
  end
end

endmodule
