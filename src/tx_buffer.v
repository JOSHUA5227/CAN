module tx_buffer(

input wire clk,
input wire rst_n,

input wire ide,
input wire [28:0] identifier,
input wire [3:0] dlc,
input wire [63:0] data,
input wire rtr,
input wire valid,
input wire busy,

input wire [2:0] byte_idx,

output reg reg_ide,
output reg [28:0] reg_identifier,
output reg [3:0] reg_dlc,
output reg reg_rtr,

output reg [7:0] tx_byte
);

localparam MASK = 8'hFF;

reg [63:0] reg_data;
always@(posedge clk or negedge rst_n)
begin
  if(!rst_n)
  begin
    reg_ide <= 0;
    reg_identifier <= 0;
    reg_dlc <= 0;
    reg_rtr <= 0;
    reg_data <= 0;
  end
  else if(valid && !busy)
  begin
    reg_ide <= ide;
    reg_identifier <= identifier;
    reg_dlc <= dlc;
    reg_rtr <= rtr;
    reg_data <= data;
  end
end

always@(*)
begin
  tx_byte = 8'd0;

  if(reg_dlc > 8)
    tx_byte = 0;
  else
  begin
    tx_byte = reg_data[63-(byte_idx*8) -: 8];
  end
end

endmodule

