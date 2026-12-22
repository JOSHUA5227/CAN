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

reg [63:0] reg_data;

wire [3:0] rem_bytes  = reg_dlc - {1'b0, byte_idx} - 4'd1;
wire [5:0] bit_offset = {rem_bytes[2:0], 3'b000}; // rem_bytes[2:0] * 8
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
    reg_identifier <= (ide) ? identifier : {identifier[10:0],18'b0};
    reg_dlc <= (dlc > 8) ? 8 : dlc;
    reg_rtr <= rtr;
    reg_data <= data;
  end
end

always @(*)
begin
  if (reg_dlc > {1'b0, byte_idx})
    tx_byte = reg_data[bit_offset +: 8];
  else
    tx_byte = 8'd0;
end

endmodule

