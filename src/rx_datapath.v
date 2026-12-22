module rx_datapath(
input wire clk,rst_n,
input wire bit_en,

input wire rx_bit,
input wire rx_valid, // wether to ignore current bit or not

input wire [4:0] frame_state,
input wire [5:0] bit_count,
input wire [2:0] byte_idx,

output reg rx_rtr,rx_ide,
output reg [28:0] rx_identifier,
output reg [3:0] rx_dlc,
output reg [63:0] rx_data
);

localparam IDLE = 5'd0;
localparam SOF = 5'd1;
localparam ARB_PHASE_1 = 5'd2;
localparam ARB_PHASE_2 = 5'd3;
localparam RX_ONLY_STD = 5'd4;
localparam RX_ONLY_EXT = 5'd5;
localparam CONTROL_STD = 5'd6;
localparam CONTROL_EXT = 5'd7;
localparam DATA = 5'd8;
localparam CRC = 5'd9;
localparam CRC_DELIM = 5'd10;
localparam ACK = 5'd11;
localparam ACK_DELIM = 5'd12;
localparam EOF = 5'd13;
localparam INTERMISSION = 5'd14;
localparam ERROR_FLAG = 5'd15;
localparam WAIT_RECESSIVE = 5'd16;
localparam ERR_DELIM = 5'd17;
localparam SUSPEND_TRANSMISSION = 5'd18;

always@(posedge clk or negedge rst_n)
begin
  if(!rst_n)
  begin
    rx_rtr <= 0;
    rx_ide <= 0;
    rx_identifier <= 0;
    rx_dlc <= 0;
    rx_data <= 0;
  end
  else if(bit_en)
  begin
    if(frame_state == SOF || frame_state == IDLE)
    begin
      rx_rtr <= 0;
      rx_ide <= 0;
      rx_identifier <= 0;
      rx_dlc <= 0;
      rx_data <= 0;
    end
    else if(rx_valid)
    begin
      case(frame_state)
        ARB_PHASE_1,RX_ONLY_STD:
        begin
          if(bit_count > 2)
          rx_identifier[15 + bit_count] <= rx_bit; 
          else if(bit_count == 2)
            rx_rtr <= rx_bit;
          else
            rx_ide <= rx_bit;
        end
        ARB_PHASE_2,RX_ONLY_EXT: 
        begin
          if(bit_count > 1)
            rx_identifier[bit_count - 2] <= rx_bit;
          else
            rx_rtr <= rx_bit;
        end
        CONTROL_STD,CONTROL_EXT:
        begin
          rx_data <= 0;
          if(bit_count <= 4 && bit_count >= 1) // ignore reserved bits
            rx_dlc[bit_count - 1] <= rx_bit;
        end
        DATA:
        begin
          rx_data <= {rx_data[62:0],rx_bit}; // MSB capturing
        end

      endcase
    end
  end
end
endmodule
