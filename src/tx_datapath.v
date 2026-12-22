module tx_datapath(
input wire [4:0] frame_state,
input wire [2:0] error_state,
input wire [5:0] bit_count,

input wire rtr,ide,
input wire [28:0] identifier,
input wire [3:0] dlc,
input wire [7:0] tx_byte,

input wire is_transmitting, //send recessive and ACK or TX data
input wire is_overload,

output reg tx_raw_data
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


localparam ERROR_ACTIVE = 3'd0;
localparam ERROR_PASSIVE = 3'd1;
localparam BUS_OFF = 3'd2;

always@(*)
begin
  if(error_state == BUS_OFF)
    tx_raw_data = 1;
  else
  begin
    case(frame_state)
    SOF: tx_raw_data = 0;
    ARB_PHASE_1:
    begin
      if(bit_count > 2)
        tx_raw_data = identifier[bit_count[3:0] + 15];
      else if(bit_count == 2)
        tx_raw_data = (ide) ? 1 : rtr; //extended frame SRR, standard frame RTR
      else
        tx_raw_data = ide; //bit count 1 we transition 
    end
    ARB_PHASE_2:
    begin
      if(bit_count > 1)
        tx_raw_data = identifier[bit_count[4:0] - 2];
      else
        tx_raw_data = rtr;
    end
    CONTROL_STD:
    begin
      if(!is_transmitting)
        tx_raw_data = 1;
      else if(bit_count == 5)
        tx_raw_data = 0; // reserved bit
      else
        tx_raw_data = dlc[bit_count[2:0] - 1];
    end
    CONTROL_EXT:
    begin
      if(!is_transmitting)
        tx_raw_data = 1;
      else if(bit_count == 6)
        tx_raw_data = 0; // reserved bit
      else if(bit_count == 5)
        tx_raw_data = 0; // reserved bit
      else
        tx_raw_data = dlc[bit_count[2:0] - 1];
    end
    DATA: tx_raw_data = (!is_transmitting) ? 1 : tx_byte[bit_count[3:0] - 1];
    ACK: tx_raw_data = (!is_transmitting) ? 0 : 1; 
    ERROR_FLAG: tx_raw_data = (is_overload || (error_state == ERROR_ACTIVE) ) ? 0 : 1;
    default:tx_raw_data = 1; //all other states have to send recessive, CRC externally mux the crc_out to the stuffer
    endcase
  end
end
endmodule
