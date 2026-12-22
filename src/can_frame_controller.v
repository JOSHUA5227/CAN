module can_frame_controller(
input wire clk,rst_n,
input wire bit_en, //advance the frame to the next bit if this is high (bit en should be high for 1 clock pulse)

input wire rx_bit,
input wire sof_detected,

input wire tx_request,
input wire tx_rtr,tx_ide,
input wire [3:0] tx_dlc,

input wire rx_rtr,
input wire [3:0] rx_dlc,

input wire arbitration_loss, // bus monitor module should tell me if arbitration loss has occured
input wire error_transmitting, // currently in error mode,
input wire [2:0] error_state, 
input wire fifo_full, //for overload frame incase fifo is full

input wire stuff_active,//tells the controller to account for stuffing pauses or not
input wire tx_stuffed, //pause frame movement because current bit has to be stuffed
input wire rx_valid, // accept the current recieved bit else pause because it has to be discarded

output reg prev_bit, // for error passive nodes, need 6 bits of equal polarity consecutively to exit wait recessive
output reg is_first_dominant,//REC incrementing needs for rule 2 an 7
output reg is_transmitting, // node is currently transmitting or not
output wire line_busy, // wether a frame is being processed
output reg is_overload, //to tell the bus monitor module, not to increment TEC, REC

output reg tx_done,// done sending EOF
output reg rx_done,// accepted frame till 2nd last bit of EOF

output wire [4:0] frame_state, //present state of Frame
output reg [5:0] bit_count, // count of the current bit depending on which section of the frame, reloaded whenever switching to a new section
output reg [2:0] byte_idx // current byte index for the TX data transmission,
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


localparam ARB_PHASE_1_LEN = 6'd13;
localparam ARB_PHASE_2_LEN = 6'd19;

localparam CTRL_LEN_STD = 6'd5;
localparam CTRL_LEN_EXT = 6'd6;

localparam DATA_BYTE_LEN = 6'd8;
localparam CRC_LEN = 6'd15;
localparam EOF_LEN = 6'd7;
localparam INTERMISSION_LEN = 3'd3;
localparam ERROR_FLAG_LEN = 6'd6;
localparam ERROR_DELIM_LEN = 6'd8;
localparam SUSPEND_LEN = 6'd8;


reg [4:0] present_state,next_state;
assign frame_state = present_state;

reg [1:0] overload_count,overload_count_next;

reg [6:0] bit_count_next;
reg [2:0] byte_idx_next;

wire [3:0] active_dlc;

assign active_dlc = is_transmitting ? tx_dlc : rx_dlc;

wire active_rtr;
assign active_rtr = is_transmitting ? tx_rtr : rx_rtr;

assign line_busy = (present_state != IDLE);

wire tx_done_flag;
assign tx_done_flag =(bit_en && is_transmitting && !error_transmitting && ((present_state == EOF) && (bit_count == 1) && (rx_bit == 1))) ? 1:0;

//PRESENT STATE LOGIC
always@(posedge clk or negedge rst_n)
begin
  if(!rst_n)
  begin
    present_state <= IDLE;
    bit_count <= 0;
    byte_idx <= 0;
    prev_bit <= 1; // bus idle means its recessive
    is_transmitting <= 0;
    tx_done <= 0;
    rx_done <= 0;
    is_overload <= 0;
    overload_count <= 0;
    is_first_dominant <= 0;
  end
  else
  begin
    present_state <= next_state;
    bit_count <= bit_count_next[5:0];
    byte_idx <= byte_idx_next;
    prev_bit <= (bit_en) ? rx_bit : prev_bit;

    tx_done <= tx_done_flag;
    rx_done <= (bit_en && !is_transmitting && !error_transmitting && ((present_state == EOF) && (bit_count == 2) && (rx_bit == 1))) ? 1 : 0;

    overload_count <= overload_count_next;
    if( !error_transmitting && (present_state != ERROR_FLAG && next_state == ERROR_FLAG))
    begin
      is_overload <= 1;
    end
    else if(error_transmitting || (next_state == IDLE) || (next_state == INTERMISSION))
    begin
      is_overload <= 0;
    end

    if(arbitration_loss || next_state == IDLE || next_state == RX_ONLY_STD) // if my frame is done transmitting or if arbitraiton loss then no longer transmitting
      is_transmitting <= 0;
    else if(present_state == IDLE && sof_detected ) // if detected an SOF then default is a reciever
      is_transmitting <= tx_request ? 1 : 0;
    else if( (present_state == IDLE && next_state == SOF ) || (present_state == INTERMISSION && next_state == ARB_PHASE_1)) // 2 entries for tx
      is_transmitting <= 1;

    if(present_state == WAIT_RECESSIVE)
    begin
      if(bit_en && bit_count == 7)
        is_first_dominant <= 1;
    end
    else
      is_first_dominant <= 0;
  end
end

//NEXT STATE LOGIC
always@(*)
begin
  next_state = present_state;
  bit_count_next = {1'b0,bit_count};
  byte_idx_next = byte_idx;
  overload_count_next = overload_count;

  if(present_state == IDLE && sof_detected)
  begin
    next_state = tx_request ? ARB_PHASE_1 : RX_ONLY_STD; 
    bit_count_next = ARB_PHASE_1_LEN + 1;  //account for SOF 
  end
  else if(bit_en)
  begin
    if(error_transmitting)
    begin
      next_state = ERROR_FLAG;
      bit_count_next = ERROR_FLAG_LEN;
    end
    else if( ( is_transmitting? !tx_stuffed : rx_valid) || !stuff_active)
    begin
      case(present_state)
        IDLE:
        begin
          if(tx_request)
            next_state = SOF;
        end
        SOF:
        begin
          next_state = ARB_PHASE_1;
          bit_count_next = ARB_PHASE_1_LEN;
        end
        ARB_PHASE_1:
        begin
          bit_count_next = bit_count - 1;

          if(arbitration_loss) //priority to arbitraion loss while in arbitration phase
          begin
            if(bit_count == 1) // make sure to switch off is_transmitting
            begin
              next_state = CONTROL_STD; // incase arbitration loss happens at the very last bit of ARB PHASE 1 meaning its a STANDARD FRAME
              bit_count_next = CTRL_LEN_STD;
            end
            else
              next_state = RX_ONLY_STD; // we need to maintain which bit we are tracking in the frame, dont reload the counter
          end
          else if(bit_count == 1) 
          begin
              if( (is_transmitting && !tx_ide) || rx_bit == 0) // if its a standard frame
              begin
                next_state = CONTROL_STD;
                bit_count_next = CTRL_LEN_STD;
              end
              else // extended frame we move to phase 2 of arbitration
              begin
                next_state = ARB_PHASE_2;
                bit_count_next = ARB_PHASE_2_LEN;
              end
          end
        end
        ARB_PHASE_2:
        begin
          bit_count_next = bit_count - 1;

          if(arbitration_loss) // same logic as for PHASE 1
          begin
            if(bit_count == 1) // make sure to switch of is_transmitting
            begin
              next_state = CONTROL_EXT;
              bit_count_next = CTRL_LEN_EXT;
            end
            else
              next_state = RX_ONLY_EXT; 
          end
          else if(bit_count == 1)
          begin
            next_state = CONTROL_EXT;
            bit_count_next = CTRL_LEN_EXT;
          end
        end
        RX_ONLY_STD:
        begin
          bit_count_next = bit_count - 1;

          if(bit_count == 1)
          begin
            if(rx_bit == 0)
            begin
              next_state = CONTROL_STD;
              bit_count_next = CTRL_LEN_STD;
            end
            else
            begin
              next_state = RX_ONLY_EXT;
              bit_count_next = ARB_PHASE_2_LEN;
            end
          end
        end
        RX_ONLY_EXT:
        begin
          bit_count_next = bit_count - 1;

          if(bit_count == 1)
          begin
            next_state = CONTROL_EXT;
            bit_count_next = CTRL_LEN_EXT;
          end
        end
        CONTROL_STD:
        begin
          bit_count_next = bit_count - 1;

          if(bit_count == 1)
          begin
            if( (is_transmitting ? (tx_dlc == 0) : ({rx_dlc[3:1],rx_bit} == 0)) || (active_rtr == 1)) // no data to be sent or a remote frame 
            begin
              next_state = CRC;
              bit_count_next = CRC_LEN;
            end
            else
            begin
              next_state = DATA;
              bit_count_next = DATA_BYTE_LEN;
              byte_idx_next = 0;
            end
          end
        end
        CONTROL_EXT:
        begin
          bit_count_next = bit_count - 1;

          if(bit_count == 1)
          begin
            if( (is_transmitting ? (tx_dlc == 0) : ({rx_dlc[3:1],rx_bit} == 0)) || (active_rtr == 1)) // no data to be sent or a remote frame 
            begin
              next_state = CRC;
              bit_count_next = CRC_LEN;
            end
            else
            begin
              next_state = DATA;
              bit_count_next = DATA_BYTE_LEN;
              byte_idx_next = 0;
            end
          end
        end
        DATA:
        begin
          bit_count_next = bit_count - 1;

          if(bit_count == 1)
          begin
            if(byte_idx == active_dlc-1)
            begin
              next_state = CRC;
              bit_count_next = CRC_LEN;
            end
            else
            begin
              byte_idx_next = byte_idx + 1;
              bit_count_next = DATA_BYTE_LEN;
            end
          end
        end
        CRC:
        begin
          bit_count_next = bit_count - 1;

          if(bit_count == 1)
            next_state = CRC_DELIM;
        end
        CRC_DELIM:
        begin
          next_state = ACK;
        end
        ACK:
        begin
          next_state = ACK_DELIM;
        end
        ACK_DELIM:
        begin
          next_state = EOF;
          bit_count_next = EOF_LEN;
        end
        EOF:
        begin
          bit_count_next = bit_count - 1;

          if(bit_count == 1)
          begin
            if(!is_transmitting && fifo_full && (overload_count != 2)) //fifo full and less than 2 overload frames so far so trigger an overload frame, set overload flag high to prevent TEC and REC 
            begin
              next_state = ERROR_FLAG;
              bit_count_next = ERROR_FLAG_LEN;
              overload_count_next = overload_count + 1;
            end
            else
            begin
              next_state = INTERMISSION;
              bit_count_next = INTERMISSION_LEN;
              overload_count_next = 0;
            end
          end
        end 
        INTERMISSION:
        begin
          bit_count_next = bit_count - 1;

          if(bit_count != 1 && rx_bit == 0) // 1st or 2nd bit, detect an OVERLOAD, retransmit an overload
          begin
            next_state = ERROR_FLAG;
            bit_count_next = ERROR_FLAG_LEN;
          end
          else if(bit_count == 1 && rx_bit == 0 && tx_request && !(error_state == ERROR_PASSIVE && is_transmitting)) // last bit of intermission, allowed to start a new frame if SOF Detected
          begin
            next_state = ARB_PHASE_1;
            bit_count_next = ARB_PHASE_1_LEN;
            overload_count_next = 0;
          end
          else if(bit_count == 1 && rx_bit == 0) // last bit of intermission, new frame, no transmission enter recive only
          begin
            next_state = RX_ONLY_STD;
            bit_count_next = ARB_PHASE_1_LEN;
            overload_count_next = 0;
          end
          else if(bit_count == 1 && rx_bit == 1) // end of INTERMISSION
          begin
              if(error_state == ERROR_PASSIVE && is_transmitting) // error passive frames must wait for an additional 8 bits before it can return to idle
              begin
                next_state = SUSPEND_TRANSMISSION;
                bit_count_next = SUSPEND_LEN;
                overload_count_next = 0;
              end
              else
              begin
                next_state = IDLE;
                overload_count_next = 0;
              end
          end
        end
        ERROR_FLAG:
        begin
          if(error_state == ERROR_PASSIVE && !is_overload)
          begin
            if(bit_count == 1 && (prev_bit == rx_bit))
            begin
              next_state = ERR_DELIM;
              bit_count_next = ERROR_DELIM_LEN;
            end
            else if(prev_bit == rx_bit || (bit_count == ERROR_FLAG_LEN)) //need to add previous bit logic for error passive exit condition
              bit_count_next = bit_count - 1;
            else
              bit_count_next = ERROR_FLAG_LEN -1;
          end
          else
          begin
            bit_count_next = bit_count - 1;

            if(bit_count == 1)
            begin
              next_state = WAIT_RECESSIVE;
              bit_count_next = 0; // to count the number of dominant bits
            end
          end
        end
        WAIT_RECESSIVE:
        begin
          if(rx_bit == 1) 
          begin
            next_state = ERR_DELIM;
            bit_count_next = ERROR_DELIM_LEN;
          end
          else
          begin
            bit_count_next = (bit_count == 7) ? 0 : bit_count + 1; //reload the counter at every 8th dominant, refer REC rules, first dominant bit and after that every 8th dominant bit 
          end
        end
        ERR_DELIM:
        begin
          bit_count_next = bit_count - 1;

          if(bit_count == 1)
          begin
            if(rx_bit == 0)
            begin
              next_state = ERROR_FLAG;
              bit_count_next = ERROR_FLAG_LEN;
            end
            else if(!is_transmitting && fifo_full && (overload_count != 2) && is_overload)
            begin
              next_state = ERROR_FLAG;
              bit_count_next = ERROR_FLAG_LEN;
              overload_count_next = overload_count + 1;
            end
            else
            begin
              next_state = INTERMISSION;
              bit_count_next = INTERMISSION_LEN;
            end
          end
        end
        SUSPEND_TRANSMISSION:
        begin
          bit_count_next = bit_count - 1;

          if(rx_bit == 0)
          begin
            next_state = RX_ONLY_STD;
            bit_count_next = ARB_PHASE_1_LEN;
          end
          else if (bit_count == 1)
            next_state = IDLE;
        end
        default:next_state = IDLE;
      endcase
    end
  end
end

endmodule
