module bus_monitor(
input wire clk,rst_n,
input wire bit_en, // advance every bit_en only

input wire tx_bit,rx_bit, // stuffed versions of both for any comparisions

input wire [4:0] frame_state, // frame controllers current state
input wire [5:0] bit_count, // what bit the frame controller is tracking currently

input wire prev_bit, //bit destuffing needs previous bit to verify
input wire tx_stuffed, //is the current bit a valid bit or not to be processed
input wire is_overload, // if overload then no increments on TEC and REC
input wire is_transmitting, // wether to change TEC or REC
input wire is_first_dominant, // needed for REC incrementing rules

input wire tx_done,rx_done, //for when to decrement TEC and REC

output wire stuff_active, // to let the frame controller know if to consider stuffing or not even down to last bit of CRC
output wire rx_valid, // also handle rx destuffing
output wire crc_out, // handle crc calculation via rx_bit (while transmitting, arb loss or not ,we have to calculate crc and store,when transmitting and crc done, swap input to bit stuffer to crc out)

output wire error_transmitting, // tell the frame controller to start transmitting an error flag
output reg arbitration_loss, // signal that this bit error is arbitration loss not an actual bit error,

output wire [2:0] error_state, //exposes the error state
output reg [8:0] tec,rec,//transmitter and reciever error count
output reg crc_error,form_error,bit_error,stuff_error,ack_error // these will go to a toggle FF that crosses to APB, sticky flags that clear after every frame
);

// ill move these to a `define file later, for now for reference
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

localparam STUFF_LIMIT = 3'd6;

reg [2:0] present_state,next_state;
assign error_state = present_state;

reg [8:0] tec_next,rec_next;

reg [2:0] stuff_count,stuff_count_next;

reg [7:0] error_count_128,error_count_128_next;
reg [3:0] error_count_11,error_count_11_next;

reg [14:0] crc,crc_next;
wire crc_next_bit; // from the CRC specified in CAN spec
assign crc_next_bit = rx_bit ^ crc[14]; // rx bit as specified earlier, since stuffing pauses crc, it only caclulates on non stuffed bits

assign crc_out = crc[14]; // MSB shift output for when crc needed

assign stuff_active = (frame_state < 10 && frame_state > 0) || (frame_state == CRC_DELIM && stuff_count == STUFF_LIMIT -1);

assign rx_valid = (stuff_active && (stuff_count == STUFF_LIMIT-1) && (prev_bit != rx_bit)) ? 0: 1; // 5 same bits followed by an inverse bit, inverse bit should not be valid

assign error_transmitting = bit_error || form_error || ack_error || stuff_error || (crc_error && bit_en && !is_transmitting && (frame_state ==ACK_DELIM)); //any error should trigger frame to enter error frame, CRC errors should start after ACK DELIM 

// CALCULATING ALL ERRORS ALONG WITH CRC 
always@(posedge clk or negedge rst_n)
begin
  if(!rst_n)
  begin
    stuff_count <= 1;
    crc <= 0;
    crc_error <= 0;
  end
  else
  begin
    stuff_count <= stuff_count_next;
    crc <= crc_next;

    if(bit_en)
    begin
      if(!is_transmitting)
      begin
        if(frame_state == CRC && bit_count == 1 && rx_valid && crc_next != 0) // last bit of CRC after calculating if its not stuffed
          crc_error <= 1; // need to save it because crc errors we actually transmit later on
        else if(frame_state == IDLE || frame_state == ARB_PHASE_1 || frame_state == RX_ONLY_STD || frame_state == ERROR_FLAG) //new frame, reset crc error
          crc_error <= 0;
      end
      else
        crc_error <= 0;

    end
  end
end

// ERROR DETECTION AND CRC GENERATION
always@(*)
begin
  bit_error = 0;
  arbitration_loss = 0;
  stuff_count_next = stuff_count;
  stuff_error = 0;
  form_error = 0;
  crc_next = crc;
  ack_error = 0;

  if(bit_en)
  begin
    if(tx_bit != rx_bit)
    begin
      if(is_transmitting && !tx_stuffed && ( (frame_state == ARB_PHASE_1) || (frame_state == ARB_PHASE_2)))
        arbitration_loss = 1; //arbitration should happen only on non stuffed bits
      else if(frame_state == ACK && is_transmitting) //ack is not a bit error
        bit_error = 0;
      else if(frame_state == ERROR_FLAG && (present_state == ERROR_PASSIVE) && !is_overload)
        bit_error = 0;
      else if(is_transmitting || (tx_bit == 0)) // if tx doesnt match rx as a transmitter or receiver drove a 0 but saw 1 on bus
        bit_error = 1;
    end

    if(stuff_active)
    begin
      if(prev_bit == rx_bit)
      begin
        if(stuff_count == STUFF_LIMIT - 1) // 0 to 5 so 6 bits have been same polarity
        begin
          stuff_error = 1;
        end
        else
        begin
          stuff_count_next = stuff_count + 1;
        end
      end
      else
      begin
        stuff_count_next = 1; // we are now keeping track of the new rx_bit so 1 not 0
      end
    end
    else
    begin
      stuff_count_next = 1; // for next frame same logic as for after hard reset
    end


    if( (frame_state == CRC_DELIM && !stuff_active) || frame_state == ACK_DELIM) // no dominants during CRC and ACK delim
      form_error = (rx_bit == 0) ? 1 : 0;
    else if(frame_state == EOF)
    begin
      if(is_transmitting)
        form_error = (rx_bit == 0) ? 1 : 0; // except last bit for a tx node if recesssive on EOF, trigger form error
      else
        form_error = (bit_count > 1 && rx_bit == 0) ? 1 : 0; // except last 2 bits for an rx node if recessive on EOF, trigger form error
    end
    else if(frame_state == ERR_DELIM)
      form_error = (bit_count > 1 && rx_bit == 0) ? 1 : 0;
    

    if(frame_state > IDLE && frame_state <= DATA) // till data we caculate CRC
    begin
      if( is_transmitting ? !tx_stuffed : rx_valid) // crc stays same while not stuffed
        crc_next = crc_next_bit ? ( {crc[13:0],1'b0} ^ (15'h4599)) : {crc[13:0],1'b0};
    end
    else if(frame_state == CRC)
    begin
      if(is_transmitting)
        crc_next = (!tx_stuffed) ? {crc[13:0],1'b0} : crc ; // as a tx start shifting out the caculated crc bits
      else if(rx_valid)
        crc_next = crc_next_bit ? ( {crc[13:0],1'b0} ^ (15'h4599)) : {crc[13:0],1'b0}; // as rx calculate the remainder
    end
    else
      crc_next = 0;


    ack_error = (is_transmitting && (frame_state == ACK) && (rx_bit == 1)) ? 1 : 0;
  end
end

//ERROR HANDLING AND RECOVERY
always@(posedge clk or negedge rst_n)
begin
  if(!rst_n)
  begin
    present_state <= ERROR_ACTIVE;
    tec <= 0;
    rec <= 0;
    error_count_128 <= 0;
    error_count_11 <= 0;
  end
  else
  begin
    present_state <= next_state;
    tec <= tec_next;
    rec <= rec_next;
    error_count_128 <= error_count_128_next;
    error_count_11 <= error_count_11_next;
  end
end

always@(*)
begin
  next_state = present_state;
  error_count_128_next = error_count_128;
  error_count_11_next = error_count_11;
  tec_next = tec;
  rec_next = rec;


    case(present_state)
      ERROR_ACTIVE: 
      begin
        if(tec > 255)
          next_state = BUS_OFF;
        else if((tec > 127) || (rec > 127))
          next_state = ERROR_PASSIVE;
      end
      ERROR_PASSIVE:
      begin
        if(tec > 255)
          next_state = BUS_OFF;
        else if( (tec <= 127) && (rec <= 127) )
          next_state = ERROR_ACTIVE;
      end
      BUS_OFF:
      begin
        if(bit_en)
        begin
          if(rx_bit == 1)
          begin
          if(error_count_11 == 10)
          begin
            error_count_11_next = 0;
            if(error_count_128 == 127)
            begin
              error_count_128_next = 0;
              next_state = ERROR_ACTIVE;
            end
            else
              error_count_128_next = error_count_128 + 1; //11 bits detected continously
          end
          else
            error_count_11_next = error_count_11 + 1;
          end
          else
          begin
            error_count_11_next = 0;
            error_count_128_next = 0;
          end
        end
      end
      default: next_state = ERROR_ACTIVE;
    endcase


  if(present_state != BUS_OFF)
  begin
    if(bit_en && frame_state == ERROR_FLAG && bit_error)
    begin
      if(is_transmitting)
        tec_next = (tec >= 504) ? 511 : tec + 8;
      else
        rec_next = (rec >= 248) ? 255 : rec + 8;
    end
    else if(bit_en && !is_transmitting && frame_state == WAIT_RECESSIVE && bit_count == 0 && !is_overload && !is_first_dominant && rx_bit == 0)
      rec_next = (rec >= 248) ? 255 : rec + 8;
    else if(bit_en && frame_state == WAIT_RECESSIVE && bit_count == 7 && rx_bit == 0)
    begin
      if(is_transmitting)
        tec_next = (tec >= 504) ? 511 : tec + 8;
      else
        rec_next = (rec >= 248) ? 255 : rec + 8;
    end
    else if(bit_en && error_transmitting && !is_overload)
    begin
    if(is_transmitting)
      begin
        if(!(present_state == ERROR_PASSIVE && ack_error) && !( (frame_state == ARB_PHASE_1 || frame_state == ARB_PHASE_2) && stuff_error))
          tec_next = (tec >= 504) ? 511 : tec + 8;
      end
    else
      rec_next = (rec >= 255) ? 255 : rec + 1;
    end
    else if(rx_done)
    begin
      if(rec > 127)
        rec_next = 119; // REC rules say rec can be dropped to 119 to 127 on an RX done
      else if (rec > 0)
        rec_next = rec - 1;
      else
        rec_next = 0;
    end
    else if(tx_done)
      tec_next = (tec > 0) ? tec - 1 : 0; 
  end
  else if(bit_en && present_state == BUS_OFF && next_state == ERROR_ACTIVE)
  begin
    rec_next = 0;
    tec_next = 0;
  end

end
endmodule
