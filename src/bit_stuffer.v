module bit_stuffer(
input wire clk,rst_n,
input wire bit_en, // when to advance to next bit

input wire tx_raw_data, // tx data/crc data prior to stuffing
input wire prev_bit, // previous stored bit
input wire stuff_active, // when to activate stuffing or not

output reg tx_bit, //stuffed bit output
output wire tx_stuffed // bit stuffed or not
);

reg [2:0] count,next_count;

assign tx_stuffed = stuff_active && (count == 5);

always@(posedge clk or negedge rst_n)
begin
  if(!rst_n)
  begin
      count <= 0;
  end
  else
  begin
      count <= (stuff_active) ? next_count : 0;
  end
end

always@(*)
begin
  next_count = count;
  
  if(bit_en)
  begin
    if(prev_bit == tx_raw_data)
    begin
      if(count == 5)
      begin
        next_count = 1; // stuffed bit is now what we track
      end
      else
      begin
        next_count = count + 1;
      end
    end
    else
    begin
      next_count = 1; // keep track of the new bit now, bus should never have 6 of the same bits while stuffing is active
    end
  end

  if(!stuff_active)
    tx_bit = tx_raw_data;
  else if(count == 5)
    tx_bit = ~prev_bit;
  else
    tx_bit = tx_raw_data;
end
endmodule
