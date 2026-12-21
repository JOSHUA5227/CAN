module can_rx_sample(
input wire clk,
input wire rst_n,
input wire sample_en,

input wire rx_raw_bit,

output wire rx_sync_bit,
output reg rx_sampled_bit
);

reg q1,q0;

assign rx_sync_bit = q1;

always @(posedge clk or negedge rst_n)
begin
    if(!rst_n)
    begin
        q0 <= 1;
        q1 <= 1;
        rx_sampled_bit <= 1;
    end
    else
    begin
      q0 <= rx_raw_bit;
      q1 <= q0;

      if(sample_en)
      rx_sampled_bit <= q1;
    end
end

endmodule
