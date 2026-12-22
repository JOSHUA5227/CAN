module apb_can_cdc(

input wire pclk,p_rst_n,
input wire can_clk,can_rst_n,

input wire p_update,
output wire p_update_pending,

input wire p_can_en,
input wire [1:0] p_can_mode,
input wire [9:0] p_brp,
input wire [2:0] p_prop_seg,p_phase_seg1,p_phase_seg2,
input wire [1:0] p_sjw,
input wire p_filter0_en,p_filter1_en,
input wire p_filter0_ide,p_filter1_ide,
input wire [28:0] p_filter0_id,p_filter1_id,
input wire [28:0] p_filter0_mask,p_filter1_mask,


output reg c_can_en,
output reg [1:0] c_can_mode,
output reg [9:0] c_brp,
output reg [2:0] c_prop_seg,c_phase_seg1,c_phase_seg2,
output reg [1:0] c_sjw,
output reg c_filter0_en,c_filter1_en,
output reg c_filter0_ide,c_filter1_ide,
output reg [28:0] c_filter0_id,c_filter1_id,
output reg [28:0] c_filter0_mask,c_filter1_mask,

input wire p_tx_req,
output wire p_tx_pending,

input wire p_tx_ide,
input wire [28:0] p_tx_id,
input wire p_tx_rtr,
input wire [3:0] p_tx_dlc,
input wire [63:0] p_tx_data,

input wire c_tx_done,
output reg c_tx_req,

output reg c_tx_ide,
output reg [28:0] c_tx_id,
output reg c_tx_rtr,
output reg [3:0] c_tx_dlc,
output reg [63:0] c_tx_data

);

localparam LISTEN_ONLY = 2'd2;

reg [143:0] p_cfg_reg;
reg p_cfg_req_tog;
reg [1:0] p_cfg_ack_sync;

reg [2:0] c_cfg_req_sync;
reg c_cfg_ack_tog;

assign p_update_pending = (p_cfg_req_tog != p_cfg_ack_sync[1]);

always@(posedge pclk or negedge p_rst_n)
begin
  if(!p_rst_n)
  begin
    p_cfg_reg <= 0;
    p_cfg_req_tog <= 0;
    p_cfg_ack_sync <= 0;
  end
  else
  begin
    p_cfg_ack_sync <= {p_cfg_ack_sync[0],c_cfg_ack_tog};
    if(p_update && !p_update_pending)
    begin
      p_cfg_reg <= {p_can_en, p_can_mode, p_brp, p_prop_seg, p_phase_seg1, p_phase_seg2, p_sjw,p_filter0_en, p_filter1_en, p_filter0_ide, p_filter1_ide,p_filter0_id, p_filter1_id, p_filter0_mask, p_filter1_mask};
      p_cfg_req_tog <= ~p_cfg_req_tog;
    end
  end
end

wire c_cfg_pulse;
assign c_cfg_pulse = c_cfg_req_sync[2] ^ c_cfg_req_sync[1];

always@(posedge can_clk or negedge can_rst_n)
begin
  if(!can_rst_n)
  begin
    c_cfg_req_sync <= 0;
    c_cfg_ack_tog <= 0;
    {c_can_en, c_can_mode, c_brp, c_prop_seg, c_phase_seg1, c_phase_seg2, c_sjw,c_filter0_en, c_filter1_en, c_filter0_ide, c_filter1_ide,c_filter0_id, c_filter1_id, c_filter0_mask, c_filter1_mask} <= 0;
  end
  else
  begin
    c_cfg_req_sync <= {c_cfg_req_sync[1:0],p_cfg_req_tog};
    if(c_cfg_pulse)
    begin
      {c_can_en, c_can_mode, c_brp, c_prop_seg, c_phase_seg1, c_phase_seg2, c_sjw,c_filter0_en, c_filter1_en, c_filter0_ide, c_filter1_ide,c_filter0_id, c_filter1_id, c_filter0_mask, c_filter1_mask} <= p_cfg_reg;
      c_cfg_ack_tog <= ~c_cfg_ack_tog;
    end
  end
end

reg [98:0] p_tx_hold;
reg p_tx_req_tog;
reg [1:0] p_tx_ack_sync;

reg [2:0] c_tx_req_sync;
reg c_tx_ack_tog;

assign p_tx_pending = (p_tx_req_tog != p_tx_ack_sync[1]);

always @(posedge pclk or negedge p_rst_n)
begin
  if (!p_rst_n)
  begin
    p_tx_hold <= 0; 
    p_tx_req_tog <= 0;
    p_tx_ack_sync <= 0;
  end 
  else 
  begin
    p_tx_ack_sync <= {p_tx_ack_sync[0], c_tx_ack_tog};
    if (p_tx_req && !p_tx_pending)
    begin
      p_tx_hold <= {p_tx_ide, p_tx_id, p_tx_rtr, p_tx_dlc, p_tx_data};
      p_tx_req_tog <= ~p_tx_req_tog;
    end
  end
end

wire c_tx_pulse = c_tx_req_sync[2] ^ c_tx_req_sync[1];

always @(posedge can_clk or negedge can_rst_n)
begin
  if (!can_rst_n)
  begin
    c_tx_req_sync <= 3'b000;
    c_tx_ack_tog  <= 1'b0;
    c_tx_req      <= 1'b0;
    {c_tx_ide, c_tx_id, c_tx_rtr, c_tx_dlc, c_tx_data} <= 0;
  end
  else
  begin
    c_tx_req_sync <= {c_tx_req_sync[1:0], p_tx_req_tog};
    if (c_tx_pulse)
    begin
      {c_tx_ide, c_tx_id, c_tx_rtr, c_tx_dlc, c_tx_data} <= p_tx_hold;
      c_tx_req <= (c_can_mode != LISTEN_ONLY);
      c_tx_ack_tog <= c_tx_req_sync[1];
    end 
    else if(c_tx_done || (c_can_mode == LISTEN_ONLY))
    begin
      c_tx_req <= 0;
    end
  end
end
endmodule
