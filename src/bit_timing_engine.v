
module bit_timing_engine(
input wire clk,rst_n,
input wire rx_sync,
input wire [4:0] frame_state,

input wire [9:0] brp,
input wire [2:0] prop_seg,phase_seg1,phase_seg2,
input wire [1:0] sjw,

input wire prev_bit, // last sampled rx bit

output wire sof_detected,
output wire rx_sample,
output wire bit_en
);

localparam IDLE = 5'd0;

localparam SEG_SYNC = 3'd0;
localparam SEG_PROP = 3'd1;
localparam SEG_PHASE1 = 3'd2;
localparam SEG_PHASE2 = 3'd3;

reg [2:0] present_state,next_state;

reg prev_raw_bit;
wire falling_edge = prev_raw_bit & ~rx_sync;

assign sof_detected = (frame_state == IDLE) && falling_edge;
assign rx_sample = (present_state == SEG_PHASE1) && (next_state == SEG_PHASE2);
assign bit_en = (present_state == SEG_PHASE2) && (next_state == SEG_SYNC);

reg [9:0] tq_count,tq_count_next;
wire tq_tick = (tq_count == brp); //prescaler, convert clocks to ticks based on brp

reg [5:0] total_tq_count,total_tq_count_next;
reg resync_done; // only 1 resync per bit time

reg [4:0] new_phase1,new_phase1_next,new_phase2,new_phase2_next;

always@(posedge clk or negedge rst_n)
begin
  if(!rst_n)
  begin
    prev_raw_bit <= 1; // default recessive
    present_state <= SEG_SYNC;
    tq_count <= 0;
    total_tq_count <= 0;
    resync_done <= 0;
    new_phase1 <= 0;
    new_phase2 <= 0;
  end
  else
  begin
    prev_raw_bit <= rx_sync; // purely for sampling for SOF
    present_state <= next_state;
    tq_count <= tq_count_next;
    total_tq_count <= total_tq_count_next;
    new_phase1 <= new_phase1_next;
    new_phase2 <= new_phase2_next;

    if(sof_detected || present_state == SEG_SYNC) // reset every new bit time
      resync_done <= 0;
    elseif(falling_edge && present_state != SEG_SYNC) //only once per bit time
      resync_done <= 1;

  end
end

always@(*)
begin
  next_state = present_state;
  tq_count_next = (tq_tick || sof_detected) ? 0 : tq_count + 1; //reset with every tick or sof detected
  total_tq_count_next = total_tq_count;

  new_phase1_next = new_phase1; // default should be the normal phases 
  new_phase2_next = new_phase2;

  if(falling_edge && !resync_done) //resync done will assert next cycle so new will be calculated only once not for both phases
  begin
    if(present_state == SEG_PHASE1)
      new_phase1 = // formula;
    else if (present_state == SEG_PHASE2)
      new_phase2 = // formula;
  end

  if(sof_detected)
  begin
    next_state = SEG_PROP;
    total_tq_count_next = 1; //to account for the tq of sync seg
  end
  else if(tq_tick)
  begin
    case(present_state)
    SEG_SYNC:
      next_state = SEG_PROP;
    SEG_PROP:
      if(total_tq_count == prop_seg + 1) //total tq is 1 already when entering so offset by 1
         next_state = SEG_PHASE1;
    SEG_PHASE1:
      if(total_tq_count == new_phase1 + prop_seg + 1) // accounting for tq of the previous 2 segments
        next_state = SEG_PHASE2;
    SEG_PHASE2:
      if(total_tq_count == new_phase2 + new_phase1 + prop_seg + 1) // accounting for tq of all previously
        next_state = SEG_SYNC;
    default:
        next_state = SEG_SYNC;
    endcase
    total_tq_count_next = (next_state == SEG_SYNC) ? 0 : total_tq_count + 1;
  end

end
endmodule
