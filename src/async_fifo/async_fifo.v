module async_fifo#(
parameter WIDTH = 32,
parameter DEPTH = 8
)(
input wire wclk,rclk,
input wire w_rst_n,r_rst_n,

input wire r_en,w_en,

input wire [WIDTH-1:0] w_data,
output reg [WIDTH-1:0] r_data,

output wire full,empty,
output wire [$clog2(DEPTH):0] fifo_count, // fifo cout

output wire r_full //APB side full pointer
);

localparam ADDR_WIDTH = $clog2(DEPTH);
localparam PTR_WIDTH = ADDR_WIDTH +1;

reg [WIDTH-1:0] mem [DEPTH-1:0];

reg [PTR_WIDTH-1:0] w_ptr,r_ptr; // raw pointers
wire [PTR_WIDTH-1:0] w_ptr_next,w_g_ptr_next,r_ptr_next,r_g_ptr_next;

reg [PTR_WIDTH-1:0] w_g_ptr,r_g_ptr; // gray converted pointers

wire [PTR_WIDTH-1:0] sync_w_ptr,sync_r_ptr; // synchronized pointers

wire [PTR_WIDTH-1:0] sync_w_ptr_binary; // for FIFO count in APB side

// WRITE DOMAIN POINTER
assign w_ptr_next = (w_en && !full) ? w_ptr + 1: w_ptr;
assign w_g_ptr_next = (w_ptr_next >> 1) ^ w_ptr_next;

always@(posedge wclk or negedge w_rst_n)
begin
  if(!w_rst_n)
    begin
      w_ptr <= 0;
      w_g_ptr <= 0;
    end
  else
  begin
    w_ptr <= w_ptr_next;
    w_g_ptr <= w_g_ptr_next;
  end
end


// READ DOMAIN POINTER
assign r_ptr_next = (r_en && !empty) ? r_ptr + 1: r_ptr;
assign r_g_ptr_next = (r_ptr_next >> 1) ^ r_ptr_next;

always@(posedge rclk or negedge r_rst_n)
begin
  if(!r_rst_n)
    begin
      r_ptr <= 0;
      r_g_ptr <= 0;
    end
  else
  begin
    r_ptr <= r_ptr_next;
    r_g_ptr <= r_g_ptr_next;
  end
end

//MEMORY ACCESS
always@(posedge wclk)
begin
  if(w_en && !full)
    mem[w_ptr[ADDR_WIDTH-1:0]] <= w_data;
end

always@(*)
begin
    r_data = mem[r_ptr[ADDR_WIDTH-1:0]];
end

// WRITE POINTER CROSSING
sync_multi #(.WIDTH(PTR_WIDTH)) u_w_sync (.clk(rclk),.rst_n(r_rst_n),.din(w_g_ptr),.dout(sync_w_ptr));

// READ POINTER CROSSING
sync_multi #(.WIDTH(PTR_WIDTH)) u_r_sync (.clk(wclk),.rst_n(w_rst_n),.din(r_g_ptr),.dout(sync_r_ptr));

assign full = (w_g_ptr == {~sync_r_ptr[PTR_WIDTH-1:PTR_WIDTH-2],sync_r_ptr[PTR_WIDTH-3:0]}) ? 1 : 0;
assign empty = (r_g_ptr == sync_w_ptr) ? 1: 0;

g2b #(.WIDTH(PTR_WIDTH)) u_g2b (.inp(sync_w_ptr),.outp(sync_w_ptr_binary));

wire [ADDR_WIDTH + 1 : 0] fifo_count_r;
assign fifo_count_r = sync_w_ptr_binary - r_ptr;
assign fifo_count = fifo_count_r[ADDR_WIDTH:0];

assign r_full = (fifo_count == DEPTH);
endmodule

