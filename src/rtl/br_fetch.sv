// br_fetch — the render engine's burst fetch engine on its DDR read master (buckets, uniforms, programs).
//   fe_go (strobe, with fe_a / fe_n): fetch fe_n bursts from word address fe_a into the fetch FIFO (16 x 256 bits);
//   the consumer reads the head (rf_nonempty, rf_head) and pops it with rf_pop; fe_done = every burst returned and
//   popped. Reads are issued while fewer than 15 bursts are outstanding or buffered.
//   r_en / r_addr / r_rdy / r_valid / rd_data: the read master (rd_data is the arbiter's shared read data).
`default_nettype none
module br_fetch (
    input  wire         clk, rst,
    input  wire         fe_go,
    input  wire [28:0]  fe_a,
    input  wire [9:0]   fe_n,
    input  wire         rf_pop,
    output wire         rf_nonempty,
    output wire [255:0] rf_head,
    output wire         fe_done,
    output reg          r_en,
    output reg  [28:0]  r_addr,
    input  wire         r_rdy, r_valid,
    input  wire [255:0] rd_data
);
    (* max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    reg  [9:0]   fe_tot, fe_iss, fe_pop;
    reg  [255:0] rf_mem [0:15]; reg [3:0] rf_wp, rf_rp;
    assign rf_nonempty = rf_wp != rf_rp;
    assign rf_head = rf_mem[rf_rp];
    assign fe_done = (fe_pop == fe_tot);                    // every burst returned and popped
    // reads accepted and not returned; when a fetch starts while the last one's reads are still out (its frame was
    // aborted), that many returns are dropped
    reg  [4:0]   n_out, n_drop;
    wire [4:0]   n_out_n = n_out + 5'(r_en && r_rdy) - 5'(r_valid);
    always @(posedge clk) begin
        n_out <= rst_q ? 5'd0 : n_out_n;
        if (rst_q)                          n_drop <= 5'd0;
        else if (fe_go)                     n_drop <= n_out_n;
        else if (r_valid && n_drop != 5'd0) n_drop <= n_drop - 5'd1;
    end
    always @(posedge clk) begin
        if (rst_q) begin r_en <= 1'b0; fe_tot <= 10'd0; fe_iss <= 10'd0; fe_pop <= 10'd0; rf_wp <= 4'd0; rf_rp <= 4'd0; end
        else if (fe_go) begin
            r_en <= 1'b0; r_addr <= fe_a; fe_tot <= fe_n; fe_iss <= 10'd0; fe_pop <= 10'd0; rf_wp <= 4'd0; rf_rp <= 4'd0;
        end else begin
            if (r_en && r_rdy) begin r_en <= 1'b0; fe_iss <= fe_iss + 10'd1; r_addr <= r_addr + 29'd8; end
            else if (!r_en && fe_iss != fe_tot && (fe_iss - fe_pop) < 10'd15) r_en <= 1'b1;
            if (r_valid && n_drop == 5'd0) begin rf_mem[rf_wp] <= rd_data; rf_wp <= rf_wp + 4'd1; end
            if (rf_pop) begin rf_rp <= rf_rp + 4'd1; fe_pop <= fe_pop + 10'd1; end
        end
    end
endmodule
`default_nettype wire
