//============================================================================
//  CPU ROM cache, from Arcade-IremM90 (rtl/rom_cache.sv).
//
//  256 lines of 4 words, direct mapped, filled with one 64-bit burst from
//  SDRAM ch3. A hit costs the CPU one clock (the tag check); a miss holds it
//  for the fill. The V35's bus cycle is 4 X1 clocks, shorter than an SDRAM
//  read, so uncached ROM reads could not keep the CPU at speed.
//============================================================================

import m72_pkg::*;

module rom_cache(
    input clk,
    input ce,
    input reset,

    input clk_ram,
    
    output reg [24:0]   sdr_addr,
    input [63:0]        sdr_data,
    output reg          sdr_req,
    input               sdr_rdy,

    input               flush,      // held: every line is invalidated, one a clock (savestates)
    input               read,
    input [18:0]        rom_word_addr,
    output [15:0]       rom_data,
    output              rom_ready
);

localparam CACHE_WIDTH = 8;

// A tag is {valid, version, address bits 18:CACHE_WIDTH+2}. A flush clears the valid bits, so a
// savestate's save and its restore resume with the same (empty) cache and the same stalls.
wire [19-CACHE_WIDTH:0] tag = { 1'b1, version, rom_word_addr[18:CACHE_WIDTH+2] };
wire [CACHE_WIDTH-1:0] index = rom_word_addr[CACHE_WIDTH+1:2];

reg [1:0] version;
reg [63:0] cache_data[2**CACHE_WIDTH];
reg [19-CACHE_WIDTH:0] cache_tag[2**CACHE_WIDTH];

reg [63:0] cache_line;
reg [19-CACHE_WIDTH:0] cached_tag;

reg [CACHE_WIDTH-1:0] flush_index = 0;
reg flush_done = 0;

always_comb begin
    case(rom_word_addr[1:0])
    2'b00: rom_data = cache_line[15:0];
    2'b01: rom_data = cache_line[31:16];
    2'b10: rom_data = cache_line[47:32];
    2'b11: rom_data = cache_line[63:48];
    endcase
end

enum { IDLE, CACHE_CHECK, SDR_WAIT } state = IDLE;
reg read_req, read_ack;
reg prev_reset;

// rom_ready is low from the clock a read starts until its line is known to be in cache_line: the
// clock after the start on a hit (the tag check), or once the fill is done on a miss. `checked`
// holds it high for the rest of the read.
reg checked;
wire hit = cached_tag == tag;
assign rom_ready = ~read | checked | (state == CACHE_CHECK && hit);
always_ff @(posedge clk) begin
    
    cache_line <= cache_data[index];
    cached_tag <= cache_tag[index];
    
    prev_reset <= reset;
    
    if (~read) checked <= 0;

    if (~flush) begin
        flush_index <= 0;
        flush_done <= 0;
    end else if (~flush_done) begin
        cache_tag[flush_index] <= '0;
        flush_index <= flush_index + 1'd1;
        if (&flush_index) flush_done <= 1;
    end

    if (reset) begin
        checked <= 0;
        state <= IDLE;
        if (~prev_reset) version <= version + 2'd1;
    end else if (ce) begin
        if (read && ~checked && state == IDLE) begin
            state <= CACHE_CHECK;
        end else if (state == CACHE_CHECK) begin
            if (hit) begin
                state <= IDLE;
                checked <= read;
            end else begin
                sdr_addr <= { REGION_CPU_ROM.base_addr[24:20], rom_word_addr[18:2], 3'b000 };
                read_req <= ~read_req;
                state <= SDR_WAIT;
            end
        end else if (state == SDR_WAIT) begin
            if (read_req == read_ack && ~flush) begin
                cache_tag[index] <= tag;
                checked <= read;
                state <= IDLE;
            end
        end
    end
end


reg read_req_prev;
always_ff @(posedge clk_ram) begin
    sdr_req <= 0;
    read_req_prev <= read_req;

    if (sdr_rdy) begin
        cache_data[index] <= sdr_data;
        read_ack <= read_req;
    end

    if (read_req != read_req_prev) begin
        sdr_req <= 1;
    end        
end



endmodule