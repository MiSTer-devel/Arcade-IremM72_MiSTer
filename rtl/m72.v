//============================================================================
//  Irem M72 for MiSTer FPGA - Main module
//
//  Copyright (C) 2022 Martin Donlon
//
//  This program is free software; you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the Free
//  Software Foundation; either version 2 of the License, or (at your option)
//  any later version.
//
//  This program is distributed in the hope that it will be useful, but WITHOUT
//  ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
//  FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
//  more details.
//
//  You should have received a copy of the GNU General Public License along
//  with this program; if not, write to the Free Software Foundation, Inc.,
//  51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
//============================================================================

import m72_pkg::*;

module m72 #(
    parameter [63:0] SS_VERSION = 64'd0
) (
    input CLK_32M,
    input CLK_96M,

    input reset_n,
    output reg ce_pix,

    input board_cfg_t board_cfg,
    
    input z80_reset_n,

    output [7:0] R,
    output [7:0] G,
    output [7:0] B,

    output HSync,
    output VSync,
    output HBlank,
    output VBlank,

    output [15:0] AUDIO_L,
    output [15:0] AUDIO_R,

    input [1:0] coin,
    input [1:0] start_buttons,
    input [3:0] p1_joystick,
    input [3:0] p2_joystick,
    input [3:0] p1_buttons,
    input [3:0] p2_buttons,
    input service_button,
    input [15:0] dip_sw,

    input pause_rq,

    // savestates: DDR slot window + host handshake
    ddr_if.to_host ddr,
    input [1:0] ss_index,
    input ss_do_save,
    input ss_do_restore,
    output [3:0] ss_state_out,

    output [24:0] sdr_sprite_addr,
    input [63:0] sdr_sprite_dout,
    output sdr_sprite_req,
    input sdr_sprite_rdy,

    output [24:0] sdr_bg_addr,
    input [31:0] sdr_bg_dout,
    output sdr_bg_req,
    input sdr_bg_rdy,

    output [24:0] sdr_cpu_addr,
    input [63:0] sdr_cpu_dout,
    output [15:0] sdr_cpu_din,
    output sdr_cpu_req,
    output sdr_cpu_mem_rq,
    input sdr_cpu_rdy,
    output [1:0] sdr_cpu_wr_sel,

    input [16:0] hs_address,
    output [7:0] hs_data_out,
    output hs_data_ready,
    input [7:0] hs_data_in,
    input hs_read_enable,
    input hs_write_enable,
    

    input clk_bram,
    input bram_wr,
    input [7:0] bram_data,
    input [19:0] bram_addr,
    input [4:0] bram_cs,

    input en_layer_a,
    input en_layer_b,
    input en_sprites,
    input en_layer_palette,
    input en_sprite_palette,
    input en_audio_filters,

    input sprite_freeze,

    input video_timing_t video_timing
);

// Divide 32Mhz clock by 4 for pixel clock
reg paused /* verilator public_flat_rd */ = 0;
reg [8:0] paused_v;
reg [9:0] paused_h;

// The GLOBAL savestate section (see below) covers registers owned by three
// different always blocks. Synthesis will not resolve a register driven from
// more than one block, so the section decodes its write here and every owner
// applies the restore itself. Assigned from the ssbus after ssb is declared.
reg        ss_glb_wr;
reg [2:0]  ss_glb_addr;
reg [63:0] ss_glb_data;

// Pause acquisition. A savestate pause first parks the V35 (its state port: it runs to an
// instruction boundary and freezes with its bus at rest) and waits for the sprite DMA to be idle
// (TNSL), so every RAM port the savestate hijacks is inert. Once parked, no further CPU clock
// enables are issued (ss_cpu_quiesce).
wire pause_rq_any = pause_rq | ss_pause;
wire ss_quiesced = v35_ss_parked & TNSL;
wire ss_cpu_quiesce = ss_pause & v35_ss_parked;

always @(posedge CLK_32M) begin
    if (pause_rq_any & ~paused) begin
        if (~DBEN & (~ss_pause | ss_quiesced)) begin
            paused <= 1;
            paused_v <= V;
            paused_h <= H;
        end
    end else if (~pause_rq_any & paused) begin
        paused <= ~(V == paused_v && H == paused_h);
    end

    // GLOBAL savestate restore of the pause resume point.
    if (ss_glb_wr) begin
        case (ss_glb_addr)
        3'd3: paused_v <= ss_glb_data[8:0];
        3'd4, 3'd5, 3'd6, 3'd7: paused_h <= ss_glb_data[9:0];
        default: ;
        endcase
    end
end

// V35 clock enable: X1's rising edge, 16MHz (MASTER_CLOCK/2). The core divides it by 2 (PRC) for
// its 8MHz CPU clock.
//
// Steady-rate train with catch-up (as in the IGSPGM core): a free-running reference counts the
// 16MHz X1 clocks the board would have given; the CPU's own count chases it whenever it is
// behind, so an SDRAM ROM stall defers X1 clocks instead of losing them (the board's ROMs have no
// such stall). While catching up `ce_cpu` is high on consecutive clocks; the V35 takes that, as
// on M90. The reference stops with `paused`, so no backlog builds across a pause.
//
// Video waits are not modelled here: a tile write is held through the V35's READY pin (below), as
// on the board, so the core keeps running its internal logic while the bus cycle stretches.
//
// `ce_cpu` itself is combinational, so a stall that starts on this clock (the strobe of a new ROM
// read, rom_cache's tag check) withholds this clock's enable. The reference stops 1023 clocks
// ahead rather than wrap, so a long stall loses time instead of corrupting the count.
reg ce_steady_div;
reg [9:0] ce_steady_count;
reg [9:0] ce_cpu_count;

wire ce_due = ~paused & ~ss_cpu_quiesce & (ce_cpu_count != ce_steady_count);
wire ce_cpu = ce_due & ~cpu_stall;

always @(posedge CLK_32M) begin
    if (~paused && ~ss_cpu_quiesce) begin
        ce_steady_div <= ~ce_steady_div;
        if (ce_steady_div && (ce_steady_count - ce_cpu_count) != 10'h3ff)
            ce_steady_count <= ce_steady_count + 10'd1;
    end

    if (ce_due & ~cpu_stall) ce_cpu_count <= ce_cpu_count + 10'd1;

    // GLOBAL savestate restore of the CE train. Only reachable while
    // ss-paused, so it can never collide with the ~paused arm above.
    if (ss_glb_wr) begin
        case (ss_glb_addr)
        3'd1: ce_steady_count <= ss_glb_data[9:0];
        3'd2: ce_cpu_count <= ss_glb_data[9:0];
        3'd3: ce_steady_div <= ss_glb_data[9];
        default: ;
        endcase
    end
end

wire ce_pix_half;
jtframe_frac_cen #(2) pixel_cen
(
    .clk(CLK_32M),
    .n(10'd1),
    .m(10'd4),
    .cen({ce_pix_half, ce_pix})
);

wire clock = CLK_32M;

/* Global signals from schematics, from the V35's pins (rtl/V35/v35.sv). The address is valid
 * while a strobe is low; n_mreq is only asserted then. Reads and writes are levels for the
 * strobe's length. The bus is presented word-aligned (cpu_mem_addr[0]==0) with per-byte enables
 * in cpu_be: an odd byte is on D15-D8, and the V35 splits an odd-address word into two cycles. */
wire        cpu_n_mreq, cpu_n_mstb, cpu_n_iostb, cpu_r_w, cpu_n_ube, cpu_n_bcyc;
wire [19:0] cpu_addr;

wire mem_rd = ~cpu_n_mreq & cpu_n_iostb & cpu_r_w;
wire mem_wr = ~cpu_n_mreq & ~cpu_n_mstb & ~cpu_r_w;
wire io_rd  = ~cpu_n_iostb & cpu_r_w;
wire io_wr  = ~cpu_n_iostb & ~cpu_r_w;

wire IOWR = io_wr; // IO Write
wire IORD = io_rd; // IO Read
wire MWR = mem_wr; // Mem Write
wire MRD = mem_rd; // Mem Read
wire DBEN = io_rd | io_wr | mem_rd | mem_wr;

wire TNSL;

wire m84 = board_cfg.m84;

wire [19:0] cpu_mem_addr = { cpu_addr[19:1], 1'b0 }; // word-aligned CPU address
wire [1:0]  cpu_be = { ~cpu_n_ube, ~cpu_addr[0] };    // [0]=low byte (A0==0), [1]=high byte
wire [15:0] cpu_dout;       // CPU write data
reg  [15:0] cpu_din;        // read data muxed back to the core (combinational)

reg hs_mem_read_lat, hs_mem_write_lat;
wire hs_mem_read = hs_read_enable | hs_mem_read_lat;
wire hs_mem_write = hs_write_enable | hs_mem_write_lat;

wire [15:0] cpu_ram_rom_data;
wire [24:0] cpu_region_addr;
wire cpu_region_writable;

wire bg_a_memrq;
wire bg_b_memrq;
wire bg_palette_memrq;
wire sprite_memrq;
wire sprite_palette_memrq;
wire sound_memrq;
wire work_ram_memrq;

// Tile RAM write wait. The games program WTC so 80000-9FFFF is "2 waits + READY" and PMC1 bit 7
// so P17 is READY; board_b_d holds READY low until the addressed layer's write slot (bg_ready).
// The V35 samples READY in the cycle's first wait, before a write's /MSTB falls, so the wait is
// raised from the address phase: n_bcyc (upper address valid, whole cycle) and R/W low, with the
// layer decoded here from A19-A14 (latched at /MREQ's fall). address_translator can't be used: it
// sees the full address only while a strobe is low.
//
// There is no sprite RAM wait. The games give C0000-DFFFF zero waits (READY is ignored there) and
// poll TNSL (port 02 bit 7) after starting the DMA before they write sprite RAM.
wire bg_ready;
wire tile_wr_cycle = ~cpu_n_bcyc & ~cpu_r_w & (cpu_addr[19:15] == 5'b10000);
wire tile_wr_wait_a = tile_wr_cycle & ~cpu_addr[14];   // 80000-83FFF
wire tile_wr_wait_b = tile_wr_cycle &  cpu_addr[14];   // 84000-87FFF

// CPU ROM: the V35 reads it through rom_cache (SDRAM ch3, 64-bit line fills). The CPU is held
// (no X1 clock) from the clock a ROM read's strobe falls until its line is in the cache: one
// clock on a hit, the fill on a miss. The catch-up repays it. ROM is never written.
wire cpu_rom_read = MRD & ls245_en;
wire cpu_rom_ready;
wire cpu_stall = ~cpu_rom_ready;

rom_cache rom_cache(
    .clk(CLK_32M),
    .ce(1'b1),
    .reset(~reset_n),

    .clk_ram(CLK_96M),

    .sdr_addr(sdr_cpu_addr),
    .sdr_data(sdr_cpu_dout),
    .sdr_req(sdr_cpu_req),
    .sdr_rdy(sdr_cpu_rdy),

    .flush(ss_paused),
    .read(cpu_rom_read),
    .rom_word_addr({1'b0, cpu_region_addr[18:1]}),
    .rom_data(cpu_ram_rom_data),
    .rom_ready(cpu_rom_ready)
);

assign sdr_cpu_din = 16'd0;
assign sdr_cpu_wr_sel = 2'b00;
assign sdr_cpu_mem_rq = 1'b0;

reg b_d_dout_valid_lat, obj_pal_dout_valid_lat, sound_dout_valid_lat, sprite_dout_valid_lat;
reg work_ram_dout_valid_lat;
wire work_ram_dout_valid = MRD & work_ram_memrq;

always @(posedge CLK_32M or negedge reset_n)
begin
    if (!reset_n) begin
        b_d_dout_valid_lat <= 0;
        obj_pal_dout_valid_lat <= 0;
        sound_dout_valid_lat <= 0;
        sprite_dout_valid_lat <= 0;
        work_ram_dout_valid_lat <= 0;
    end else begin
        hs_mem_read_lat <= hs_read_enable;
        hs_mem_write_lat <= hs_write_enable;

        b_d_dout_valid_lat <= b_d_dout_valid;
        obj_pal_dout_valid_lat <= obj_pal_dout_valid;
        sound_dout_valid_lat <= sound_dout_valid;
        sprite_dout_valid_lat <= sprite_dout_valid;
        work_ram_dout_valid_lat <= work_ram_dout_valid;
    end
end

// CPU work RAM: 64Kx16 block RAM covering the full 128KB window every memory
// map decodes (rtype uses 0x40000-0x43fff of the 0x40000-0x5ffff window).
// Port A is the CPU; port B serves the hiscore module (only active while the
// core is paused) behind the savestate adaptor (only active while savestate-
// quiesced), so the two secondary masters never contend.
wire [15:0] work_ram_dout;
wire [15:0] work_ram_q_b;

wire        work_ram_wren_b;
wire [1:0]  work_ram_be_b;
wire [15:0] work_ram_addr_b;
wire [15:0] work_ram_data_b;

ram_be_ss_adaptor #(.WIDTHAD(16), .SS_IDX(SSIDX_WORK_RAM)) work_ram_ss(
    .clk(CLK_32M),

    .wren_in(hs_write_enable),
    .byteena_in({hs_address[0], ~hs_address[0]}),
    .addr_in(hs_address[16:1]),
    .data_in({hs_data_in, hs_data_in}),

    .wren_out(work_ram_wren_b),
    .byteena_out(work_ram_be_b),
    .addr_out(work_ram_addr_b),
    .data_out(work_ram_data_b),

    .q(work_ram_q_b),

    .ssbus(ssb[SSIDX_WORK_RAM])
);

dualport_ram_be #(.BYTES(2), .WIDTHAD(16)) work_ram(
    .clock_a(CLK_32M),
    .wren_a(MWR & work_ram_memrq),
    .byteena_a(cpu_be),
    .address_a(cpu_mem_addr[16:1]),
    .data_a(cpu_dout),
    .q_a(work_ram_dout),

    .clock_b(CLK_32M),
    .wren_b(work_ram_wren_b),
    .byteena_b(work_ram_be_b),
    .address_b(work_ram_addr_b),
    .data_b(work_ram_data_b),
    .q_b(work_ram_q_b)
);

// Hiscore access completion: the BRAM read is valid one clock after the
// address latch; answer (and ack writes) two clocks after the enable edge.
// The hiscore module holds its enables until hs_data_ready pulses.
reg [1:0] hs_pipe;
always_ff @(posedge CLK_32M) begin
    hs_data_ready <= 0;
    hs_pipe <= {hs_pipe[0], 1'b0};
    if ((hs_read_enable & ~hs_mem_read_lat) || (hs_write_enable & ~hs_mem_write_lat))
        hs_pipe[0] <= 1;
    if (hs_pipe[1]) begin
        hs_data_out <= hs_address[0] ? work_ram_q_b[15:8] : work_ram_q_b[7:0];
        hs_data_ready <= 1;
    end
end

//////////////////////////////////
//// SAVESTATES
//
// ssbus fabric: memory_stream (in save_state_data) gathers/scatters chunk
// data between the DDR slot window and the per-section slaves below.  The
// controller FSM quiesces the core via the pause mechanism (plus the V35
// park and sprite-DMA-idle terms), then hands the streamer the bus.

reg ss_write /* verilator public_flat_rd */ = 0;
reg ss_read /* verilator public_flat_rd */ = 0;
wire ss_busy;
reg [63:0] ss_restored_version /* verilator public_flat */ = 0;

ssbus_if ssbus();
ssbus_if ssb[SSIDX_COUNT]();

ssbus_mux #(.COUNT(SSIDX_COUNT)) ssmux(
    .clk(CLK_32M),
    .slave(ssbus),
    .masters(ssb)
);

// GLOBAL section write decode, consumed by the blocks that own each register.
always_comb begin
    ss_glb_wr   = ssb[SSIDX_GLOBAL].access(SSIDX_GLOBAL) & ssb[SSIDX_GLOBAL].write;
    ss_glb_addr = ssb[SSIDX_GLOBAL].addr[2:0];
    ss_glb_data = ssb[SSIDX_GLOBAL].data;
end

save_state_data save_state_data(
    .clk(CLK_32M),
    .reset(0),

    .ddr(ddr),

    .index(ss_index),
    .read_start(ss_read),
    .write_start(ss_write),
    .busy(ss_busy),

    .ssbus(ssbus)
);

typedef enum bit [3:0] {
    SST_IDLE               = 4'd0,
    SST_SAVE_WAIT_PAUSE    = 4'd1,
    SST_SAVE_SETTLE        = 4'd2,
    SST_SAVE_WAIT_WRITE    = 4'd3,
    SST_RESTORE_WAIT_PAUSE = 4'd6,
    SST_RESTORE_WAIT_READ  = 4'd7,
    SST_RESTORE_DRAIN      = 4'd8
} ss_state_t;

ss_state_t ss_state = SST_IDLE;
assign ss_state_out = ss_state;

logic ss_pause /* verilator public_flat_rd */;
logic ss_restore_active;
reg ss_restore_done;   // 1-clk pulse late in the drain: adapters reset to idle
reg ss_restore_hold;   // restore start -> full unpause: gates layer replay
reg [2:0] ss_counter;

wire v35_ss_parked /* verilator public_flat_rd */;
wire ss_paused = ss_pause & paused;

always_comb begin
    ss_pause = 1;
    ss_restore_active = 0;

    case (ss_state)
        SST_IDLE: ss_pause = 0;

        SST_RESTORE_WAIT_PAUSE,
        SST_RESTORE_WAIT_READ,
        SST_RESTORE_DRAIN: ss_restore_active = 1;

        default: begin end
    endcase
end

always_ff @(posedge CLK_32M) begin
    ss_restore_done <= 0;

    // Hold the restore gate from restore start until the core fully resumes
    // (the beam-match unpause happens after the FSM returns to IDLE).
    if (ss_restore_active) ss_restore_hold <= 1;
    else if (~paused) ss_restore_hold <= 0;

    case (ss_state)
        SST_IDLE: begin
            if (ss_do_save) ss_state <= SST_SAVE_WAIT_PAUSE;
            if (ss_do_restore) ss_state <= SST_RESTORE_WAIT_PAUSE;
        end

        SST_SAVE_WAIT_PAUSE: begin
            ss_counter <= 0;
            if (ss_paused) ss_state <= SST_SAVE_SETTLE;
        end

        // Let the *_dout_valid_lat / hs pipes clear before the streamer
        // starts hijacking RAM ports.
        SST_SAVE_SETTLE: begin
            ss_counter <= ss_counter + 3'd1;
            if (&ss_counter) begin
                ss_write <= 1;
                ss_state <= SST_SAVE_WAIT_WRITE;
            end
        end

        SST_SAVE_WAIT_WRITE: begin
            if (ss_busy & ss_write) begin
                ss_write <= 0;
            end else if (~ss_busy & ~ss_write) begin
                ss_state <= SST_IDLE;
            end
        end

        SST_RESTORE_WAIT_PAUSE: begin
            ss_counter <= 0;
            if (ss_paused) begin
                ss_read <= 1;
                ss_state <= SST_RESTORE_WAIT_READ;
            end
        end

        SST_RESTORE_WAIT_READ: begin
            if (ss_busy & ss_read) begin
                ss_read <= 0;
            end else if (~ss_busy & ~ss_read) begin
                ss_state <= SST_RESTORE_DRAIN;
            end
        end

        // Drain the V35 state-port writes (and ssbus mux latency) before the
        // V35 is unparked.
        SST_RESTORE_DRAIN: begin
            ss_counter <= ss_counter + 3'd1;
            if (ss_counter == 3'd5) ss_restore_done <= 1;
            if (&ss_counter) ss_state <= SST_IDLE;
        end

        default: ss_state <= SST_IDLE;
    endcase
end

// GLOBAL section: sys_flags, the CE-train counters and the pause resume
// point.  All owner blocks are provably quiescent while ss-paused, so the
// restore writes here cannot race them.
always_ff @(posedge CLK_32M) begin
    ssb[SSIDX_GLOBAL].setup(SSIDX_GLOBAL, 5, 1);
    if (ssb[SSIDX_GLOBAL].access(SSIDX_GLOBAL)) begin
        if (ssb[SSIDX_GLOBAL].read) begin
            case (ssb[SSIDX_GLOBAL].addr[2:0])
            3'd0: ssb[SSIDX_GLOBAL].read_response(SSIDX_GLOBAL, {56'd0, sys_flags});
            3'd1: ssb[SSIDX_GLOBAL].read_response(SSIDX_GLOBAL, {54'd0, ce_steady_count});
            3'd2: ssb[SSIDX_GLOBAL].read_response(SSIDX_GLOBAL, {54'd0, ce_cpu_count});
            3'd3: ssb[SSIDX_GLOBAL].read_response(SSIDX_GLOBAL, {54'd0, ce_steady_div, paused_v});
            default: ssb[SSIDX_GLOBAL].read_response(SSIDX_GLOBAL, {54'd0, paused_h});
            endcase
        end else if (ssb[SSIDX_GLOBAL].write) begin
            // The registers themselves are written by their owning blocks
            // from the ss_glb_* decode; this block only acks.
            ssb[SSIDX_GLOBAL].write_ack(SSIDX_GLOBAL);
        end
    end
end

// VERSION section: build stamp round-trips through the state file so the sim
// can report which build produced a restored state.
always_ff @(posedge CLK_32M) begin
    ssb[SSIDX_VERSION].setup(SSIDX_VERSION, 1, 3); // 1 x 64-bit value (ASCII)
    if (ssb[SSIDX_VERSION].access(SSIDX_VERSION)) begin
        if (ssb[SSIDX_VERSION].read) begin
            ssb[SSIDX_VERSION].read_response(SSIDX_VERSION, SS_VERSION);
        end else if (ssb[SSIDX_VERSION].write) begin
            ss_restored_version <= ssb[SSIDX_VERSION].data[63:0];
            ssb[SSIDX_VERSION].write_ack(SSIDX_VERSION);
        end
    end
end

wire ls245_en, rom0_ce, rom1_ce, ram_cs2;


wire [15:0] switches = { p2_buttons, p2_joystick, p1_buttons, p1_joystick };
wire [15:0] flags = { 8'hff, TNSL, 1'b1, 1'b1 /*TEST*/, 1'b1 /*R*/, coin, start_buttons };

reg [7:0] sys_flags = 0;
wire COIN0 = sys_flags[0];
wire COIN1 = sys_flags[1];
wire SOFT_NL = ~sys_flags[2];
wire CBLK = sys_flags[3];
wire BRQ = ~m84 & ~sys_flags[4];
wire BANK = sys_flags[5];
wire NL = SOFT_NL ^ dip_sw[8];

// TODO BANK, CBLK, NL
always @(posedge CLK_32M) begin
    if (IOWR && cpu_mem_addr[7:1] == 7'h01 && cpu_be[0]) sys_flags <= cpu_dout[7:0];
    else if (ss_glb_wr && ss_glb_addr == 3'd0) sys_flags <= ss_glb_data[7:0];
end

// mux io and memory reads. The bus is word-aligned so no byte shuffling: the
// core samples cpu_din as a full 16-bit word and picks bytes via cpu_be.
always_comb begin
    bit [15:0] d16;
    bit [15:0] io16;

    if (b_d_dout_valid_lat) d16 = b_d_dout;
    else if (obj_pal_dout_valid_lat) d16 = obj_pal_dout;
    else if (sound_dout_valid_lat) d16 = sound_dout;
    else if (sprite_dout_valid_lat) d16 = sprite_dout;
    else if (work_ram_dout_valid_lat) d16 = work_ram_dout;
    else d16 = cpu_ram_rom_data;

    case (cpu_mem_addr[7:1])
    7'h00: io16 = switches;
    7'h01: io16 = flags;
    7'h02: io16 = dip_sw;
    default: io16 = 16'hffff;
    endcase

    cpu_din = (IORD | IOWR) ? io16 : d16;
end

// V35 state port (the SSIDX_V35 section, below). It is requested for the whole savestate (the
// controller's ss_pause); the V35 runs to an instruction boundary and parks. Its resume is a
// fixed number of clocks after ss_req falls, counted on ce, at a save as at a restore.
wire        v35_ss_req = ss_pause;
reg  [9:0]  v35_ss_addr;
reg  [15:0] v35_ss_din;
reg         v35_ss_we, v35_ss_rd;
wire [15:0] v35_ss_dout;
wire        v35_ss_valid;
reg         v35_ss_pending;

// Interrupts: the V35's own controller. INTP0 is the vblank, INTP2 the raster line (iset at
// B0000); MAME's kengo_scanline_interrupt. The board has no uPD71059 and nothing on INT.
V35 v35(
    .clk(CLK_32M),
    .ce(ce_cpu),
    .n_reset(reset_n),

    .addr(cpu_addr),
    .r_w(cpu_r_w),
    .n_ube(cpu_n_ube),
    .n_iostb(cpu_n_iostb),
    .n_mreq(cpu_n_mreq),
    .n_mstb(cpu_n_mstb),
    .n_bcyc(cpu_n_bcyc),

    .ready(bg_ready),
    .n_poll(1'b1),

    .dout(cpu_dout),
    .din(cpu_din),

    .intreq(1'b0),
    .n_intak(),
    .n_intp0(~VBLK),
    // INTP1: probably TNSL (on M72 the sprite DMA's end raises IRQ1), not confirmed for the V35
    // board. Both games mask it (EXIC1=47h) and point its vector at their empty handler.
    .n_intp1(1'b1),
    .n_intp2(~HINT),
    .nmi(1'b0),

    .turbo(1'b0),

    .secure(board_cfg.secure),
    .secure_wr(bram_wr & bram_cs[0]),
    .secure_addr(bram_addr[7:0]),
    .secure_byte(bram_data),

    .ss_req(v35_ss_req),
    .ss_parked(v35_ss_parked),
    .ss_addr(v35_ss_addr),
    .ss_din(v35_ss_din),
    .ss_we(v35_ss_we),
    .ss_rd(v35_ss_rd),
    .ss_dout(v35_ss_dout),
    .ss_valid(v35_ss_valid)
);

// V35: the core's state port, 118h words (000h the format, 001h-023h the shift path, 080h-0FFh
// the register RAM, 100h-117h the SFR bytes and pin keepers; the rest read 0 and ignore
// writes). A read is answered when ss_valid comes back, four clocks after ss_rd; a write is
// acked at once. (From Arcade-IremM90's m90.sv.)
localparam int V35_SS_WORDS = 'h118;

always_ff @(posedge CLK_32M) begin
    ssb[SSIDX_V35].setup(SSIDX_V35, V35_SS_WORDS, 1);
    v35_ss_we <= 0;
    v35_ss_rd <= 0;

    if (ssb[SSIDX_V35].access(SSIDX_V35)) begin
        if (ssb[SSIDX_V35].write) begin
            v35_ss_addr <= ssb[SSIDX_V35].addr[9:0];
            v35_ss_din <= ssb[SSIDX_V35].data[15:0];
            v35_ss_we <= 1;
            ssb[SSIDX_V35].write_ack(SSIDX_V35);
        end else if (ssb[SSIDX_V35].read) begin
            if (~v35_ss_pending) begin
                v35_ss_addr <= ssb[SSIDX_V35].addr[9:0];
                v35_ss_rd <= 1;
                v35_ss_pending <= 1;
            end else if (v35_ss_valid) begin
                ssb[SSIDX_V35].read_response(SSIDX_V35, {48'd0, v35_ss_dout});
            end
        end
    end else begin
        v35_ss_pending <= 0;
    end
end

// The decode takes the full address only during a memory strobe; an I/O cycle decodes A7-A0.
wire m_io = MRD | MWR;
wire sprite_dma;
wire [1:0] iset;
wire [15:0] iset_data;
wire snd_latch1_wr, snd_latch2_wr;

address_translator address_translator(
    .A(m_io ? cpu_mem_addr : {12'h000, cpu_mem_addr[7:0]}),
    .data(cpu_dout),
    .bytesel(cpu_be),
    .rd(m_io ? MRD : IORD),
    .wr(m_io ? MWR : IOWR),
    .M_IO(m_io),
    .DBEN(DBEN),
    .board_cfg(board_cfg),
    .ls245_en(ls245_en),
    .sdr_addr(cpu_region_addr),
    .writable(cpu_region_writable),
    .bg_a_memrq(bg_a_memrq),
    .bg_b_memrq(bg_b_memrq),
    .bg_palette_memrq(bg_palette_memrq),
    .sprite_memrq(sprite_memrq),
    .sprite_palette_memrq(sprite_palette_memrq),
    .sound_memrq(sound_memrq),
    .work_ram_memrq(work_ram_memrq),

    .sprite_dma(sprite_dma),
    .iset(iset),
    .iset_data(iset_data),

    .snd_latch1_wr(snd_latch1_wr),
    .snd_latch2_wr(snd_latch2_wr)
);

wire [8:0] VE, V;
wire [9:0] HE, H;
wire HBLK, VBLK, HS, VS;
wire HINT;

assign HSync = HS;
assign HBlank = HBLK;
assign VSync = VS;
assign VBlank = VBLK;

kna70h015 #(.SS_IDX(SSIDX_CRTC)) kna70h015(
    .CLK_32M(CLK_32M),

    .CE_PIX(ce_pix),
    .iset(iset),
    .iset_data(iset_data),
    .NL(NL),
    .S24H(0),

    .CLD(),
    .CPBLK(),

    .VE(VE),
    .V(V),
    .HE(HE),
    .H(H),

    .HBLK(HBLK),
    .VBLK(VBLK),
    .HINT(HINT),

    .HS(HS),
    .VS(VS),

    .video_50hz(video_timing == VIDEO_50HZ),

    .ssbus(ssb[SSIDX_CRTC])
);

wire [15:0] b_d_dout;
wire b_d_dout_valid;

wire [4:0] char_r, char_g, char_b;
wire P1L;

board_b_d board_b_d(
    .CLK_32M(CLK_32M),
    .CLK_96M(CLK_96M),

    .CE_PIX(ce_pix),

    .DOUT(b_d_dout),
    .DOUT_VALID(b_d_dout_valid),
    .bg_ready(bg_ready),

    .DIN(cpu_dout),
    .A(cpu_mem_addr),

    .IO_DIN(cpu_dout),
    .IO_A(cpu_mem_addr[7:0]),
    .IO_BE(cpu_be),

    .MRD(MRD),
    .MWR(MWR),
    .WRA_WAIT(tile_wr_wait_a),
    .WRB_WAIT(tile_wr_wait_b),
    .IORD(IORD),
    .IOWR(IOWR),

    .a_memrq(bg_a_memrq),
    .b_memrq(bg_b_memrq),
    .palette_memrq(bg_palette_memrq),
    
    .NL(NL),

    .VE(VE),
    .HE({HE[9], HE[7:0]}),


    .RED(char_r),
    .GREEN(char_g),
    .BLUE(char_b),
    .P1L(P1L),

    .sdr_data(sdr_bg_dout),
    .sdr_addr(sdr_bg_addr),
    .sdr_req(sdr_bg_req),
    .sdr_rdy(sdr_bg_rdy),

    .paused(paused),

    .en_layer_a(en_layer_a),
    .en_layer_b(en_layer_b),
    .en_palette(en_layer_palette),

    .m84(m84),

    .ssbus_a_ram0(ssb[SSIDX_LAYER_A_RAM0 + 0]),
    .ssbus_a_ram1(ssb[SSIDX_LAYER_A_RAM0 + 1]),
    .ssbus_a_ram2(ssb[SSIDX_LAYER_A_RAM0 + 2]),
    .ssbus_a_ram3(ssb[SSIDX_LAYER_A_RAM0 + 3]),
    .ssbus_a_regs(ssb[SSIDX_LAYER_A_REGS]),
    .ssbus_b_ram0(ssb[SSIDX_LAYER_B_RAM0 + 0]),
    .ssbus_b_ram1(ssb[SSIDX_LAYER_B_RAM0 + 1]),
    .ssbus_b_ram2(ssb[SSIDX_LAYER_B_RAM0 + 2]),
    .ssbus_b_ram3(ssb[SSIDX_LAYER_B_RAM0 + 3]),
    .ssbus_b_regs(ssb[SSIDX_LAYER_B_REGS]),
    .ssbus_palette(ssb[SSIDX_PAL_BG]),
    .ss_restore(ss_restore_hold)
);


wire [15:0] sound_dout;
wire sound_dout_valid;

wire [7:0] snd_io_addr;
wire [7:0] snd_io_data;
wire snd_io_req;

wire [15:0] ym_audio = ym_audio_raw; // { ym_audio_raw[15], ym_audio_raw[15], ym_audio_raw[15:2] };
wire [15:0] ym_audio_raw;

sound sound(
    .reset(~reset_n),
    .CLK_32M(CLK_32M),
    .DIN(cpu_dout),
    .DOUT(sound_dout),
    .DOUT_VALID(sound_dout_valid),

    .A(cpu_mem_addr),
    .BE(cpu_be),

    .IO_DIN(cpu_dout[7:0]),

    .SDBEN(sound_memrq & BRQ),
    .SND(snd_latch1_wr),
    .BRQ(BRQ),
    .MRD(MRD),
    .MWR(MWR),
    .SND2(snd_latch2_wr),

    .sample_inc(z80_sample_inc),
    .sample_addr(z80_sample_addr),
    .sample_addr_wr(z80_sample_addr_wr),
    .sample_out(z80_sample_out),
    .sample_in(sample_rom_data),

    .ym_audio_l(),
    .ym_audio_r(ym_audio_raw),

    .snd_io_addr(snd_io_addr),
    .snd_io_data(snd_io_data),
    .snd_io_req(snd_io_req),

    .pause(paused),

    .m84(m84),

    .video_timing(video_timing),

    .clk_bram(clk_bram),
    .bram_wr(bram_wr),
    .bram_data(bram_data),
    .bram_addr(bram_addr),
    .bram_cs(bram_cs[4]),

    .ssbus_ram(ssb[SSIDX_SOUND_RAM]),
    .ssbus_regs(ssb[SSIDX_SOUND_REGS]),
    .ssbus_z80(ssb[SSIDX_Z80]),
    .ssbus_jt51(ssb[SSIDX_JT51]),
    .ss_restore_active(ss_restore_active)
);

// Temp A-C board palette
wire [15:0] obj_pal_dout;
wire obj_pal_dout_valid;


wire [4:0] obj_pal_r, obj_pal_g, obj_pal_b;
kna91h014 #(.SS_IDX(SSIDX_PAL_OBJ)) obj_pal(
    .CLK_32M(CLK_32M),

    .G(sprite_palette_memrq),
    .SELECT(0),
    .CA(obj_pix),
    .CB(obj_pix),

    .E1_N(), // TODO
    .E2_N(), // TODO
    
    .MWR(MWR),
    .MRD(MRD),

    .DIN(cpu_dout),
    .DOUT(obj_pal_dout),
    .DOUT_VALID(obj_pal_dout_valid),
    .A(cpu_mem_addr),

    .RED(obj_pal_r),
    .GRN(obj_pal_g),
    .BLU(obj_pal_b),

    .ssbus(ssb[SSIDX_PAL_OBJ])
);

wire [4:0] obj_r = en_sprite_palette ? obj_pal_r : { obj_pix[3:0], 1'b0 };
wire [4:0] obj_g = en_sprite_palette ? obj_pal_g : { obj_pix[3:0], 1'b0 };
wire [4:0] obj_b = en_sprite_palette ? obj_pal_b : { obj_pix[3:0], 1'b0 };

wire P0L = (|obj_pix[3:0]) && en_sprites;

assign R = ~CBLK ? ( (P0L & P1L) ? {obj_r[4:0], obj_r[4:2]} : {char_r[4:0], char_r[4:2]} ) : 8'h00;
assign G = ~CBLK ? ( (P0L & P1L) ? {obj_g[4:0], obj_g[4:2]} : {char_g[4:0], char_g[4:2]} ) : 8'h00;
assign B = ~CBLK ? ( (P0L & P1L) ? {obj_b[4:0], obj_b[4:2]} : {char_b[4:0], char_b[4:2]} ) : 8'h00;

wire [15:0] sprite_dout;
wire sprite_dout_valid;

wire [7:0] obj_pix;

sprite sprite(
    .CLK_32M(CLK_32M),
    .CLK_96M(CLK_96M),
    .CE_PIX(ce_pix),

    .DIN(cpu_dout),
    .DOUT(sprite_dout),
    .DOUT_VALID(sprite_dout_valid),

    .A(cpu_mem_addr),

    .BUFDBEN(sprite_memrq),
    .MRD(MRD),
    .MWR(MWR),

    .VE(VE),
    .NL(NL),
    .HBLK(HBLK),
    .pix_test(obj_pix),

    .TNSL(TNSL),
    .DMA_ON(sprite_dma & ~sprite_freeze),

    .sdr_data(sdr_sprite_dout),
    .sdr_addr(sdr_sprite_addr),
    .sdr_req(sdr_sprite_req),
    .sdr_rdy(sdr_sprite_rdy),

    .ssbus_ram_l(ssb[SSIDX_SPRITE_RAM_L]),
    .ssbus_ram_h(ssb[SSIDX_SPRITE_RAM_H]),
    .ssbus_objram(ssb[SSIDX_SPRITE_OBJRAM]),
    .ssbus_regs(ssb[SSIDX_SPRITE_REGS])
);


// M84: the Z80 drives the sample ROM and the DAC directly.
wire [1:0] z80_sample_addr_wr;
wire [15:0] z80_sample_addr;
wire [7:0] sample_rom_data;
wire [7:0] z80_sample_out;
wire z80_sample_inc;

sample_rom #(.SS_IDX(SSIDX_SAMPLE)) sample_rom(
    .clk(CLK_32M),
    .sample_addr_in(z80_sample_addr),
    .sample_addr_wr(z80_sample_addr_wr),

    .sample_data(sample_rom_data),
    .sample_inc(z80_sample_inc),
    
    .clk_bram(clk_bram),
    .bram_wr(bram_wr),
    .bram_data(bram_data),
    .bram_addr(bram_addr),
    .bram_cs(bram_cs[1]),

    .ssbus(ssb[SSIDX_SAMPLE])
);

// Sample DAC.  The Z80's sample port is an unsigned code centred on 8'h80,
// so `- 8'h80` makes it signed.  Hold the DAC at the silence code unless a
// sample region was actually downloaded.  (`samples_present` is a load-time
// constant written in the clk_bram domain; it settles long before the core
// leaves reset, and relies on power-on initialisation - MiSTer reloads the
// bitstream when a different MRA is selected.)
reg samples_present = 0;
always @(posedge clk_bram) if (bram_wr & bram_cs[1]) samples_present <= 1;

wire [7:0] sample_dac = samples_present ? z80_sample_out : 8'h80;
wire [7:0] signed_sample = sample_dac - 8'h80;
reg [2:0] ce_filter_counter = 0;
wire ce_filter = &ce_filter_counter;
reg [15:0] filtered_sample;
reg [15:0] filtered_ym_audio;

// 3.5Khz 2nd order low pass filter with additional 10dB attenuation
IIR_filter #( .use_params(1), .stereo(0), .coeff_x(0.00004185087102461337 * 0.31622776601), .coeff_x0(2), .coeff_x1(1), .coeff_x2(0), .coeff_y0(-1.99222499379830120247), .coeff_y1(0.99225510233860669818), .coeff_y2(0)) samples_lpf (
	.clk(CLK_32M),
	.reset(~reset_n),

	.ce(ce_filter),
	.sample_ce(1),

	.cx(),
	.cx0(),
	.cx1(),
	.cx2(),
	.cy0(),
	.cy1(),
	.cy2(),

	.input_l({signed_sample[7:0], 8'd0}),
    .input_r(),
	.output_l(filtered_sample),
    .output_r()
);


// 9khz 1st order, 10khz 2nd order
IIR_filter #( .use_params(1), .stereo(0), .coeff_x(0.00000476166826258131), .coeff_x0(3), .coeff_x1(3), .coeff_x2(1), .coeff_y0(-2.96374831301152275032), .coeff_y1(2.92805248787211569450), .coeff_y2(-0.96430074919997255112)) music_lpf (
	.clk(CLK_32M),
	.reset(~reset_n),

	.ce(ce_filter),
	.sample_ce(1),

	.cx(),
	.cx0(),
	.cx1(),
	.cx2(),
	.cy0(),
	.cy1(),
	.cy2(),

	.input_l(ym_audio),
    .input_r(),
	.output_l(filtered_ym_audio),
    .output_r()
);

reg [16:0] audio_out;

assign AUDIO_L = audio_out[16:1];
assign AUDIO_R = audio_out[16:1];

always @(posedge CLK_32M) begin
    ce_filter_counter <= ce_filter_counter + 3'd1;
  
    if (en_audio_filters)
        audio_out <= {filtered_ym_audio[15], filtered_ym_audio[15:0]} + {filtered_sample[15], filtered_sample[15:0]};
    else
        audio_out <= {ym_audio[15], ym_audio[15:0]} + {{signed_sample[7], signed_sample[7:0], 8'd0}};
end

endmodule
