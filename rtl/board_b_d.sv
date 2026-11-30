//============================================================================
//  Irem M72 for MiSTer FPGA - B-D board, two background layers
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


module board_b_d (
    input CLK_32M,
    input CLK_96M,
    input CE_PIX,

    output [15:0] DOUT,
    output DOUT_VALID,
    output bg_ready,   // low while a pending CPU tile write awaits its layer's SH window

    input [15:0] DIN,
    input [19:0] A,

    input [7:0] IO_A,
    input [15:0] IO_DIN,
    input [1:0] IO_BE,

    input MRD,
    input MWR,
    input WRA_WAIT,    // a write cycle to layer A/B from its address phase (READY timing)
    input WRB_WAIT,
    input IORD,
    input IOWR,
    input a_memrq,
    input b_memrq,
    input palette_memrq,
    input NL,

    input [8:0] VE,
    input [8:0] HE,

    output [4:0] RED,
    output [4:0] GREEN,
    output [4:0] BLUE,
    output P1L,

    input [63:0] sdr_data,
    output [24:0] sdr_addr,
    output sdr_req,
    input sdr_rdy,

    input paused,

    input en_layer_a,
    input en_layer_b,
    input en_palette,

    input m84,

    // savestates
    ssbus_if.slave ssbus_a_ram0,
    ssbus_if.slave ssbus_a_ram1,
    ssbus_if.slave ssbus_a_ram2,
    ssbus_if.slave ssbus_a_ram3,
    ssbus_if.slave ssbus_a_regs,
    ssbus_if.slave ssbus_b_ram0,
    ssbus_if.slave ssbus_b_ram1,
    ssbus_if.slave ssbus_b_ram2,
    ssbus_if.slave ssbus_b_ram3,
    ssbus_if.slave ssbus_b_regs,
    ssbus_if.slave ssbus_palette,
    input ss_restore
);

import m72_pkg::*;

// M72-B-D 1/8
// Didn't implement WAIT signal
wire WRA = MWR & a_memrq;
wire WRB = MWR & b_memrq;
wire RDA = MRD & a_memrq;
wire RDB = MRD & b_memrq;

// Per-layer CPU-write ready (the addressed layer holds it low until its SH
// window); only the layer with WR high can be busy, so AND is correct.
wire a_wr_ready, b_wr_ready;
assign bg_ready = a_wr_ready & b_wr_ready;

wire VSCKA = IOWR & (IO_A[7:6] == 2'b10) & (IO_A[3:1] == 3'b000);
wire HSCKA = IOWR & (IO_A[7:6] == 2'b10) & (IO_A[3:1] == 3'b001);
wire VSCKB = IOWR & (IO_A[7:6] == 2'b10) & (IO_A[3:1] == 3'b010);
wire HSCKB = IOWR & (IO_A[7:6] == 2'b10) & (IO_A[3:1] == 3'b011);

wire [3:0] BITA;
wire [3:0] BITB;
wire [3:0] COLA;
wire [3:0] COLB;
wire CP15A, CP15B, CP8A, CP8B;

wire [15:0] DOUT_A, DOUT_B;

assign DOUT = pal_dout_valid ? pal_dout : RDA ? DOUT_A : DOUT_B;
assign DOUT_VALID = RDA | RDB | pal_dout_valid;

wire [20:0] addr_a, addr_b;
wire [31:0] data_a, data_b;
wire req_a, req_b;
wire rdy_a, rdy_b;

board_b_d_sdram board_b_d_sdram(
    .clk_ram(CLK_96M),
    .clk(CLK_32M),

    .m84(m84),

    .addr_a(addr_a),
    .data_a(data_a),
    .req_a(req_a),
    .rdy_a(rdy_a),

    .addr_b(addr_b),
    .data_b(data_b),
    .req_b(req_b),
    .rdy_b(rdy_b),

    .sdr_addr(sdr_addr),
    .sdr_data(sdr_data),
    .sdr_req(sdr_req),
    .sdr_rdy(sdr_rdy)
);

board_b_d_layer #(.SS_IDX_RAM0(SSIDX_LAYER_A_RAM0)) layer_a(
    .CLK_32M(CLK_32M),
    .CE_PIX(CE_PIX),

    .DOUT(DOUT_A),
    .DIN(DIN),
    .A(A),
    .RD(RDA),
    .WR(WRA),
    .WR_WAIT(WRA_WAIT),
    .wr_ready(a_wr_ready),

    .IO_DIN(IO_DIN),
    .IO_BE(IO_BE),

    .VSCK(VSCKA),
    .HSCK(HSCKA),
    .NL(NL),

    .VE(VE),
    .HE(HE),

    .BIT(BITA),
    .COL(COLA),
    .CP15(CP15A),
    .CP8(CP8A),

    .sdr_addr(addr_a),
    .sdr_data(data_a),
    .sdr_req(req_a),
    .sdr_rdy(rdy_a),

    .enabled(en_layer_a),
    .paused(paused),

    .m84(m84),

    .ssbus_ram0(ssbus_a_ram0),
    .ssbus_ram1(ssbus_a_ram1),
    .ssbus_ram2(ssbus_a_ram2),
    .ssbus_ram3(ssbus_a_ram3),
    .ssbus_regs(ssbus_a_regs),
    .ss_restore(ss_restore)
);


board_b_d_layer #(.SS_IDX_RAM0(SSIDX_LAYER_B_RAM0)) layer_b(
    .CLK_32M(CLK_32M),
    .CE_PIX(CE_PIX),

    .DOUT(DOUT_B),
    .DIN(DIN),
    .A(A),
    .RD(RDB),
    .WR(WRB),
    .WR_WAIT(WRB_WAIT),
    .wr_ready(b_wr_ready),

    .IO_DIN(IO_DIN),
    .IO_BE(IO_BE),

    .VSCK(VSCKB),
    .HSCK(HSCKB),
    .NL(NL),

    .VE(VE),
    .HE(HE),

    .BIT(BITB),
    .COL(COLB),
    .CP15(CP15B),
    .CP8(CP8B),

    .sdr_addr(addr_b),
    .sdr_data(data_b),
    .sdr_req(req_b),
    .sdr_rdy(rdy_b),

    .enabled(en_layer_b),
    .paused(paused),

    .m84(m84),

    .ssbus_ram0(ssbus_b_ram0),
    .ssbus_ram1(ssbus_b_ram1),
    .ssbus_ram2(ssbus_b_ram2),
    .ssbus_ram3(ssbus_b_ram3),
    .ssbus_regs(ssbus_b_regs),
    .ss_restore(ss_restore)
);


wire [4:0] r_out, g_out, b_out;
wire [15:0] pal_dout;
wire pal_dout_valid;

wire a_opaque = (BITA != 4'b0000);
wire b_opaque = (BITB != 4'b0000);

wire S = a_opaque;

assign P1L = ~(CP15A & a_opaque) & ~(CP15B & b_opaque) & ~(CP8A & BITA[3]) & ~(CP8B & BITB[3]);

kna91h014 #(.SS_IDX(SSIDX_PAL_BG)) kna91h014(
    .CLK_32M(CLK_32M),

    .G(palette_memrq),
    .SELECT(S),
    .CA({COLA, BITA}),
    .CB({COLB, BITB}),

    .E1_N(), // TODO
    .E2_N(), // TODO
    
    .MWR(MWR),
    .MRD(MRD),

    .DIN(DIN),
    .DOUT(pal_dout),
    .DOUT_VALID(pal_dout_valid),
    .A(A),

    .RED(r_out),
    .GRN(g_out),
    .BLU(b_out),

    .ssbus(ssbus_palette)
);

assign RED = en_palette ? r_out : b_opaque ? { BITB, BITB[3] } : { BITA, BITA[3] };
assign GREEN = en_palette ? g_out : b_opaque ? { BITB, BITB[3] } : { BITA, BITA[3] };
assign BLUE = en_palette ? b_out : b_opaque ? { BITB, BITB[3] } : { BITA, BITA[3] };

endmodule


