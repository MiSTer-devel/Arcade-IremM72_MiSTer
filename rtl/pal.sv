//============================================================================
//  Irem M72 for MiSTer FPGA - PAL address decoders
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

// http://wiki.pldarchive.co.uk/index.php?title=M72-R-3A

import m72_pkg::*;

module address_translator
(
    input logic [19:0] A,
    input logic [15:0] data,
    input logic [1:0] bytesel,

    input logic rd,
    input logic wr,
    
    input board_cfg_t board_cfg,

    input logic DBEN,
    input logic M_IO,
    output logic ls245_en, // TODO this signal might be better named
    output [24:0] sdr_addr,
    output writable,

    output bg_a_memrq, // CHARA
    output bg_b_memrq, // CHARA
    output bg_palette_memrq, // CHARA_P

    output sprite_memrq, //
    output sprite_palette_memrq, // OBJ_P
    output sound_memrq,
    output logic work_ram_memrq, // CPU work RAM (block RAM, not SDRAM)

    output sprite_dma,
    output [1:0] iset,
    output [15:0] iset_data,

    output snd_latch1_wr,
    output snd_latch2_wr
);

    assign snd_latch1_wr = ~M_IO & wr & ( A[7:1] == 7'h00 ) & bytesel[0];
    assign snd_latch2_wr = 1'b0; // M84: one sound latch
    
    // The M84 board with the V35 (Ken-Go / Lightning Swords, Cosmic Cop / Gallop), MAME's kengo_map:
    //   00000-7FFFF  CPU ROM (and FFFF0-FFFFF, the reset vector, from the same chips)
    //   80000-83FFF  layer A tile RAM        84000-87FFF  layer B tile RAM
    //   A0000-A0BFF  sprite palette          A8000-A8BFF  layer palette
    //   B0000        raster interrupt line   BC000        sprite DMA start
    //   C0000-C03FF  sprite RAM              E0000-E3FFF  work RAM
    // The CPU ROM region is 512K: the MRA loads a 256K set twice, so FFFF0 reads the set's last
    // bytes as the board's mirror does. board_cfg.memory_map is not decoded (one map).
    // Work RAM lives in block RAM (savestate-friendly, no SDRAM stall);
    // SDRAM (ls245_en) only serves CPU ROM fetches.
    always_comb begin
        work_ram_memrq = 0;
        writable = 0;
        ls245_en = 0;
        sdr_addr = 25'd0;

        casex (A[19:16])
        4'b1110: work_ram_memrq = M_IO;
        4'b0xxx, 4'b1111: begin
            ls245_en = DBEN & M_IO;
            sdr_addr = REGION_CPU_ROM.base_addr[24:0] | A[18:0];
        end
        default: begin end
        endcase
    end

    always_comb begin
        bg_a_memrq = 0;
        bg_b_memrq = 0;
        bg_palette_memrq = 0;
        sprite_memrq = 0;
        sprite_palette_memrq = 0;
        sound_memrq = 0;

        casex (A[19:12])
        8'b1000_00xx: bg_a_memrq = 1;           // 0x80000 - 0x83fff
        8'b1000_01xx: bg_b_memrq = 1;           // 0x84000 - 0x87fff
        8'b1010_0000: sprite_palette_memrq = 1; // 0xa0xxx
        8'b1010_1000: bg_palette_memrq = 1;     // 0xa8xxx
        8'b1100_0000: sprite_memrq = 1;         // 0xc0xxx
        default: begin end
        endcase
    end

    always_comb begin
        sprite_dma = 0;
        iset_data = 16'd0;
        iset = 2'b00;

        // Memory-mapped iset at 0xb0000. The bus is word-aligned: iset carries the byte enables
        // and iset_data the 16-bit word (kna70h015 loads [7:0] and bit8).
        if (M_IO & wr) begin
            sprite_dma = (A == 20'hbc000) & bytesel[0];
            if (A == 20'hb0000) begin
                iset = bytesel;
                iset_data = data;
            end
        end
    end
endmodule
