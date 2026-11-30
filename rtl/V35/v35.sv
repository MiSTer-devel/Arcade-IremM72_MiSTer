// M90 adapter for the nuV35 core (v35_top.sv and the files beside it, from
// https://github.com/wickerwaka/nuV35, rtl/).
//
// v35_top is a pin-level model of the uPD70337 (V35 with Software Guard). This module keeps the
// port list of the core it replaced, so m90.sv uses it unchanged, and turns the V35's pins into
// that interface:
//
// - Address. The V35 multiplexes A1-A17 onto nine pins, DRAM style: A9-A17 (with A18 on the
//   A18//UBE pin) while /MREQ falls, then A1-A9 (and /UBE) from the B2 edge on, under /MSTB or
//   /IOSTB. The row is latched on /MREQ's falling edge, before the pins change to the column.
//   `addr` is only valid while a strobe is low, so n_mreq is also only asserted then. n_bcyc is
//   low for the whole cycle; addr[19:9] are valid while it is.
// - Clock. `ce` is X1's rising edge (16 MHz on M90), the core's `ce`. The core's clock is X1
//   divided by 2, 4 or 8 per PRC (by 8 from reset until the program writes PRC). Holding `ce` low
//   freezes the core.
// - Inputs. N/S low (`secure`) starts the core in secure mode (PSW.MD 0), translating opcodes
//   through the table written over secure_wr while reset is held. P1's pins also read NMI,
//   INTP0-2, INT and READY, as on the part. The NMI pin is driven high while `nmi` is low.
// - Save state. The core's state port is passed through (ss_*): hold ss_req high until
//   ss_parked, read or write the words (000h-117h, ss_valid four clocks behind ss_rd), drop
//   ss_req. See CORE_NOTES.md, work orders 54 and 55.
// - READY is pin P17. The core only waits for it once the program sets PMC1 bit 7 and the
//   cycle's WTC field to 3, as on the real part; the M90 games do this for the GA25's block.
module V35(
    input               clk,
    input               ce,
    input               n_reset,

    // A0-19
    output      [19:0]  addr,

    // Memory access signals
    output              r_w,
    output              n_ube,
    output              n_iostb,
    output              n_mreq,
    output              n_mstb,
    output              n_bcyc,

    // Bus Control
    input               ready,
    input               n_poll,

    // D0-15
    output      [15:0]  dout,
    input       [15:0]  din,

    // Interrupts
    input               intreq, // INT
    output              n_intak,

    input               n_intp0,
    input               n_intp1,
    input               n_intp2,

    input               nmi,

    // Non-hardware
    input               turbo,  // unused: m90.sv runs `ce` faster instead

    input secure,

    input secure_wr,
    input [7:0] secure_addr,
    input [7:0] secure_byte,

    // Save state port
    input               ss_req,
    output              ss_parked,
    input       [9:0]   ss_addr,
    input       [15:0]  ss_din,
    input               ss_we,
    input               ss_rd,
    output      [15:0]  ss_dout,
    output              ss_valid
);

wire        pin_a0, pin_a19, pin_a18_ube;
wire [8:0]  pin_mux;
wire        pin_mreq_n, pin_mstb_n, pin_iostb_n, pin_rw, pin_refrq_n, pin_intak_n;

// P1 as port inputs: NMI, INTP0-2 and INT on P10-P14, READY on P17
wire [7:0] p1_levels = { ready, 2'b00, intreq, n_intp2, n_intp1, n_intp0, ~nmi };

// $readmemh paths: Quartus resolves them from the project directory, the simulator runs in sim/
`ifdef VERILATOR
localparam string UROM_DIR = "../rtl/V35/";
`else
localparam string UROM_DIR = "rtl/V35/";
`endif

v35_top #(.UROM_DIR(UROM_DIR)) core(
    .clk(clk),
    .ce(ce),
    .reset_n(n_reset),
    .data_in(din),
    .ns(~secure),
    .nmi(~nmi),
    .intp_n({ n_intp2, n_intp1, n_intp0 }),
    .int_req(intreq),
    .dmarq(2'b00),
    .rxd(2'b11),
    .cts_n(2'b11),
    .ready(ready),
    .hldrq(1'b0),
    .a0(pin_a0),
    .a19(pin_a19),
    .a18_ube(pin_a18_ube),
    .mux_address(pin_mux),
    .data_out(dout),
    .mreq_n(pin_mreq_n),
    .mstb_n(pin_mstb_n),
    .iostb_n(pin_iostb_n),
    .read_write(pin_rw),
    .refrq_n(pin_refrq_n),
    .intak_n(pin_intak_n),
    .p0_in(8'hff),
    .p1_in(p1_levels),
    .p2_in(8'h00),
    .p0_out(), .p0_oe(), .p1_out(), .p1_oe(), .p2_out(), .p2_oe(),
    .tout(), .sck0_n(), .dmaak_n(), .tc_n(), .hldak_n(), .clkout(), .txd(),
    .rsck0(), .rsck0_oe(),
    .tt_we(secure_wr),
    .tt_a(secure_addr),
    .tt_d(secure_byte),
    .ss_req(ss_req),
    .ss_parked(ss_parked),
    .ss_addr(ss_addr),
    .ss_din(ss_din),
    .ss_we(ss_we),
    .ss_rd(ss_rd),
    .ss_dout(ss_dout),
    .ss_valid(ss_valid)
);

reg       mreq_n_q = 1'b1;
reg [8:0] row = 9'd0;
reg       row_a0 = 1'b0, row_a18 = 1'b0, row_a19 = 1'b0;

always_ff @(posedge clk) begin
    mreq_n_q <= pin_mreq_n;
    if (~pin_mreq_n & mreq_n_q) begin
        row <= pin_mux;
        row_a0 <= pin_a0;
        row_a18 <= pin_a18_ube;
        row_a19 <= pin_a19;
    end
end

wire strobe = ~pin_mstb_n | ~pin_iostb_n;

assign addr = { row_a19, row_a18, row, pin_mux[7:0], row_a0 };
assign n_mreq = pin_mreq_n | ~strobe;
// low for the whole bus cycle (the /MREQ pin) from the clock after the row is latched, so addr's
// upper bits are already valid
assign n_bcyc = pin_mreq_n | mreq_n_q;
assign n_mstb = pin_mstb_n;
assign n_iostb = pin_iostb_n;
assign r_w = pin_rw;
assign n_ube = strobe ? pin_a18_ube : 1'b1;
assign n_intak = pin_intak_n;

wire unused = &{1'b0, n_poll, turbo, pin_refrq_n};

endmodule
