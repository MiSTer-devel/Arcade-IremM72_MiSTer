`timescale 1ns/1ps

// V35S core v2, save state (build/overseer/ss-design/DESIGN-SS.md; the core README "Work order 54"
// and "Work order 55"). The freeze, the state's shift path and the state port.
//
// A save-state request (ss_req, the host's level) is the interrupt controller's top-priority take
// (v35_intc `pk`); the sequencer runs the park routine (urom/zz_ss.uasm) and its park word
// (v35_useq x_park). `frz` loads at the ce_a that ends the park word: from there v35_top's clock
// block gives no ce_a, ce_b, ce_e or ce_mid and stops the X1 count, so every clocked register of
// the core (the peripherals included) stands at one instant, between a ce_a and the next ce_b,
// with the word behind the park word standing.
//
// (work order 55) The saved registers outside the two arrays (the register RAM, the SFR byte
// store) form one shift path (`ss_sh`): each such register takes its neighbour's value on a
// fabric clock with ss_sh high (a load leg behind its own enable: no ce_a, ce_b or raw-clock term
// runs while frozen), one bit a clock, through v35_eu, v35_bus, v35_intc, v35_sfr (its own
// registers, the timer, the time base, the two serial channels, DMA) and v35_top's clock block,
// in that order, out of v35_top back here. The path is no combinational chain: a register to the
// next through one 2:1 select. Its order is the map's (v35_ss_map.tsv, words 001h-SS_NW).
//   park    at the freeze the path is rotated once whole (SS_LEN clocks, the tail fed back into
//           the head): every bit passes this module, which packs them 16 a word into a shadow RAM
//           (`mem`, words 1..SS_NW); the path stands as it was. Then ss_parked rises
//   parked  the state port reads and writes: the shadow RAM (the path's words), the register RAM
//           (080h-0FFh, through its port C: v35_regram) and the SFR byte store's live bytes
//           (100h-115h: v35_sfr), at random, a word a clock; ss_valid four fabric clocks behind
//           ss_rd. Index 000h is the format word (read-only); every other index reads 0 and
//           ignores writes; writes outside the parked state are ignored
//   resume  ss_req low: the path is shifted once whole again with the shadow RAM's words fed in
//           (the words as read, or as the host rewrote them), then `frz` drops: the first
//           enable is the ce_b that was due
// A save is the park and the reads; a restore the park (any history: a fresh core after reset
// parks at its first instruction's dispatch), the writes and the resume. No core logic reads
// the shadow RAM or the port's pipe; with ss_req low none of it moves.
//
// Registered state: frz, rq_q, the sequencer (st, n, sh, ra, the packer pk / the feeder fd), the
// shadow RAM, the port's pipe (a, d, w, rv, sel, o_q, m_q, ss_dout).
module v35_ss #(
    parameter int SS_LEN = 555              // the shift path's length (the map's words 001h ..)
) (
    input  wire        clk,
    input  wire        reset_n,             // the core's reset (v35_top core_reset_n)
    input  wire        ce_a,
    input  wire        ss_req,              // the host's request (hold to ss_parked; low resumes)
    input  wire        x_park,              // the park word executes (v35_useq; tick A)
    output reg         frz,                 // the freeze (v35_top's enables, v35_intc's request hold, regram)
    output wire        ss_parked,
    // the state port
    input  wire [9:0]  ss_addr,
    input  wire [15:0] ss_din,
    input  wire        ss_we,
    input  wire        ss_rd,
    output reg  [15:0] ss_dout,
    output wire        ss_valid,
    // the shift path: the enable; each segment's input (the head is v35_eu's) and output
    output reg         ss_sh,               // (v35_top's segment; the modules register ss_shn, the same clock)
    output wire        ss_shn,              // ss_sh's next value (each module's local enable register)
    output wire        ci_eu, ci_bus, ci_intc, ci_sfr, ci_top,
    input  wire        co_eu, co_bus, co_intc, co_sfr, co_top,
    // the arrays: the port's index, datum and write strobes (registered here), their words
    output reg  [9:0]  ss_a,
    output reg  [15:0] ss_d,
    output reg         ss_rw,               // a register RAM word (080h-0FFh) written now
    output reg         ss_sw,               // an SFR byte store word (100h-11Fh: v35_sfr decodes the low five bits) written now
    input  wire [15:0] oc_rd,               // the register RAM's port C (read at ss_a while frozen)
    input  wire [15:0] q_st                 // v35_sfr's byte store word (registered there)
);
    localparam logic [15:0] FORMAT = 16'h5302;          // magic 53h, version 02h
    localparam int SS_NW = (SS_LEN + 15) / 16;          // the path's words (001h ..)
    localparam logic [2:0] S_RUN = 3'd0, S_DUMP = 3'd1, S_PARK = 3'd2, S_LD0 = 3'd3,
                           S_LD1 = 3'd4, S_LOAD = 3'd5;
    reg        rq_q = 1'b0;             // ss_req as last sampled (the fabric clock)
    reg  [2:0] st = S_RUN;
    reg  [9:0] n = 10'd0;               // the bit in the path (the clock of the rotation)
    reg  [5:0] ra = 6'd0;               // the shadow RAM's read address while loading
    reg [15:0] pk = 16'd0;              // the packer (park) / the feeder (resume)
    (* syn_ramstyle = "block_ram" *) reg [15:0] mem [0:63];   // the shadow RAM: the path's words 1 .. SS_NW
    reg [15:0] mem_q = 16'd0;
    initial frz = 1'b0;
    initial ss_sh = 1'b0;
    // the path's head: the tail fed back while parking, the shadow RAM's bits while resuming (a
    // word's bit 15 first: word 001h bit 15 is the path's tail, v35_top's pck[1], and so on down
    // the path, 16 bits a word, the last word's low bits 0)
    wire       head = st == S_DUMP ? co_top : pk[15];
    assign ci_eu = head;
    assign ci_bus = co_eu;
    assign ci_intc = co_bus;
    assign ci_sfr = co_intc;
    assign ci_top = co_sfr;
    assign ss_parked = st == S_PARK;

    // ---- the port's pipe: stage 1 (here), the arrays' stage 2 (port C, v35_sfr's select), the
    // words at stage 3, ss_dout at stage 4
    reg  [3:0]  rv = 4'd0;              // ss_rd's pipe (stage 1 .. 4)
    reg         w = 1'b0;               // a write at stage 1 (parked, not the format word)
    reg         sm = 1'b0, sf = 1'b0, sr = 1'b0;    // stage 2: the shadow RAM / format / RAM selected
    reg  [15:0] o_q = 16'd0, m_q = 16'd0;           // stage 3
    initial begin
        ss_a = 10'd0;
        ss_d = 16'd0;
        ss_rw = 1'b0;
        ss_sw = 1'b0;
        ss_dout = 16'd0;
    end
    wire       a_mem = ss_a[9:6] == 4'd0 && ss_a[5:0] != 6'd0 && ss_a[5:0] <= 6'(SS_NW);
    wire [5:0] r_a = st == S_PARK ? ss_a[5:0] : ra;
    always @(posedge clk) begin
        rq_q <= ss_req;
        ss_a <= ss_addr;
        ss_d <= ss_din;
        w <= ss_we && st == S_PARK;
        ss_rw <= ss_we && st == S_PARK && ss_addr[9:7] == 3'd1;
        ss_sw <= ss_we && st == S_PARK && ss_addr[9:5] == 5'd8;
        rv <= {rv[2:0], ss_rd && st == S_PARK};
        sm <= a_mem;
        sf <= ss_a == 10'd0;
        sr <= ss_a[9:7] == 3'd1;
        o_q <= sf ? FORMAT : sm ? mem_q : 16'd0;
        m_q <= sr ? oc_rd : 16'd0;
        ss_dout <= o_q | m_q | q_st;
    end
    // the shadow RAM (a block RAM): one write port, the packer's words while parking, the host's
    // while parked; one registered read port, the host's while parked, the feeder's resuming
    wire        m_we = (st == S_DUMP && n[3:0] == 4'd15) || (w && a_mem);
    wire [5:0]  m_wa = st == S_DUMP ? 6'(n[9:4]) + 6'd1 : ss_a[5:0];
    wire [15:0] m_wd = st == S_DUMP ? {pk[14:0], ss_sh && co_top} : ss_d;
    always @(posedge clk) begin
        if (m_we)
            mem[m_wa] <= m_wd;
        mem_q <= mem[r_a];
    end
    assign ss_valid = rv[3];

    // ---- the sequencer: park (rotate and pack), parked, resume (feed and shift), run
    // (ss_shn: ss_sh's next value, the assignments below as one expression)
    assign ss_shn = reset_n && (st == S_RUN ? ce_a && x_park
                              : (st == S_DUMP || st == S_LOAD) ? 32'(n) + 1 < SS_LEN
                              : st == S_LD1 ? 1'b1 : ss_sh);
    always @(posedge clk) begin
        if (!reset_n) begin
            frz <= 1'b0;
            st <= S_RUN;
            ss_sh <= 1'b0;
            n <= 10'd0;
        end else begin
            case (st)
                S_RUN: if (ce_a && x_park) begin
                    frz <= 1'b1;            // the park word's ce_a
                    st <= S_DUMP;
                    n <= 10'd0;
                    ss_sh <= 1'b1;
                end
                S_DUMP: begin               // a clock of the rotation: the path's tail is bit n
                    pk <= {pk[14:0], ss_sh && co_top};
                    n <= n + 10'd1;
                    ss_sh <= 32'(n) + 1 < SS_LEN;
                    if (32'(n) == SS_NW * 16 - 1)
                        st <= S_PARK;
                end
                S_PARK: if (!rq_q) begin
                    st <= S_LD0;
                    ra <= 6'd1;
                end
                S_LD0: st <= S_LD1;         // word 1's read
                S_LD1: begin
                    pk <= mem_q;
                    ra <= 6'd2;
                    n <= 10'd0;
                    ss_sh <= 1'b1;
                    st <= S_LOAD;
                end
                S_LOAD: begin               // a clock of the feed: bit n enters the path's head
                    pk <= n[3:0] == 4'd15 ? mem_q : {pk[14:0], 1'b0};
                    if (n[3:0] == 4'd15)
                        ra <= ra + 6'd1;
                    n <= n + 10'd1;
                    ss_sh <= 32'(n) + 1 < SS_LEN;
                    if (32'(n) + 1 == SS_LEN) begin
                        st <= S_RUN;
                        frz <= 1'b0;        // the resume: the first enable is the ce_b that was due
                    end
                end
                default: st <= S_RUN;
            endcase
        end
    end
endmodule
