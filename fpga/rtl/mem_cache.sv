// A write-back, direct-mapped cache in block RAM, in front of an external memory reached a line at a
// time (rtl/ddr_bridge.sv), shared by NC clients so that they see one memory (no coherence to keep).
//
// Clients: the protocol of the block RAMs this replaces: a request (we, addr, wdata) is held until
// c_ack, a one-clock pulse with the read data on c_rdata.  A hit takes two clocks (the request,
// then the ack), as the block RAM did; a miss writes the victim back if it is dirty, then fills.
// Clients are served round-robin, one access at a time.
//
// Lines: 8 words (64 bytes: one AXI burst of 8 beats).  l_req (with l_we, l_addr, l_wdata) is held
// until l_ack, a pulse with a read's line on l_rdata; the next request may follow at once.
//
// At start (rst_n): the tags are cleared, then, once mem_ok, the whole external memory is written
// with zeros (ZERO_FILL: the simulator's memory starts zeroed, DDR does not), then the ROM image
// (ROM_INIT, ROM_WORDS words: the buffer memory's deadstart image) at ROM_BASE; ready follows.
module mem_cache #(
    parameter int              NC         = 3,
    parameter int              AW         = 23,      // word address bits
    parameter int              LINES_LOG2 = 12,      // the cache: 2**LINES_LOG2 lines of 8 words
    parameter bit              ZERO_FILL  = 1'b1,
    parameter                  ROM_INIT   = "",
    parameter int              ROM_WORDS  = 8192,    // a multiple of 8
    parameter logic [AW-1:0]   ROM_BASE   = '0       // a multiple of 8
) (
    input  logic                   clk,
    input  logic                   rst_n,
    input  logic                   mem_ok,           // the external memory is ready
    output logic                   ready,            // initialised: the clients may start

    input  logic [NC-1:0]          c_req,
    input  logic [NC-1:0]          c_we,
    input  logic [NC-1:0][AW-1:0]  c_addr,
    input  logic [NC-1:0][63:0]    c_wdata,
    output logic [NC-1:0]          c_ack,
    output logic [63:0]            c_rdata,

    output logic                   l_req,
    output logic                   l_we,
    output logic [AW-4:0]          l_addr,
    output logic [511:0]           l_wdata,
    input  logic                   l_ack,
    input  logic [511:0]           l_rdata,

    output logic [31:0]            n_access,         // statistics (wrapping)
    output logic [31:0]            n_miss
);
    localparam int L  = LINES_LOG2;
    localparam int LW = AW - 3;                      // line address bits
    localparam int TW = LW - L;                      // tag bits
    localparam int CW = (NC > 1) ? $clog2(NC) : 1;
    localparam bit HAVE_ROM = ROM_INIT != "";
    localparam int ROM_LINES = ROM_WORDS / 8;
    localparam int RA = (ROM_WORDS > 1) ? $clog2(ROM_WORDS) : 1;
    initial begin
        if (TW < 1) $fatal(1, "mem_cache: the cache is as big as the memory");
        if (ROM_WORDS % 8 != 0 || ROM_BASE[2:0] != 3'd0) $fatal(1, "mem_cache: the ROM is not whole lines");
    end

    // ---------------------------------------------------------------- storage
    // data: 8 lanes (a word each) of 2**L, so a line is read or written at once
    logic [L-1:0]        d_ra, d_wa;
    logic [7:0]          d_we;
    logic [7:0][63:0]    d_wd, d_q;
    for (genvar k = 0; k < 8; k++) begin : g_lane
        (* ram_style = "block" *) logic [63:0] ram [2**L];
        always_ff @(posedge clk) begin
            if (d_we[k]) ram[d_wa] <= d_wd[k];
            d_q[k] <= ram[d_ra];
        end
    end
    // tags: {valid, dirty, tag}
    logic [L-1:0]        t_ra, t_wa;
    logic                t_we;
    logic [TW+1:0]       t_wd, t_q;
    (* ram_style = "block" *) logic [TW+1:0] tram [2**L];
    always_ff @(posedge clk) begin
        if (t_we) tram[t_wa] <= t_wd;
        t_q <= tram[t_ra];
    end
    wire          t_valid = t_q[TW+1];
    wire          t_dirty = t_q[TW];
    wire [TW-1:0] t_tag   = t_q[TW-1:0];

    // the ROM image
    logic [RA-1:0] rom_a;
    logic [63:0]   rom_q;
    if (HAVE_ROM) begin : g_rom
        (* ram_style = "block" *) logic [63:0] rom [ROM_WORDS];
        initial $readmemh(ROM_INIT, rom);
        always_ff @(posedge clk) rom_q <= rom[rom_a];
    end else begin : g_norom
        assign rom_q = '0;
    end

    // ---------------------------------------------------------------- control
    typedef enum logic [3:0] { S_CLR, S_WAIT, S_ZERO, S_ROMRD, S_ROMWR, S_IDLE, S_LOOK, S_WB, S_FILL, S_RETRY } st_t;
    st_t st;
    logic [LW-1:0]  cnt;                             // S_CLR: tag index; S_ZERO: line; S_ROM*: ROM line
    logic [3:0]     k;                               // S_ROMRD: word
    logic [CW-1:0]  rr;                              // round-robin: the first client to look at
    logic [CW-1:0]  r_cli;
    logic           r_we;
    logic [AW-1:0]  r_addr;
    logic [63:0]    r_wdata;
    wire  [L-1:0]   r_idx = r_addr[L+2:3];
    wire  [2:0]     r_off = r_addr[2:0];
    wire  [TW-1:0]  r_tag = r_addr[AW-1:L+3];

    // the client to take: the first requesting from rr on (not one being acked now)
    logic           pick_ok;
    logic [CW-1:0]  pick;
    always_comb begin
        pick_ok = 1'b0; pick = '0;
        for (int j = NC - 1; j >= 0; j--) begin
            automatic int c = (int'(rr) + j) % NC;
            if (c_req[c] && !c_ack[c]) begin pick_ok = 1'b1; pick = CW'(c); end
        end
    end
    wire [L-1:0] pick_idx = c_addr[pick][L+2:3];

    always_comb begin
        d_ra = (st == S_IDLE) ? pick_idx : r_idx;
        t_ra = d_ra;
        d_we = '0; d_wa = r_idx; d_wd = '0;
        t_we = 1'b0; t_wa = r_idx; t_wd = '0;
        case (st)
            S_CLR:  begin t_we = 1'b1; t_wa = cnt[L-1:0]; end
            S_LOOK: if (t_valid && t_tag == r_tag && r_we) begin
                        d_we[r_off] = 1'b1; d_wd[r_off] = r_wdata;
                        t_we = 1'b1; t_wd = {1'b1, 1'b1, r_tag};
                    end
            S_FILL: if (l_ack) begin
                        d_we = '1; d_wd = l_rdata;
                        t_we = 1'b1; t_wd = {1'b1, 1'b0, r_tag};
                    end
            default: ;
        endcase
    end
    assign rom_a = RA'({cnt, 3'd0} + LW'(k));

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_CLR; cnt <= '0; k <= '0; rr <= '0; ready <= 1'b0;
            r_cli <= '0; r_we <= 1'b0; r_addr <= '0; r_wdata <= '0;
            c_ack <= '0; c_rdata <= '0;
            l_req <= 1'b0; l_we <= 1'b0; l_addr <= '0; l_wdata <= '0;
            n_access <= '0; n_miss <= '0;
        end else begin
            c_ack <= '0;
            case (st)
                S_CLR: begin
                    cnt <= cnt + 1'b1;
                    if (cnt[L-1:0] == '1) begin cnt <= '0; st <= S_WAIT; end
                end
                S_WAIT: if (mem_ok) begin
                    if (ZERO_FILL) begin
                        st <= S_ZERO; l_req <= 1'b1; l_we <= 1'b1; l_addr <= '0; l_wdata <= '0;
                    end else if (HAVE_ROM) begin st <= S_ROMRD; k <= '0; end
                    else begin st <= S_IDLE; ready <= 1'b1; end
                end
                S_ZERO: if (l_ack) begin
                    if (l_addr == '1) begin
                        l_req <= 1'b0;
                        if (HAVE_ROM) begin st <= S_ROMRD; k <= '0; end
                        else begin st <= S_IDLE; ready <= 1'b1; end
                    end else l_addr <= l_addr + 1'b1;
                end
                S_ROMRD: begin                      // ROM word k - 1 is on rom_q
                    k <= k + 1'b1;
                    if (k != 4'd0) l_wdata[64 * (int'(k) - 1) +: 64] <= rom_q;
                    if (k == 4'd8) begin
                        st <= S_ROMWR; l_req <= 1'b1; l_we <= 1'b1;
                        l_addr <= ROM_BASE[AW-1:3] + LW'(cnt);
                    end
                end
                S_ROMWR: if (l_ack) begin
                    l_req <= 1'b0; k <= '0;
                    if (int'(cnt) == ROM_LINES - 1) begin st <= S_IDLE; ready <= 1'b1; end
                    else begin cnt <= cnt + 1'b1; st <= S_ROMRD; end
                end
                S_IDLE: if (pick_ok) begin
                    r_cli <= pick; r_we <= c_we[pick]; r_addr <= c_addr[pick]; r_wdata <= c_wdata[pick];
                    st <= S_LOOK;
                end
                S_LOOK: begin
                    if (t_valid && t_tag == r_tag) begin
                        c_ack[r_cli] <= 1'b1; c_rdata <= d_q[r_off];
                        rr <= CW'((int'(r_cli) + 1) % NC);
                        n_access <= n_access + 1'b1;
                        st <= S_IDLE;
                    end else begin
                        n_miss <= n_miss + 1'b1;
                        l_req <= 1'b1;
                        if (t_valid && t_dirty) begin
                            l_we <= 1'b1; l_addr <= {t_tag, r_idx}; l_wdata <= d_q; st <= S_WB;
                        end else begin
                            l_we <= 1'b0; l_addr <= {r_tag, r_idx}; st <= S_FILL;
                        end
                    end
                end
                S_WB: if (l_ack) begin l_we <= 1'b0; l_addr <= {r_tag, r_idx}; st <= S_FILL; end
                S_FILL: if (l_ack) begin l_req <= 1'b0; st <= S_RETRY; end
                S_RETRY: st <= S_LOOK;
                default: st <= S_CLR;
            endcase
        end
    end
endmodule
