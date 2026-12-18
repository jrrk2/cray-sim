// Cray X-MP inter-CPU shared registers: per cluster 8 SB (24-bit), 8 ST (64-bit) and 32
// semaphores. Cluster 0 means "no cluster" and has no registers.
//
// This version serves one CPU port with combinational reads. A multi-CPU system needs an
// arbiter in front of it, so that test-and-set stays atomic across CPUs.
module cray_cluster #(
    parameter int N_CLUSTERS = 7          // clusters 1..N_CLUSTERS
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic [2:0]  cl_num,
    input  logic [2:0]  cl_idx,
    output logic [23:0] sb_rdata,
    output logic [63:0] st_rdata,
    output logic [31:0] sm_rdata,
    input  logic        sb_we,
    input  logic        st_we,
    input  logic        sm_we,
    input  logic        sm_set,
    input  logic        sm_clr,
    input  logic [4:0]  sm_idx,
    input  logic [63:0] wdata,
    input  logic [31:0] sm_wdata,
    // deadlock detection: every CPU of the cluster waits on a test-and-set
    input  logic        ts_blocked,
    output logic        deadlock
);
    // cluster c, register r at index 8c + r (one-dimensional, for the widest synthesizer support)
    logic [23:0] sb_mem [64] /*verilator public_flat_rd*/;
    logic [63:0] st_mem [64] /*verilator public_flat_rd*/;
    logic [31:0] sm_mem [8]  /*verilator public_flat_rd*/;

    logic valid;
    assign valid = (cl_num != 3'd0) && (int'(cl_num) <= N_CLUSTERS);

    logic [5:0]  ci;
    logic [23:0] sb_q;
    logic [63:0] st_q;
    logic [31:0] sm_q, sm_next;
    assign ci   = {cl_num, cl_idx};
    assign sb_q = sb_mem[ci];
    assign st_q = st_mem[ci];
    assign sm_q = sm_mem[cl_num];

    assign sb_rdata = valid ? sb_q : 24'd0;
    assign st_rdata = valid ? st_q : 64'd0;
    assign sm_rdata = valid ? sm_q : 32'd0;

    // semaphores: whole-word update (write, then set, then clear, as the CPU issues them)
    always_comb begin
        sm_next = sm_we ? sm_wdata : sm_q;
        if (sm_set) sm_next = sm_next | (32'd1 << sm_idx);
        if (sm_clr) sm_next = sm_next & ~(32'd1 << sm_idx);
    end

    // The shared registers are not reset: they start at zero from configuration, as the
    // simulator's do when its clusters are created.
    initial begin
        for (int n = 0; n < 64; n++) begin sb_mem[n] = '0; st_mem[n] = '0; end
        for (int c = 0; c < 8; c++) sm_mem[c] = '0;
    end
    always_ff @(posedge clk) begin
        if (valid && sb_we) sb_mem[ci] <= wdata[23:0];
        if (valid && st_we) st_mem[ci] <= wdata;
        if (valid && (sm_we || sm_set || sm_clr)) sm_mem[cl_num] <= sm_next;
    end

    // single CPU: it is the whole cluster, so a blocked test-and-set is a deadlock
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) deadlock <= 1'b0;
        else        deadlock <= ts_blocked & valid;
    end
endmodule
