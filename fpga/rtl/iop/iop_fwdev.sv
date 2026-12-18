// IOP device channels served by firmware: a mailbox between the IOPs' device ports (iop_cluster
// dev_* and dd_*) and a small processor (ios_ctl), which models the devices behind those channels
// (the Peripheral Expander, and whatever else is given to it).
//
// An I/O instruction to a channel in FW_CH[n] holds IOP n (its CPU waits in the I/O state, as the
// simulator's DoIo returns before the next instruction) until the firmware answers it.  Each IOP
// has at most one request outstanding; the firmware sees the lowest-numbered IOP's first.
// The channels' done, busy and interrupt lines are registers the firmware writes.  A master clear
// of an IOP clears that IOP's firmware channels' lines and sets a flag the firmware reads and
// clears, before it takes the IOP's next request.
//
// Registers (bus_addr is the word index, 32-bit):
//   0  R  request: {valid[31], node[25:24], function[19:16], channel[13:8]}
//   1  R  the request's data
//   2  W  answer: {node[25:24], data[15:0]}: the request's result, and the IOP goes on
//   3  W  channel lines: {node[25:24], channel[13:8], interrupt[2], busy[1], done[0]}
//   4  R  master clears seen, a bit per node;  W  clears the bits written 1
//   5  W  DMA address: {node[25:24], parcel address[15:0]}
//   6  W  DMA: the parcel written at the address;  R  the parcel read from it.  Either way the
//         address then steps by one.
//   7  W  channel present: {node[25:24], channel[13:8], present[0]} (only channels in FW_CH can be;
//         none is until the firmware says so);  R  {NIOP[31:28], 0}
module iop_fwdev #(
    parameter int                     NIOP  = 3,
    parameter logic [NIOP-1:0][41:0]  FW_CH = '0
) (
    input  logic                    clk,
    input  logic                    rst_n,
    // the IOPs' device ports, for the channels in FW_CH
    input  logic [NIOP-1:0]         dev_req,
    input  logic [NIOP-1:0][5:0]    dev_chan,
    input  logic [NIOP-1:0][3:0]    dev_fn,
    input  logic [NIOP-1:0][15:0]   dev_wdata,
    output logic [NIOP-1:0]         dev_ack,
    output logic [NIOP-1:0][15:0]   dev_rdata,
    output logic [NIOP-1:0][41:0]   dev_present,
    output logic [NIOP-1:0][41:0]   dev_done,
    output logic [NIOP-1:0][41:0]   dev_busy,
    output logic [NIOP-1:0][41:0]   dev_int,
    input  logic [NIOP-1:0]         dev_mc,
    // local memory DMA
    output logic [NIOP-1:0]         dd_req,
    output logic [NIOP-1:0]         dd_we,
    output logic [NIOP-1:0][15:0]   dd_addr,
    output logic [NIOP-1:0][15:0]   dd_wdata,
    input  logic [NIOP-1:0]         dd_gnt,
    input  logic [NIOP-1:0][15:0]   dd_rdata,
    // the processor: held until bus_ack (one clock)
    input  logic                    bus_req,
    input  logic                    bus_we,
    input  logic [2:0]              bus_addr,
    input  logic [31:0]             bus_wdata,
    output logic                    bus_ack,
    output logic [31:0]             bus_rdata
);
    logic [NIOP-1:0]        pend, ack_q, mc_seen;
    logic [NIOP-1:0][5:0]   p_chan;
    logic [NIOP-1:0][3:0]   p_fn;
    logic [NIOP-1:0][15:0]  p_data, a_data;
    logic [NIOP-1:0][41:0]  r_done, r_busy, r_int, r_present;
    logic [1:0]             d_node;
    logic [15:0]            d_addr;
    logic                   d_go, d_we, d_wait;
    logic [15:0]            d_wdata;
    logic [1:0]             first;

    always_comb begin
        first = '0;
        for (int n = NIOP - 1; n >= 0; n--) if (pend[n]) first = 2'(n);
    end

    assign dev_present = r_present & FW_CH;
    assign dev_done    = r_done & FW_CH;
    assign dev_busy    = r_busy & FW_CH;
    assign dev_int     = r_int  & FW_CH;
    assign dev_ack     = ack_q;
    assign dev_rdata   = a_data;

    always_comb begin
        dd_req = '0; dd_we = '0; dd_addr = '0; dd_wdata = '0;
        dd_req[d_node]   = d_go;
        dd_we[d_node]    = d_we;
        dd_addr[d_node]  = d_addr;
        dd_wdata[d_node] = d_wdata;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pend <= '0; ack_q <= '0; mc_seen <= '0; p_chan <= '0; p_fn <= '0; p_data <= '0; a_data <= '0;
            r_done <= '0; r_busy <= '0; r_int <= '0; r_present <= '0;
            d_node <= '0; d_addr <= '0; d_go <= 1'b0; d_we <= 1'b0; d_wait <= 1'b0; d_wdata <= '0;
            bus_ack <= 1'b0; bus_rdata <= '0;
        end else begin
            ack_q   <= '0;
            bus_ack <= 1'b0;
            for (int n = 0; n < NIOP; n++) begin
                if (dev_mc[n]) begin
                    pend[n] <= 1'b0; mc_seen[n] <= 1'b1;
                    r_done[n] <= '0; r_busy[n] <= '0; r_int[n] <= '0;
                end else if (dev_req[n] && FW_CH[n][dev_chan[n]] && !pend[n] && !ack_q[n]) begin
                    pend[n] <= 1'b1; p_chan[n] <= dev_chan[n]; p_fn[n] <= dev_fn[n]; p_data[n] <= dev_wdata[n];
                end
            end
            // DMA: one parcel, then the read data the clock after the grant
            if (d_wait) begin
                d_wait <= 1'b0; bus_ack <= 1'b1; bus_rdata <= {16'd0, dd_rdata[d_node]};
                d_addr <= d_addr + 16'd1;
            end else if (d_go && dd_gnt[d_node]) begin
                d_go <= 1'b0;
                if (d_we) begin bus_ack <= 1'b1; d_addr <= d_addr + 16'd1; end
                else d_wait <= 1'b1;
            end else if (bus_req && !bus_ack && !d_go) begin
                unique case (bus_addr)
                    3'd0: begin
                        bus_rdata <= {|pend, 5'd0, first, 4'd0, p_fn[first], 2'd0, p_chan[first], 8'd0};
                        bus_ack <= 1'b1;
                    end
                    3'd1: begin bus_rdata <= {16'd0, p_data[first]}; bus_ack <= 1'b1; end
                    3'd2: begin
                        if (bus_we && pend[bus_wdata[25:24]] && !dev_mc[bus_wdata[25:24]]) begin
                            pend[bus_wdata[25:24]]   <= 1'b0;
                            ack_q[bus_wdata[25:24]]  <= 1'b1;
                            a_data[bus_wdata[25:24]] <= bus_wdata[15:0];
                        end
                        bus_ack <= 1'b1;
                    end
                    3'd3: begin
                        if (bus_we && !dev_mc[bus_wdata[25:24]]) begin
                            r_done[bus_wdata[25:24]][bus_wdata[13:8]] <= bus_wdata[0];
                            r_busy[bus_wdata[25:24]][bus_wdata[13:8]] <= bus_wdata[1];
                            r_int[bus_wdata[25:24]][bus_wdata[13:8]]  <= bus_wdata[2];
                        end
                        bus_ack <= 1'b1;
                    end
                    3'd4: begin
                        bus_rdata <= 32'(mc_seen);
                        if (bus_we) mc_seen <= mc_seen & ~NIOP'(bus_wdata) | dev_mc;
                        bus_ack <= 1'b1;
                    end
                    3'd5: begin
                        if (bus_we) begin d_node <= bus_wdata[25:24]; d_addr <= bus_wdata[15:0]; end
                        bus_ack <= 1'b1;
                    end
                    3'd6: begin d_go <= 1'b1; d_we <= bus_we; d_wdata <= bus_wdata[15:0]; end
                    default: begin
                        if (bus_we) r_present[bus_wdata[25:24]][bus_wdata[13:8]] <= bus_wdata[0];
                        bus_rdata <= {4'(NIOP), 28'd0}; bus_ack <= 1'b1;
                    end
                endcase
            end
        end
    end
endmodule
