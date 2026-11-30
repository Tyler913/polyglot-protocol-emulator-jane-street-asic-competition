// Copyright (c) 2026 Tyler Hong
// SPDX-License-Identifier: Apache-2.0
//
// Formal check of the bus fabric (src/pg_ahb.v): the CPU (AHB-Lite), the
// host byte port and the DMA word port share one single-port SRAM. From the
// header of pg_ahb.v: the host has priority over a CPU SRAM read, a pending CPU write goes first,
// the DMA comes after the host, and an SRAM read stretched by a host access
// keeps its word.
//
// The checker provides the SRAM (one 32-bit word per address, byte masks,
// read data one cycle after the read) and keeps a reference memory written
// in program order by the masters' own requests: the CPU's write data phase
// (HWDATA with the byte lanes of HSIZE/HADDR), the host's byte, the DMA's
// word. Addresses are limited to four words (any four: haddr[13:2],
// host_addr[13:2] and dma_addr are 0..3) so that the memory is small; the
// fabric's address paths are 12 bits wide whatever the value. The masters
// are free within their protocols: AHB-Lite (address phase held while HREADY
// is low, aligned transfers), the host holds its request until the ack, the
// DMA asks for one word at a time. Properties, for every run:
//   M1 a CPU read returns the reference word;
//   M2 a host read returns the reference byte;
//   M3 a DMA read gets the reference word on the SRAM read data;
//   M4 every SRAM write is the request of one master, with that master's
//      data and byte mask (no lost, doubled or misdirected write): checked by
//      the SRAM contents equal to the reference memory in every cycle;
//   M5 a host request waits only while the CPU writes: in every cycle of a
//      pending request either the host or a CPU data-phase store has the
//      port. (pg_ahb.v's header says "every host byte is served within two
//      cycles"; that holds unless the CPU stores in consecutive cycles, which
//      this check found: the wait is one cycle per back-to-back store.)
//   M6 every SRAM write belongs to one master's write request.
`default_nettype none
`ifdef REACH   // reachability run: cover k becomes "never", which must fail
`define REACH_(k, c) if (`REACH == k) assert (!(c));
`else
`define REACH_(k, c) cover (c);
`endif
module ahb_check (
    input wire        clk,
    input wire        rst,
    input wire        cpu_halted,
    input wire [31:0] haddr,
    input wire        hwrite,
    input wire [1:0]  htrans,
    input wire [2:0]  hsize,
    input wire [31:0] hwdata,
    input wire [31:0] reg_rdata,
    input wire        reg_ready,
    input wire        host_req,
    input wire        host_we,
    input wire [15:0] host_addr,
    input wire [7:0]  host_wdata,
    input wire        dma_req,
    input wire        dma_we,
    input wire [11:0] dma_addr,
    input wire [31:0] dma_wdata
);
  wire        hready;
  wire [31:0] hrdata;
  wire        sram_en, sram_we;
  wire [11:0] sram_addr;
  wire [31:0] sram_wdata, sram_wmask;
  reg  [31:0] sram_rdata;
  wire        reg_valid, reg_write;
  wire [11:0] reg_addr;
  wire [31:0] reg_wdata;
  wire        host_ack, dma_gnt;
  wire [7:0]  host_rdata;

  pg_ahb dut (
      .clk(clk), .rst(rst), .cpu_halted(cpu_halted),
      .haddr(haddr), .hwrite(hwrite), .htrans(htrans), .hsize(hsize), .hwdata(hwdata),
      .hready(hready), .hrdata(hrdata),
      .sram_en(sram_en), .sram_we(sram_we), .sram_addr(sram_addr), .sram_wdata(sram_wdata),
      .sram_wmask(sram_wmask), .sram_rdata(sram_rdata),
      .reg_valid(reg_valid), .reg_write(reg_write), .reg_addr(reg_addr), .reg_wdata(reg_wdata),
      .reg_rdata(reg_rdata), .reg_ready(reg_ready),
      .host_req(host_req), .host_we(host_we), .host_addr(host_addr), .host_wdata(host_wdata),
      .host_ack(host_ack), .host_rdata(host_rdata),
      .dma_req(dma_req), .dma_we(dma_we), .dma_addr(dma_addr), .dma_wdata(dma_wdata), .dma_gnt(dma_gnt));

  reg init = 1'b1;
  always @(posedge clk) init <= 1'b0;
  always @(*) if (init) assume (rst);
  always @(*) if (!init) assume (!rst);

  // ---- master protocols ------------------------------------------------------
  // The CPU runs (the host loads while it is halted, a simpler case)
  always @(*) assume (cpu_halted == init);   // cpu_run is a register reset to 0
  // AHB-Lite: aligned transfers, NONSEQ/IDLE, address phase held while HREADY low
  always @(*) begin
    assume (htrans == 2'b00 || htrans == 2'b10);
    if (htrans[1]) begin
      assume (hsize <= 3'd2);
      if (hsize == 3'd1) assume (!haddr[0]);
      if (hsize == 3'd2) assume (haddr[1:0] == 2'b00);
      if (!haddr[31]) assume (haddr[30:4] == 0);     // four SRAM words
    end
  end
  reg        hready_q;
  reg [31:0] haddr_q, hwdata_q;
  reg        hwrite_q;
  reg [1:0]  htrans_q;
  reg [2:0]  hsize_q;
  always @(posedge clk) begin
    hready_q <= rst ? 1'b1 : hready;
    haddr_q <= haddr; hwrite_q <= hwrite; htrans_q <= htrans; hsize_q <= hsize; hwdata_q <= hwdata;
  end
  always @(*) if (!init && !hready_q) begin
    assume (haddr == haddr_q && hwrite == hwrite_q && htrans == htrans_q && hsize == hsize_q);
  end
  // Write data of a data phase is held until it completes
  reg dp_valid, dp_wr, dp_sram;
  reg [31:0] dp_a;
  reg [2:0]  dp_sz;
  always @(posedge clk) begin
    if (rst) begin
      dp_valid <= 1'b0;
    end else if (hready) begin
      dp_valid <= htrans[1];
      dp_wr <= hwrite; dp_sram <= !haddr[31]; dp_a <= haddr; dp_sz <= hsize;
    end
  end
  reg dp_first;   // first cycle of the data phase
  always @(posedge clk) dp_first <= rst ? 1'b0 : hready;
  always @(*) if (!init && dp_valid && !dp_first) assume (hwdata == hwdata_q);

  // Host: request held (same address and data) until the ack; four words
  reg        hreq_q, hwe_q;
  reg [15:0] haddr_h_q;
  reg [7:0]  hwd_q;
  always @(posedge clk) begin
    hreq_q <= !rst && host_req && !host_ack;
    hwe_q <= host_we; haddr_h_q <= host_addr; hwd_q <= host_wdata;
  end
  always @(*) begin
    assume (host_addr[15:4] == 0);
    if (!init && hreq_q && !host_ack) assume (host_req && host_we == hwe_q && host_addr == haddr_h_q && host_wdata == hwd_q);
    if (host_ack) assume (!host_req);    // a new request starts after the ack (one byte at a time)
  end
  // DMA: four words; host and DMA idle during reset (the DMA is reset with the CPU)
  always @(*) assume (dma_addr[11:2] == 0);
  always @(*) if (init) assume (!dma_req && !host_req);

  // ---- SRAM model and reference memory --------------------------------------
  reg [31:0] mem [0:3];     // the SRAM
  reg [31:0] ref [0:3];     // what the masters wrote, in order
  reg [1:0]  rd_a;
  wire [31:0] bm = sram_wmask;
  integer i;
  always @(posedge clk) begin
    if (sram_en && sram_we)
      mem[sram_addr[1:0]] <= (mem[sram_addr[1:0]] & ~bm) | (sram_wdata & bm);
    rd_a <= sram_addr[1:0];
  end
  always @(*) sram_rdata = mem[rd_a];

  // Internal signals that say which master owns the port this cycle (tied by
  // the script with connect -set after flatten); proved below to match the
  // masters' requests, so they only name the owner
  wire pk_wr_now, pk_host_go, pk_dma_go;
  wire cpu_w = pk_wr_now && !cpu_halted;   // the CPU writes only while it runs

  // Byte lanes of the CPU's data phase
  reg [3:0] strb;
  always @(*) case (dp_sz[1:0])
    2'd0:    strb = 4'b0001 << dp_a[1:0];
    2'd1:    strb = dp_a[1] ? 4'b1100 : 4'b0011;
    default: strb = 4'b1111;
  endcase
  wire [31:0] cpu_m = {{8{strb[3]}}, {8{strb[2]}}, {8{strb[1]}}, {8{strb[0]}}};
  wire [31:0] host_m = {{8{host_addr[1:0] == 2'd3}}, {8{host_addr[1:0] == 2'd2}},
                        {8{host_addr[1:0] == 2'd1}}, {8{host_addr[1:0] == 2'd0}}};

  // One CPU write per data phase: done flag
  reg cpu_wrote;
  always @(posedge clk) cpu_wrote <= (rst || hready) ? 1'b0 : (cpu_wrote || cpu_w);

  always @(posedge clk) begin
    if (cpu_w)
      ref[dp_a[3:2]] <= (ref[dp_a[3:2]] & ~cpu_m) | (hwdata & cpu_m);
    else if (pk_host_go && host_we)
      ref[host_addr[3:2]] <= (ref[host_addr[3:2]] & ~host_m) | ({4{host_wdata}} & host_m);
    else if (pk_dma_go && dma_we)
      ref[dma_addr[1:0]] <= dma_wdata;
  end
  // Both start equal (any contents)
  always @(*) if (init) for (i = 0; i < 4; i = i + 1) assume (mem[i] == ref[i]);

  // ---- properties -------------------------------------------------------------
  // the owner signals agree with the requests
  always @(*) if (!init) begin
    if (cpu_w) assert (dp_valid && dp_sram && dp_wr && !cpu_wrote);
    if (pk_host_go) assert (host_req);
    if (pk_dma_go) assert (dma_req && dma_gnt);
    assert (!(cpu_w && pk_host_go) && !(cpu_w && pk_dma_go) && !(pk_host_go && pk_dma_go));
    // M4: the SRAM always holds what the masters wrote
    for (i = 0; i < 4; i = i + 1) assert (mem[i] == ref[i]);
    // a CPU write data phase does not complete before its write
    if (hready && dp_valid && dp_sram && dp_wr) assert (cpu_wrote || cpu_w);
    // M6: every SRAM write belongs to a master's write request (none from
    // a register-port access or a read)
    if (sram_en && sram_we) assert (cpu_w || (pk_host_go && host_we) || (pk_dma_go && dma_we));
  end

  // M1: CPU read data, at the end of its data phase, is the word as written
  // before it (reads see the memory at the cycle the port read it)
  reg [31:0] cpu_expect;
  reg        cpu_expect_v;
  always @(posedge clk) begin
    if (rst) cpu_expect_v <= 1'b0;
    else if (hready && htrans[1] && !hwrite && !haddr[31]) begin cpu_expect_v <= 1'b1; cpu_expect <= ref[haddr[3:2]]; end
    else if (hready) cpu_expect_v <= 1'b0;
  end
  // A host or DMA write to that word may land while the CPU read is stretched:
  // the CPU then gets the word as it was when its read was issued (its read
  // happened first), which is what cpu_expect holds.
  always @(*) if (!init && hready && dp_valid && dp_sram && !dp_wr && cpu_expect_v) assert (hrdata == cpu_expect);

  // M2: host read byte
  reg [7:0] host_expect;
  always @(posedge clk) if (pk_host_go) host_expect <= ref[host_addr[3:2]] >> (8 * host_addr[1:0]);
  always @(*) if (!init && host_ack && !hwe_q) assert (host_rdata == host_expect);

  // M3: DMA read word, on sram_rdata the cycle after the grant
  reg        dma_rd_q;
  reg [31:0] dma_expect;
  always @(posedge clk) begin
    dma_rd_q <= !rst && pk_dma_go && !dma_we;
    if (pk_dma_go) dma_expect <= ref[dma_addr[1:0]];
  end
  always @(*) if (!init && dma_rd_q) assert (sram_rdata == dma_expect);

  // M5: the host is held off only by a CPU store: in every cycle of a
  // pending host request, either the host gets the port or the CPU's
  // data-phase write does (so a host byte waits exactly as many cycles as
  // the CPU stores back to back, then gets the next one)
  always @(*) if (!init && host_req && !host_ack) assert (pk_host_go || cpu_w);


  // Reachability (formal/*_cover.sby): the checks above are not vacuous
  always @(*) if (!init) begin
    `REACH_(1, host_ack && !hwe_q && haddr_h_q[1:0] == 2'd3)               // a host read of byte lane 3
    `REACH_(2, hready && dp_valid && dp_sram && !dp_wr && cpu_expect_v && !hready_q) // a CPU read that was stretched
    `REACH_(3, dma_rd_q)                                                   // a DMA read
    `REACH_(4, host_req && !host_ack && !pk_host_go && cpu_w)              // the host waits for a CPU store
  end
endmodule
