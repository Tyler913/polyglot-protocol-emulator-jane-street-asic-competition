// Copyright (c) 2026 Tyler Hong
// SPDX-License-Identifier: Apache-2.0
//
// Formal check of pg_fifo (src/pg_fifo.v) against a reference queue written
// from its specification: first-word fall-through, a push when full and a pop
// when empty are ignored, level = number of entries. The reference keeps its
// own copy of the entries; every output of the FIFO must equal the
// reference's in every cycle, for every input sequence (unbounded proof).
`default_nettype none
`ifdef REACH   // reachability run: cover k becomes "never", which must fail
`define REACH_(k, c) if (`REACH == k) assert (!(c));
`else
`define REACH_(k, c) cover (c);
`endif
module fifo_check (
    input wire       clk,
    input wire       rst,
    input wire       push,
    input wire [7:0] din,
    input wire       pop
);
  localparam AW = 2, N = 1 << AW;
  wire [7:0]  dout;
  wire [AW:0] level;
  wire        full, empty;

  pg_fifo #(.W(8), .AW(AW)) dut (
      .clk(clk), .rst(rst), .push(push), .din(din), .pop(pop),
      .dout(dout), .level(level), .full(full), .empty(empty));

  // Reference: an array shifted on every pop, count = entries
  reg [7:0]  q [0:N-1];
  reg [AW:0] count;
  wire do_push = push && count != N;
  wire do_pop  = pop && count != 0;
  integer i;
  always @(posedge clk) begin
    if (rst) begin
      count <= 0;
    end else begin
      for (i = 0; i < N - 1; i = i + 1)
        if (do_pop) q[i] <= q[i + 1];
      if (do_push) q[count - (do_pop ? 1 : 0)] <= din;
      count <= count + do_push - do_pop;
    end
  end

  reg init = 1'b1;
  always @(posedge clk) init <= 1'b0;
  always @(*) if (init) assume (rst);

  always @(posedge clk) if (!init && !$past(rst)) begin
    assert (level == count);
    assert (full == (count == N));
    assert (empty == (count == 0));
    if (count != 0) assert (dout == q[0]);
  end

  // Reachability (formal/*_cover.sby): the checks above are not vacuous
  always @(posedge clk) if (!init && !rst) begin
    `REACH_(1, full)
    `REACH_(2, count == N && push && pop)
    `REACH_(3, count == 1 && push && pop)
  end
endmodule
