// Copyright (c) 2026 Tyler Hong
// SPDX-License-Identifier: Apache-2.0
//
// Formal check of the timed GPIO in pg_sysio (src/pg_sysio.v), from its
// specification in the header of that file:
//   "a queue of events, each 'at cycle T, set the pins in MASK to VALUE' ...
//    The event takes effect exactly in the cycle in which NOW == T. An event
//    whose time has already passed takes effect at once and sets LATE."
//
// The checker sees the chip only through its register port and pins, as the
// CPU does. The CPU side is free: any access in any cycle. One event is
// tracked (the `track` input lets the solver pick any push). It must be
// pushed into a queue known to be empty (a TG_WAIT read completed since the
// last push, which is how firmware waits for the queue), it targets GPIO_OUT
// with a non-empty mask, and while it waits the CPU neither writes GPIO_OUT
// or GPIO_OE nor pushes another event (the only other writers of the pins) nor
// clears LATE.
//
//   P1 on time: an event whose time T is MIN_LEAD..MAXL cycles ahead of NOW
//      (MAXL = 2^20, or MAX_LEAD when defined)
//      in the cycle it is pushed (MIN_LEAD = 2: the event enters the queue
//      at the end of the push cycle and can take effect one edge later) keeps the
//      tracked pins at their old value in every cycle before NOW == T and
//      shows VALUE in the cycle in which NOW == T;
//   P2 an on-time event never sets LATE: with LATE cleared (TG_STATUS bit 8
//      written) after the queue was seen empty, a TG_STATUS read while the
//      event waits or after it took effect (until the next push) shows
//      LATE = 0;
//   P3 late: an event whose time has passed (NOW - T = 0..2^30) shows VALUE on
//      the tracked pins two cycles after the push (it reaches the head of
//      the queue, then takes effect "at once"), and TG_STATUS then shows
//      LATE = 1.
//   P4 the event changes only the pins in its mask, and only GPIO_OUT: the
//      other pins and GPIO_OE keep their values while it waits and when it
//      takes effect.
// NOW is the chip's cycle counter; the checker counts cycles from reset
// with its own copy and checks that NOW reads the same (P0).
`default_nettype none
`ifdef REACH   // reachability run: cover k becomes "never", which must fail
`define REACH_(k, c) if (`REACH == k) assert (!(c));
`else
`define REACH_(k, c) cover (c);
`endif
module tgpio_check (
    input wire        clk,
    input wire        rst,
    input wire        valid,
    input wire        write,
    input wire [7:0]  addr,
    input wire [31:0] wdata,
    input wire [31:0] pin_in,
    input wire        track
);
  wire [31:0] rdata;
  wire        ready;
  wire [13:0] gpio_out;
  wire [7:0]  gpio_oe;
  wire        host_irq, cap_ready;

  pg_sysio #(.TG_AW(2)) dut (
      .clk(clk), .rst(rst), .valid(valid), .write(write), .addr(addr), .wdata(wdata),
      .rdata(rdata), .ready(ready), .pin_in(pin_in), .gpio_out(gpio_out), .gpio_oe(gpio_oe),
      .host_irq(host_irq), .cap_ready(cap_ready));

  reg init = 1'b1;
  always @(posedge clk) init <= 1'b0;
  always @(*) if (init) assume (rst);

  wire acc  = valid && ready;
  wire wr   = acc && write;
  wire rd   = acc && !write;
  wire push = wr && addr == 8'h34;

  reg [31:0] now_m, tgt_m;
  reg        known_empty, known_clear;
  always @(posedge clk) begin
    if (rst) begin
      now_m <= 0;
      tgt_m <= 0;
      known_empty <= 1'b1;
      known_clear <= 1'b1;
    end else begin
      now_m <= now_m + 1;
      if (wr && addr == 8'h30) tgt_m <= wdata;
      if (push) known_empty <= 1'b0;
      else if (rd && addr == 8'h3C) known_empty <= 1'b1;   // TG_WAIT completed: queue empty
      if (push) known_clear <= 1'b0;   // any queued event may fire late
      else if (wr && addr == 8'h38 && wdata[8] && known_empty) known_clear <= 1'b1;
    end
  end

  // P0: NOW
  always @(*) if (!init && !rst && rd && addr == 8'h04) assert (rdata == now_m);

  // The tracked event
  wire [31:0] ahead = tgt_m - now_m;
  wire        start = track && push && known_empty && !wdata[31] && wdata[29:16] != 0;
  always @(*) if (track) assume (start);
  wire [31:0] behind = now_m - tgt_m;
  wire        late_ev = behind <= 32'h4000_0000;   // T already passed (by 0..2^30 cycles)
  localparam  MIN_LEAD = 2;   // see P1
`ifdef MAX_LEAD
  localparam [31:0] MAXL = `MAX_LEAD;
`else
  localparam [31:0] MAXL = 32'h0010_0000;
`endif
  // Times are compared wrap-safely over spans below 2^31: an event is either
  // on time (P1, P2) or late (P3)
  always @(*) if (start && !late_ev) assume (ahead >= MIN_LEAD && ahead <= MAXL);

  reg         pend, done, is_late, clear_at_start;
  reg  [1:0]  age;
  reg  [31:0] t_ev;
  reg  [13:0] m_ev, v_ev, old_ev, old_all;
  reg  [7:0]  old_oe;
  always @(*) if (pend) assume (!(wr && (addr == 8'h10 || addr == 8'h14 || addr == 8'h34 || addr == 8'h38)));
  always @(*) if (pend || done) assume (!rst);

  always @(posedge clk) begin
    if (rst) begin
      pend <= 1'b0;
      done <= 1'b0;
    end else if (start) begin
      pend    <= 1'b1;
      done    <= 1'b0;
      is_late <= late_ev;
      clear_at_start <= known_clear;
      age     <= 0;
      t_ev    <= tgt_m;
      m_ev    <= wdata[29:16];
      v_ev    <= wdata[13:0] & wdata[29:16];
      old_ev  <= gpio_out & wdata[29:16];
      old_all <= gpio_out;
      old_oe  <= gpio_oe;
    end else if (pend) begin
      if (age != 2'd3) age <= age + 1;
      if (is_late ? age == 2'd1 : now_m == t_ev) begin
        pend <= 1'b0;
        done <= 1'b1;
      end
    end else if (push || (wr && addr == 8'h38)) begin
      done <= 1'b0;
    end
  end

  // ---- helper invariants ------------------------------------------------
  // Internal signals of the DUT, tied to these wires by the proof script
  // (yosys has no hierarchical references: `connect -set pk_now dut.now` ...
  // after flatten). They are asserted too, so they are proved, not assumed;
  // they only make the proof converge.
  wire [31:0] pk_now;
  wire        pk_empty, pk_late;
  wire [2:0]  pk_level;
  wire [60:0] pk_head;
  always @(*) if (!init && !rst) begin
    assert (pk_now == now_m);
    if (known_empty) assert (pk_empty);
    if (pend && (is_late ? age == 2'd0 : now_m != t_ev)) begin
      assert (pk_level == 3'd1);
      assert (pk_head[31:0] == t_ev && pk_head[59:46] == m_ev &&
              (pk_head[45:32] & m_ev) == v_ev && !pk_head[60]);
    end
    if (pend && !is_late) assert (t_ev - now_m <= MAXL);
    if (pend && is_late) assert (age <= 2'd1 && now_m - t_ev <= 32'h4000_0002);
    if ((pend || done) && !is_late && clear_at_start) assert (!pk_late);
    if (done && is_late) assert (pk_late);
  end

  always @(posedge clk) if (!init && !$past(rst)) begin
    if (pend && !is_late) begin
      if (now_m != t_ev) assert ((gpio_out & m_ev) == old_ev);   // P1 before T
      else               assert ((gpio_out & m_ev) == v_ev);     // P1 at T
    end
    if (pend && is_late && age == 2'd1) assert ((gpio_out & m_ev) == v_ev);   // P3 pins
    if (pend) assert ((gpio_out & ~m_ev) == (old_all & ~m_ev) && gpio_oe == old_oe);   // P4
  end
  always @(*) if (!init && !rst && rd && addr == 8'h38) begin
    if ((pend || done) && !is_late && clear_at_start) assert (!rdata[8]);   // P2
    if (done && is_late) assert (rdata[8]);                                 // P3 LATE
  end

  // Reachability (formal/*_cover.sby): the checks above are not vacuous
  always @(*) if (!init && !rst) begin
    `REACH_(1, pend && !is_late && now_m == t_ev && t_ev - now_m == 0 && age == 2'd3)   // an on-time event 3+ cycles ahead lands
    `REACH_(2, pend && is_late && age == 2'd1)                                        // a late event takes effect
    `REACH_(3, done && is_late && rd && addr == 8'h38)                                // ... and LATE is read
    `REACH_(4, (pend || done) && !is_late && clear_at_start && rd && addr == 8'h38)   // P2 is exercised
  end
endmodule
