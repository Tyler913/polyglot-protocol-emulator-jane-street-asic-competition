// Copyright (c) 2026 Tyler Hong
// SPDX-License-Identifier: Apache-2.0
//
// Formal check of a DMA channel (src/pg_dma.v) against the ring-buffer
// contract in the header of that file. Channel 0 is configured by register
// writes (START < END, HEAD and TAIL inside the ring), then enabled in either
// direction with any pace; channel 1 stays off. While channel 0 runs, the CPU
// may only move TAIL, as C does: in an IO -> SRAM ring it hands back words it
// has read (TAIL moves forward, at most to HEAD); in an SRAM -> IO ring it
// adds words it has written (TAIL moves forward, at most to the word before
// HEAD). The engine pace inputs, the IO bus and SRAM grants and all data are
// free. Properties, for every run:
//   R1 every SRAM access of the channel is inside [START, END);
//   R2 the channel works through the ring in order: each SRAM access is at
//      the checker's own position, which advances by one word (when a word is
//      done: written to SRAM, or written to the IO register) and wraps from
//      END - 1 to START;
//   R3 IO -> SRAM: it never writes into the words C has not read yet (it
//      writes only while the ring is not full: the next position is not
//      TAIL); SRAM -> IO: it reads only words C has written (position !=
//      TAIL);
//   R4 data: IO -> SRAM, the word written to SRAM is the word read from the
//      IO register in the access before; SRAM -> IO, the word written to the
//      IO register is the word read from SRAM before it;
//   R5 the IO accesses go to the configured register, in the configured
//      direction.
`default_nettype none
`ifdef REACH   // reachability run: cover k becomes "never", which must fail
`define REACH_(k, c) if (`REACH == k) assert (!(c));
`else
`define REACH_(k, c) cover (c);
`endif
module dma_check (
    input wire        clk,
    input wire        rst,
    input wire        valid,
    input wire        write,
    input wire [7:0]  addr,
    input wire [31:0] wdata,
    input wire [31:0] bus_rdata,
    input wire        bus_ready,
    input wire [3:0]  rx_avail,
    input wire [3:0]  tx_room,
    input wire        sram_gnt,
    input wire [31:0] sram_rdata
);
  wire [31:0] rdata;
  wire        bus_req, bus_write, sram_req, sram_we;
  wire [11:0] bus_addr, sram_addr;
  wire [31:0] bus_wdata, sram_wdata;
  wire [1:0]  ev;

  pg_dma #(.NUM_WIRES(4)) dut (
      .clk(clk), .rst(rst), .valid(valid), .write(write), .addr(addr), .wdata(wdata), .rdata(rdata),
      .bus_req(bus_req), .bus_write(bus_write), .bus_addr(bus_addr), .bus_wdata(bus_wdata),
      .bus_rdata(bus_rdata), .bus_ready(bus_ready), .rx_avail(rx_avail), .tx_room(tx_room),
      .sram_req(sram_req), .sram_we(sram_we), .sram_addr(sram_addr), .sram_wdata(sram_wdata),
      .sram_gnt(sram_gnt), .sram_rdata(sram_rdata), .ev(ev));

  reg init = 1'b1;
  always @(posedge clk) init <= 1'b0;
  always @(*) if (init) assume (rst);
  always @(*) if (!init) assume (!rst);

  // ---- the checker's view of channel 0's configuration -------------------
  wire        cw   = valid && write;
  wire        ch1  = addr[5];
  wire [2:0]  ra   = addr[4:2];
  reg         on, to_io;
  reg  [11:0] s, e, pos, tl, ioreg;

  function [11:0] adv(input [11:0] p);   // next ring position
    adv = (p + 12'd1 == e) ? s : p + 12'd1;
  endfunction
  // ring distance from a forward to b
  function [11:0] dist(input [11:0] a, input [11:0] b);
    dist = (b >= a) ? b - a : (e - s) - (a - b);
  endfunction

  wire en_wr = cw && !ch1 && ra == 3'd0 && wdata[0];
  // Before enabling: any configuration; enabling needs a sane ring
  always @(*) if (en_wr && !on)
    assume (s < e && e - s >= 12'd2 && pos >= s && pos < e && tl >= s && tl < e && wdata[6:0] == wdata[6:0]);
  // Channel 1 stays off
  always @(*) if (cw && ch1 && ra == 3'd0) assume (!wdata[0]);
  // While channel 0 is on: only TAIL writes, forward and inside the ring
  wire [11:0] ntl  = wdata[13:2];
  wire [11:0] room = !to_io ? dist(tl, pos)                         // words the DMA has written
                   : (pos == tl) ? (e - s) - 12'd1 : dist(tl, pos) - 12'd1;   // free words
  always @(*) if (on && cw && !ch1) begin
    assume (ra == 3'd5);
    assume (ntl >= s && ntl < e);
    assume (dist(tl, ntl) <= room);
  end

  always @(posedge clk) begin
    if (rst) begin
      on <= 1'b0; s <= 0; e <= 0; pos <= 0; tl <= 0; ioreg <= 0; to_io <= 1'b0;
    end else if (cw && !ch1) begin
      case (ra)
        3'd0: begin on <= wdata[0]; to_io <= wdata[1]; end
        3'd1: ioreg <= wdata[11:0];
        3'd2: s     <= wdata[13:2];
        3'd3: e     <= wdata[13:2];
        3'd4: pos   <= wdata[13:2];
        3'd5: tl    <= wdata[13:2];
        default: ;
      endcase
    end
    // a word is done: IO -> SRAM when it is written to SRAM, SRAM -> IO when
    // it is written to the IO register
    if (!rst && on && (to_io ? bus_req && bus_ready : sram_req && sram_gnt)) pos <= adv(pos);
  end

  // ---- data tracking --------------------------------------------------------
  reg        have;          // a word read and not yet delivered
  reg [31:0] word;
  reg        sram_rd_q;     // an SRAM read was granted last cycle
  always @(posedge clk) begin
    if (rst || !on) begin
      have <= 1'b0;
      sram_rd_q <= 1'b0;
    end else begin
      sram_rd_q <= sram_req && sram_gnt && !sram_we;
      if (!to_io && bus_req && bus_ready) begin have <= 1'b1; word <= bus_rdata; end
      if (!to_io && sram_req && sram_gnt) have <= 1'b0;
      if (to_io && sram_rd_q) begin have <= 1'b1; word <= sram_rdata; end
      if (to_io && bus_req && bus_ready) have <= 1'b0;
    end
  end

  always @(*) if (!init && on) begin
    if (sram_req && sram_gnt) begin
      assert (sram_addr >= s && sram_addr < e);                        // R1
      assert (sram_addr == pos);                                       // R2 (SRAM -> IO: read at HEAD)
      if (!to_io) begin
        assert (sram_we && adv(pos) != tl);                            // R3
        assert (have && sram_wdata == word);                           // R4
      end else begin
        assert (!sram_we && pos != tl);                                // R3
      end
    end
    if (bus_req && bus_ready) begin
      assert (bus_addr == ioreg && bus_write == to_io);                // R5
      if (to_io) assert (have && bus_wdata == word);                   // R4
    end
  end
  // Channel 1 is off: it never asks for a port
  always @(*) if (!init && !on) assert (!sram_req && !bus_req);

  // Reachability (formal/*_cover.sby): the checks above are not vacuous
  always @(*) if (!init) begin
    `REACH_(1, on && !to_io && sram_req && sram_gnt && pos == e - 12'd1)   // IO -> SRAM writes the last word of the ring
    `REACH_(2, on && to_io && bus_req && bus_ready && pos == e - 12'd1)     // SRAM -> IO sends the last word of the ring
    `REACH_(3, on && !to_io && sram_req && sram_gnt && adv(adv(pos)) == tl) // one word from full
  end
endmodule
