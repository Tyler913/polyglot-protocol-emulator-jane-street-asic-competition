# Copyright (c) 2026 Tyler Hong
# SPDX-License-Identifier: Apache-2.0
"""Modbus RTU client (sw/examples/modbus_master) against an independent
server model (test/lib/modbus.py): CRC-16, RTU silent intervals and
inter-byte gaps, write single register, read holding registers, and an
exception reply."""

import cocotb

from lib.modbus import ModbusServer
from lib import pinrec
from lib.soc import load, read_shared, start, wait_irq


@cocotb.test()
async def test_modbus_rtu(dut):
    host = await start(dut)
    srv = ModbusServer(dut, tx_uo=1, rx_ui=0, baud=115200, address=0x11,
                       regs={0: 0xBEEF, 1: 0x0001, 2: 0x8000, 3: 0x7FFF, 5: 0})
    srv.start()
    rec = pinrec.record(dut, "modbus_rtu")
    await load(host, "modbus_master")
    await host.ctrl(0x01)
    await wait_irq(dut, 1, timeout=1_500_000)
    srv.stop()
    # Outside judge: sigrok's uart + modbus stack reads every request (TX) and
    # response (RX) with its CRC: write register 5 = 0x1234 (echoed), read 4
    # registers from 0, and a read of 0x100, which the server rejects with
    # exception 2
    regs = [0xBEEF, 0x0001, 0x8000, 0x7FFF]
    w = ["Slave ID: 17", "Function 6: Write Single Register", "Address 0x5 / 30005", "Register Value 0x1234 / 4660",
         "CRC correct"]
    texts = w + w + ["Slave ID: 17", "Function 3: Read Holding Registers", "Start at address 0x0 / 30001",
                     "Read 4 units of data", "CRC correct", "Slave ID: 17", "Function 3: Read Holding Registers",
                     "Byte count: 8"] + [f"{v:#06X} / {v}".replace("0X", "0x") for v in regs] + ["CRC correct"]
    texts += ["Slave ID: 17", "Function 3: Read Holding Registers", "Start at address 0x100 / 30257",
              "Read 1 units of data", "CRC correct", "Slave ID: 17", "Error for function 3: Read Holding Registers",
              "Error 2: Illegal Data Address", "CRC correct"]
    rec.save([{"id": "uart", "rx": "ui0", "tx": "uo1", "baudrate": 115200}, {"id": "modbus"}],
             [{"annotation": "modbus", "texts": texts}], idle={"uo1": 1},
             extra={"allow": ["modbus=sc-error", "modbus=error-indication"]})
    assert not srv.errors, srv.errors
    assert len(srv.requests) == 3, srv.requests
    assert srv.regs[5] == 0x1234
    r = await read_shared(host, 0, 7)
    assert r == [1, 0xBEEF, 0x0001, 0x8000, 0x7FFF, 2, 0x600D0B05], [hex(x) for x in r]
