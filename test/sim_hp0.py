#!/usr/bin/env python3
"""The CPU ends on the bridge to S_AXI_HP0 (gateware/hp0.py) in simulation (Migen), no FPGA, against a model of the port:
address, data and responses each at their own pace, a word in memory only when its response comes.
usage: ELIXIR_HLS=<elixir-hls> test/sim_hp0.py   (with the Python of `mix ehls.setup`)"""
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.environ["ELIXIR_HLS"], "priv", "backend", "litex"))
sys.path.insert(0, os.path.join(HERE, "..", "gateware"))

from litex.soc.interconnect import axi
from migen import Module, passive, run_simulation

from hls_litex_blocks import CPUIn, CPUOut, SharedPort, end_port
from hp0 import ADDRESS_WIDTH, DATA_WIDTH, NativeToAXI


def check(what, cond, info=""):
    print(("ok  " if cond else "FAIL") + f" {what} {info}")
    if not cond:
        sys.exit(1)


class HP0:
    """The port's other side. `refuse`: addresses answered with an error."""
    def __init__(self, port, words, seed, latency=(20, 60), refuse=()):
        self.port, self.words, self.rand, self.latency, self.refuse = port, words, random.Random(seed), latency, refuse
        self.most = 0     # reads on their way at once

    @passive
    def serve(self):
        p, rand = self.port, self.rand
        reads, addresses, data, writes, t = [], [], [], [], 0

        def request(channel):
            fields = (yield channel.len), (yield channel.size), (yield channel.burst)
            assert fields == (0, 2, 1), fields
            return (yield channel.addr)

        while True:
            for ready in (p.ar.ready, p.aw.ready, p.w.ready):
                yield ready.eq(rand.random() < 0.7)
            r, b = bool(reads) and reads[0][0] <= t, bool(writes) and writes[0][0] <= t
            yield p.r.valid.eq(r)
            if r:
                yield p.r.data.eq(self.words.get(reads[0][1], 0))
                yield p.r.resp.eq(2 if reads[0][1] in self.refuse else 0)
                yield p.r.last.eq(1)
            self.most = max(self.most, len(reads))
            yield p.b.valid.eq(b)
            if b:
                yield p.b.resp.eq(2 if writes[0][1] in self.refuse else 0)
            yield
            if (yield p.ar.valid) and (yield p.ar.ready):
                reads.append((t + rand.randint(*self.latency), (yield from request(p.ar))))
            if (yield p.aw.valid) and (yield p.aw.ready):
                addresses.append((yield from request(p.aw)))
            if (yield p.w.valid) and (yield p.w.ready):
                assert (yield p.w.last) and (yield p.w.strb) == 0xF
                data.append((yield p.w.data))
            if r and (yield p.r.ready):
                reads.pop(0)
            if b and (yield p.b.ready):
                _, address, word = writes.pop(0)
                self.words[address] = word
            while addresses and data:
                writes.append((t + rand.randint(*self.latency), addresses.pop(0), data.pop(0)))
            t += 1


def instances(n):
    """n instances that give back what they take, their ends on the bridge as hls_litex puts them."""
    port = axi.AXIInterface(data_width=DATA_WIDTH, address_width=ADDRESS_WIDTH, id_width=6)
    dut = Module()
    dut.submodules.bridge = bridge = NativeToAXI(port)
    ends = {}
    for mode, end in (("read", CPUIn), ("write", CPUOut)):
        shared = bridge.get_port(mode=mode, data_width=32)
        ports = [end_port(shared) for _ in range(n)]
        ends[mode] = [end(p) for p in ports]
        dut.submodules += [SharedPort(shared, ports)] + ends[mode]
    pairs = list(zip(ends["read"], ends["write"]))
    for i, o in pairs:
        dut.comb += i.source.connect(o.sink, omit={"last"})
    return dut, port, bridge, pairs


def transfer(end, base, words):
    yield end._enable.storage.eq(0)
    yield
    yield end._base.storage.eq(base & 0xFFFFFFFF)
    yield end._base_high.storage.eq(base >> 32)
    yield end._length.storage.eq(4 * words)
    yield end._enable.storage.eq(1)
    yield


def finished(end, limit=30000):
    for _ in range(limit):
        if (yield end.finished.status):
            return True
        yield
    return False


def copies(what, bases, sizes, seed):
    """Each instance copies from its base to 1 MiB above it, all at the same time, a transfer after the other."""
    dut, port, bridge, pairs = instances(len(bases))
    words, rand = {}, random.Random(seed)

    def one(i, base):
        din, dout = pairs[i]
        for j, size in enumerate(sizes[i]):
            sent = [rand.getrandbits(32) for _ in range(size)]
            words.update({base + 4 * k: w for k, w in enumerate(sent)})
            to = base + (1 << 20)
            words[to + 4 * size] = 0xA5A5A5A5
            yield from transfer(dout, to, size)
            yield from transfer(din, base, size)
            ok = yield from finished(dout)
            got = [words.get(to + 4 * k) for k in range(size)]     # as finished rises
            check(f"{what}: instance {i}, {size} words from {base:#x}", ok and got == sent and
                  words[to + 4 * size] == 0xA5A5A5A5, (ok, got[:2]))

    hp0 = HP0(port, words, seed)
    run_simulation(dut, [hp0.serve()] + [one(i, b) for i, b in enumerate(bases)])
    check(f"{what}: reads asked for ahead, to the bridge's limit at most", 16 < hp0.most <= bridge.reads, hp0.most)


copies("one", [0x8_0760_0000], [[1, 2, 17, 300]], 1)
# a page below 4 GB and others above it, the same lower 32 bits among them
copies("three", [0x4000_0000, 0x8_4000_0000, 0x8_0760_0000], [[1, 5, 30], [300], [3, 1, 64]], 2)

# an address the port refuses: the transfer ends, the error stays
dut, port, bridge, pairs = instances(1)


def refused():
    din, dout = pairs[0]
    for base, error in ((0x1000, 0), (0x2000, 1), (0x1000, 1)):
        yield from transfer(dout, base, 4)
        yield from transfer(din, 0x4000, 4)
        ok = yield from finished(dout)
        yield
        check(f"refused: to {base:#x}, error {error}", ok and (yield bridge.error.status) == error)


run_simulation(dut, [HP0(port, {}, 3, refuse={0x2008}).serve(), refused()])
print("OK")
