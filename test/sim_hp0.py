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
    """The port's other side. `refuse`: addresses answered with an error; `reads`: transactions it has at once at most;
    `ready`: how often it takes what is offered."""
    def __init__(self, port, words, seed, latency=(20, 60), refuse=(), reads=1000, ready=0.7):
        self.reads, self.ready = reads, ready
        self.lengths, self.clocks = [], 0
        self.port, self.words, self.rand, self.latency, self.refuse = port, words, random.Random(seed), latency, refuse
        self.most = 0     # reads on their way at once

    @passive
    def serve(self):
        p, rand = self.port, self.rand
        reads, addresses, data, writes, t = [], [], [], [], 0

        def request(channel):
            fields = (yield channel.size), (yield channel.burst)
            assert fields == (2, 1), fields
            address, words = (yield channel.addr), (yield channel.len) + 1
            assert words <= 16 and address // 4096 == (address + 4 * words - 1) // 4096, (address, words)
            return address, words

        offered = None

        while True:
            for ready in (p.aw.ready, p.w.ready):
                yield ready.eq(rand.random() < self.ready)
            yield p.ar.ready.eq(rand.random() < self.ready and sum(last for _, _, last in reads) < self.reads)
            r, b = bool(reads) and reads[0][0] <= t, bool(writes) and writes[0][0] <= t
            yield p.r.valid.eq(r)
            if r:
                yield p.r.data.eq(self.words.get(reads[0][1], 0))
                yield p.r.resp.eq(2 if reads[0][1] in self.refuse else 0)
                yield p.r.last.eq(reads[0][2])
            self.most = max(self.most, len(reads))
            yield p.b.valid.eq(b)
            if b:
                yield p.b.resp.eq(2 if writes[0][1] in self.refuse else 0)
            yield
            if (yield p.ar.valid):
                address, n = yield from request(p.ar)
                assert offered in (None, (address, n)), "an address changed while it was offered"
                offered = (address, n)
                if (yield p.ar.ready):
                    offered = None
                    at = t + rand.randint(*self.latency)
                    reads += [(at, address + 4 * k, k == n - 1) for k in range(n)]
                    self.lengths.append(n)
            else:
                assert offered is None, "an address withdrawn"
            if (yield p.aw.valid) and (yield p.aw.ready):
                address, n = yield from request(p.aw)
                assert n == 1
                addresses.append(address)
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


def rate(n, size):
    """n inputs of `size` words, taken at once, from a port with 16 reads on their way that answers after 27 clocks (the PS's,
    measured): the words a clock, the transactions' lengths."""
    port = axi.AXIInterface(data_width=DATA_WIDTH, address_width=ADDRESS_WIDTH, id_width=6)
    dut = Module()
    dut.submodules.bridge = bridge = NativeToAXI(port)
    shared = bridge.get_port(mode="read", data_width=32)
    ports = [end_port(shared) for _ in range(n)]
    ins = [CPUIn(p) for p in ports]
    dut.submodules += [SharedPort(shared, ports)] + ins
    got, clocks, bases = [[] for _ in ins], [0], [0x8_0000_0F80 + 0x10_0000 * i for i in range(n)]

    @passive
    def take(i):
        yield ins[i].source.ready.eq(1)
        while True:
            yield
            if (yield ins[i].source.valid):
                got[i].append((yield ins[i].source.data))

    def go():
        for i, base in zip(ins, bases):
            yield from transfer(i, base, size)
        for i in ins:
            while not (yield i.finished.status):
                clocks[0] += 1
                yield

    hp0 = HP0(port, {b + 4 * k: b + k & 0xFFFFFFFF for b in bases for k in range(size)}, 4, latency=(27, 27), reads=16, ready=1)
    run_simulation(dut, [hp0.serve(), go()] + [take(i) for i in range(n)])
    check(f"rate, {n} inputs of {size}: every word, in order", got == [[b + k & 0xFFFFFFFF for k in range(size)] for b in bases])
    return n * size / clocks[0], hp0.lengths


for n in (1, 2):
    words, lengths = rate(n, 1500)
    check("  a word nearly every clock", words > 0.93, f"{words:.2f}, {sum(lengths) / len(lengths):.1f} words a transaction")
words, lengths = rate(1, 5)
check("  a few words go as one, without waiting for more", sum(lengths) == 5 and len(lengths) <= 2, lengths)
print("OK")
