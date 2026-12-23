#!/usr/bin/env python3
"""The bulk engines (gateware/kr260_usb.py) in simulation (Migen), no FPGA, on the bridge to S_AXI_HP0, against a model of the
xHCI controller and of a device that sends a counter, or takes bytes. usage: ELIXIR_HLS=<elixir-hls> test/sim_usb.py [case...]"""
import random
import sys

from sim_hp0_model import ADDRESS_WIDTH, DATA_WIDTH, HP0, NativeToAXI, axi, check
from kr260_usb import BulkIn, BulkOut
from migen import Module, passive, run_simulation

RINGS = [0x8_0000_1000, 0x8_0000_3000]      # the transfer ring's two segments
EVENTS, BUFFER = 0x8_0000_5000, 0x4000_0000
DOORBELL, INTERRUPTER = 0xFE2004F0, 0xFE200480
SEGMENT, EVENT_TRBS, SIZE = 6, 8, 4096      # short rings, to go round them (the last TRB of a segment is a link)


class Controller:
    """Takes the TRBs from the ring once the doorbell has rung, writes the device's bytes into their buffers and an event for each.
    `lengths`: what each transfer brings, then full ones for ever; `codes`: a transfer's completion code when it is no success;
    `strange`: an event of another type goes before that of these transfers. `up`: added to all addresses, for a second one."""
    up = 0

    def __init__(self, words, lengths=(), codes={}, strange=(), pause=(0, 400), seed=1, full=512):
        self.words, self.rand, self.lengths, self.codes, self.strange, self.pause = words, random.Random(seed), list(lengths), codes, strange, pause
        self.sent, self.taken, self.halted, self.full = [], 0, False, full
        rings = [at + self.up for at in RINGS]
        for i, at in enumerate(rings):
            other = rings[1 - i]
            link = [other & 0xFFFFFFFF, other >> 32, 0, 6 << 10 | (2 if i else 0)]
            words.update({at + 16 * (SEGMENT - 1) + 4 * k: w for k, w in enumerate(link)})
            words.update({at + 16 * SEGMENT + 4 * k: 0xBAD for k in range(4)})
        self.at, self.cycle, self.event, self.event_cycle, self.count = rings[0], 1, 0, 1, 0
        self.life = object()     # another after a new start: what was going on ends, as Linux stops the endpoint

    def trb(self, at):
        return [self.words.get(at + 4 * k, 0) for k in range(4)]

    def post(self, status, control):
        events, interrupter = EVENTS + self.up, INTERRUPTER + self.up
        at = events + 16 * self.event
        used = (self.words.get(interrupter + 0x18, 0) & ~0xF) | self.words.get(interrupter + 0x1C, 0) << 32
        ahead = (self.event - ((used or events) - events) // 16) % EVENT_TRBS
        assert ahead < EVENT_TRBS - 1, "the event ring is full: its dequeue pointer does not move"
        self.words.update({at: self.at & 0xFFFFFFFF, at + 4: self.at >> 32, at + 8: status, at + 12: control | self.event_cycle})
        self.event += 1
        if self.event == EVENT_TRBS:
            self.event, self.event_cycle = 0, 1 - self.event_cycle

    def fits(self, asked):
        return asked == SIZE

    def transfer(self, buffer, asked):
        n = self.lengths.pop(0) if self.lengths else self.full
        data = [(self.count + k) & 0xFF for k in range(n)]
        self.count += n
        padded = data + [0xEE] * (SIZE - n)
        self.words.update({buffer + k: int.from_bytes(bytes(padded[k:k + 4]), "little") for k in range(0, SIZE, 4)})
        return n, data

    @passive
    def serve(self):
        while True:
            while self.halted or self.words.get(DOORBELL + self.up) != 3:
                yield
            low, high, status, control = self.trb(self.at)
            if control & 1 != self.cycle:
                self.words[DOORBELL + self.up] = 0
                continue
            kind = control >> 10 & 63
            if kind == 6:
                self.at, self.cycle = low | high << 32, self.cycle ^ (control >> 1 & 1)
                continue
            assert kind == 1 and control & 0x24 == 0x24 and status >> 22 == 1 and self.fits(status & 0x3FFFFF), (kind, hex(control), hex(status))
            buffer = low | high << 32
            assert buffer == BUFFER + self.up + SIZE * (self.taken % self.buffers), hex(buffer)
            life = self.life
            for _ in range(self.rand.randint(*self.pause)):
                yield
            if self.life is not life:
                continue
            n, data = self.transfer(buffer, status & 0x1FFFF)
            if self.taken in self.strange:
                self.post(0, 34 << 10)
            code = self.codes.get(self.taken, 1 if n == status & 0x1FFFF else 13)
            self.post(code << 24 | ((status & 0x1FFFF) - n), 32 << 10)
            self.halted = code not in (1, 13)
            self.sent += [] if self.halted else data
            self.taken += 1
            self.at += 16


class OutController(Controller):
    """The other way: takes the bytes of each transfer; `sizes`: how many each had."""
    def __init__(self, words, **options):
        Controller.__init__(self, words, **options)
        self.sizes = []

    def fits(self, asked):
        return 0 < asked <= SIZE

    def transfer(self, buffer, asked):
        assert all(buffer + k in self.words for k in range(0, asked, 4)), "queued before its bytes were in memory"
        data = b"".join(self.words.pop(buffer + k).to_bytes(4, "little") for k in range(0, asked, 4))
        self.sizes.append(asked)
        return asked, list(data[:asked])


def bench(seed=1, buffers=3, **controller):
    port = axi.AXIInterface(data_width=DATA_WIDTH, address_width=ADDRESS_WIDTH, id_width=6)
    dut = Module()
    dut.submodules.bridge = bridge = NativeToAXI(port)
    dut.submodules.usb = usb = BulkIn(bridge.get_port("read"), bridge.get_port("write"), poll=8)
    words = {}
    c = Controller(words, seed=seed, **controller)
    c.buffers = buffers
    return dut, usb, c, HP0(port, words, seed)


def start(usb, buffers, up=0):
    for name, v in (("transfer_ring", RINGS[0] + up), ("event_ring", EVENTS + up), ("buffer", BUFFER + up)):
        yield getattr(usb, name).storage.eq(v & 0xFFFFFFFF)
        yield getattr(usb, name + "_high").storage.eq(v >> 32)
    for name, v in (("doorbell", DOORBELL + up), ("interrupter", INTERRUPTER + up), ("doorbell_value", 3), ("interrupter_number", 1),
                    ("event_trbs", EVENT_TRBS), ("buffers", buffers), ("buffer_size", SIZE)):
        yield getattr(usb, name).storage.eq(v)
    if hasattr(usb, "taking"):
        yield usb.taking.eq(1)
    yield from write_run(usb, 1)


def write_run(usb, v):
    yield usb.run.wr_data.eq(v)
    yield usb.run.wr_stb.eq(1)
    yield
    yield usb.run.wr_stb.eq(0)
    yield


def stopped(usb, limit=6000):
    for _ in range(limit):
        if not (yield usb.run.rd_data):
            return True
        yield
    return False


def collect(usb, got, n, rand, ready):
    clocks = 0
    while len(got) < n and clocks < 200000:
        yield usb.source.ready.eq(rand.random() < ready)
        yield
        if (yield usb.source.valid) and (yield usb.source.ready):
            got.append((yield usb.source.data))
        clocks += 1
    yield usb.source.ready.eq(0)


def stream(what, n, ready, buffers=3, seed=1, **controller):
    """n bytes from the start, then the stop."""
    dut, usb, c, hp0 = bench(seed, buffers, **controller)
    got = []

    def go():
        yield from start(usb, buffers)
        yield from collect(usb, got, n, random.Random(seed), ready)
        check(f"{what}: {n} bytes, each once and in order", got == [k & 0xFF for k in range(n)], (len(got), c.taken))
        yield from write_run(usb, 0)
        ok = yield from stopped(usb)
        check("  it stops", ok)
        # no access any more
        seen = (yield usb.transfers.status)
        for _ in range(300):
            yield
            assert not (yield hp0.port.ar.valid) and not (yield hp0.port.aw.valid) and not (yield hp0.port.w.valid)
        check("  and makes no access any more", (yield usb.transfers.status) == seen and (yield usb.error.status) == 0, seen)

    run_simulation(dut, [hp0.serve(), c.serve(), go()])


CASES = {
    # round both rings several times
    "rings": lambda: stream("small transfers", 9000, 1.0, full=256),
    "slow": lambda: stream("a slow pipeline", 5000, 0.2, pause=(0, 0), full=300, seed=2),
    "lengths": lambda: stream("lengths of all kinds", 4096 + 1 + 2 + 3 + 513 + 700, 0.8, lengths=[1, 0, 2, 4096, 3, 0, 0, 513], seed=3),
    "other events": lambda: stream("other events between", 4000, 0.9, strange=(0, 2, 3, 7), full=400, seed=4),
    "buffers": lambda: stream("6 buffers, more than a segment holds", 6000, 0.9, buffers=6, full=512, seed=5, pause=(0, 0)),
    "error": lambda: error(),
    "again": lambda: again(),
    "dropped": lambda: dropped(),
    # out: round both rings several times, short transfers
    "out": lambda: out("out, bytes now and then", 1500, [random.Random(11).choice([0, 0, 0, 1, 30, 700]) for _ in range(1500)]),
    "out full": lambda: out("out, a byte a clock", 3 * SIZE + 5, [], pause=(0, 0), delay=6000, full_ones=3),
    "out waits": lambda: out("out, a slow device: the pipeline waits", 3 * SIZE + 100, [], buffers=2, pause=(4000, 6000), full_ones=2),
    "out single": lambda: out("out, single bytes far from each other", 12, [900] * 12, sizes=[1] * 12, pause=(0, 0)),
    "out error": lambda: out_error(),
    "out again": lambda: out_again(),
    "both": lambda: both(),
}


def error():
    """A stall: what came before is handed on, then the code stays until the stop, and nothing is queued."""
    dut, usb, c, hp0 = bench(6, codes={4: 6}, lengths=[100] * 5)
    got = []

    def go():
        yield from start(usb, 3)
        yield from collect(usb, got, 400, random.Random(6), 0.9)
        for _ in range(3000):
            yield
        check("a stall: the bytes before it, then its code", got == [k & 0xFF for k in range(400)] and (yield usb.error.status) == 6)
        check("  running until it is stopped", (yield usb.run.rd_data) == 1)
        yield from write_run(usb, 0)
        check("  and stopped", (yield from stopped(usb)))

    run_simulation(dut, [hp0.serve(), c.serve(), go()])


def again():
    """Stopped in the middle of a buffer nobody takes, then a new start on new rings."""
    dut, usb, c, hp0 = bench(7, full=600)
    got = []

    def go():
        yield from start(usb, 3)
        yield from collect(usb, got, 1000, random.Random(7), 0.9)
        for _ in range(500):
            yield
        yield from write_run(usb, 0)
        check("stopped while the pipeline takes nothing", (yield from stopped(usb)))
        for at in list(c.words):
            del c.words[at]     # (Linux sets the interrupter's registers up again too)
        c.__init__(c.words, seed=8, full=600)
        got.clear()
        yield from start(usb, 3)
        yield from collect(usb, got, 2000, random.Random(8), 0.9)
        check("  started again: from the first byte", got == [k & 0xFF for k in range(2000)], (len(got), got[:4]))

    run_simulation(dut, [hp0.serve(), c.serve(), go()])


def dropped():
    """The pipeline stopped: the engine goes on and drops."""
    dut, usb, c, hp0 = bench(9, full=300)

    def go():
        yield from start(usb, 3)
        yield usb.taking.eq(0)
        for _ in range(30000):
            yield
            assert not (yield usb.source.valid)
        check("the pipeline stopped: the transfers go on", (yield usb.transfers.status) > 5, (yield usb.transfers.status))

    run_simulation(dut, [hp0.serve(), c.serve(), go()])


def out_bench(seed=1, buffers=3, delay=200, **controller):
    port = axi.AXIInterface(data_width=DATA_WIDTH, address_width=ADDRESS_WIDTH, id_width=6)
    dut = Module()
    dut.submodules.bridge = bridge = NativeToAXI(port)
    dut.submodules.usb = usb = BulkOut(bridge.get_port("read"), bridge.get_port("write"), bridge.get_port("write"), poll=8)
    dut.comb += usb.delay.storage.eq(delay)
    words = {}
    c = OutController(words, seed=seed, **controller)
    c.buffers = buffers
    return dut, usb, c, HP0(port, words, seed)


def give(usb, data, gaps=(), limit=60000):
    """The bytes into the engine, `gaps` clocks before each; how many it took."""
    n = 0
    for x, gap in zip(data, list(gaps) + [0] * len(data)):
        for _ in range(gap):
            yield
        yield usb.sink.valid.eq(1)
        yield usb.sink.data.eq(x)
        yield
        while not (yield usb.sink.ready):
            limit -= 1
            if limit == 0:
                yield usb.sink.valid.eq(0)
                return n
            yield
        yield usb.sink.valid.eq(0)
        n += 1
    return n


def until(condition, limit=60000):
    for _ in range(limit):
        if condition():
            return
        yield


def bytes_of(n, seed=0):
    return list(random.Random(seed).randbytes(n))


def out(what, n, gaps, buffers=3, sizes=None, full_ones=0, seed=1, **controller):
    dut, usb, c, hp0 = out_bench(seed, buffers, **controller)
    data = bytes_of(n)

    def go():
        yield from start(usb, buffers)
        yield from give(usb, data, gaps)
        yield from until(lambda: len(c.sent) >= n)
        for _ in range(500):
            yield
        check(f"{what}: {n} bytes, each once and in order", c.sent == data, (len(c.sent), c.sizes[:8]))
        if sizes:
            check("  in transfers of", c.sizes == sizes, c.sizes)
        if full_ones:
            check("  most of them in full buffers", c.sizes.count(SIZE) >= full_ones, c.sizes)
        check("  counted", (yield usb.transfers.status) == len(c.sizes) and (yield usb.error.status) == 0)
        yield from write_run(usb, 0)
        check("  it stops", (yield from stopped(usb)))
        for _ in range(300):
            yield
            assert not (yield hp0.port.ar.valid) and not (yield hp0.port.aw.valid) and not (yield hp0.port.w.valid)

    run_simulation(dut, [hp0.serve(), c.serve(), go()])


def out_error():
    """A stall: the code stays until the stop, and the pipeline waits."""
    dut, usb, c, hp0 = out_bench(12, codes={2: 6}, pause=(0, 0))

    def go():
        yield from start(usb, 3)
        yield from give(usb, bytes_of(10), [1000] * 10, limit=5000)
        check("out, a stall: what went before, then its code", len(c.sent) == 2 and (yield usb.error.status) == 6, len(c.sent))
        check("  running until it is stopped, and takes nothing", (yield usb.run.rd_data) == 1 and not (yield usb.sink.ready))
        yield from write_run(usb, 0)
        check("  and stopped", (yield from stopped(usb)))

    run_simulation(dut, [hp0.serve(), c.serve(), go()])


def out_again():
    """Stopped with bytes in a buffer and transfers on their way, then a new start: none of the old ones."""
    dut, usb, c, hp0 = out_bench(13, pause=(3000, 3000))
    data = bytes_of(1000, 5)

    def go():
        yield from start(usb, 3)
        yield from give(usb, bytes_of(SIZE + 333))
        yield from write_run(usb, 0)
        check("out, stopped with a transfer on its way and a buffer begun", (yield from stopped(usb)))
        c.words.clear()
        c.__init__(c.words, seed=14)
        yield from start(usb, 3)
        yield from give(usb, data)
        yield from until(lambda: len(c.sent) >= len(data))
        check("  started again: only the new bytes", c.sent == data, len(c.sent))

    run_simulation(dut, [hp0.serve(), c.serve(), go()])


def both():
    """In and out at once on one port to the memory, what comes in goes out."""
    port = axi.AXIInterface(data_width=DATA_WIDTH, address_width=ADDRESS_WIDTH, id_width=6)
    dut = Module()
    dut.submodules.bridge = bridge = NativeToAXI(port)
    dut.submodules.i = i = BulkIn(bridge.get_port("read"), bridge.get_port("write"), poll=8)
    dut.submodules.o = o = BulkOut(bridge.get_port("read"), bridge.get_port("write"), bridge.get_port("write"), poll=8)
    dut.comb += [i.source.connect(o.sink), o.delay.storage.eq(100)]
    words = {}

    class Second(OutController):
        up = 0x10_0000

    c, d = Controller(words, seed=20, full=512), Second(words, seed=21)
    c.buffers = d.buffers = 3
    n = 8000

    def go():
        yield from start(o, 3, Second.up)
        yield from start(i, 3)
        yield from until(lambda: len(d.sent) >= n)
        check(f"in and out at once: {n} bytes round", d.sent[:n] == [k & 0xFF for k in range(n)], (len(c.sent), len(d.sent), d.sizes[:6]))
        for usb in (i, o):
            yield from write_run(usb, 0)
        for usb in (i, o):
            check("  stopped", (yield from stopped(usb)))

    run_simulation(dut, [HP0(port, words, 22).serve(), c.serve(), d.serve(), go()])


for name in sys.argv[1:] or CASES:
    CASES[name]()
print("OK")
