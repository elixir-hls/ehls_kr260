"""The block package EHLS.KR260.USB: bulk endpoints of devices on the processor's own USB ports, into pipelines and out of them.

Linux has set up the controller (xHCI) and the device, and gives the endpoint away (/dev/ehls_usb of the board's
kernel): an engine here queues the transfers in the endpoint's ring in memory, rings the controller's doorbell and sees in the
event ring that one is over. All of it goes by S_AXI_HP0, which reaches the controller's registers too."""
from litedram.frontend.dma import LiteDRAMDMAReader, LiteDRAMDMAWriter
from litex.gen import LiteXModule
from litex.soc.interconnect import stream
from litex.soc.interconnect.csr import CSR, CSRStatus, CSRStorage
from migen import FSM, Array, Cat, Constant, If, Mux, NextState, NextValue, Signal

LINK, TRANSFER_EVENT, NORMAL = 6, 32, 1            # types of a TRB (xHCI 1.2, table 6-91)
SUCCESS, SHORT_PACKET = 1, 13                      # completion codes
ON_COMPLETION, ON_SHORT = 1 << 5, 1 << 2           # an event at the end, also when the device sends less
HANDLER_BUSY = 1 << 3                              # in the event ring's dequeue pointer: written 1 clears it
POLL = 64                                          # clocks between two looks at the event ring
BUFFERS = 9                                        # bits of a number of buffers


class Engine(LiteXModule):
    """An endpoint's rings, for BulkIn and BulkOut. `read`, `write`: native ports of the bridge (hp0.NativeToAXI). A TRB is four
    words, a ring's segment a page of memory; the CPU's registers are Linux's answers as they are (ehls_usb.h), written while it
    does not run.

    The transfers are the buffers, one after the other. A subclass calls `rings` with the length of the next one and the
    state that comes after an event, which leaves `ended`; from its states it goes to RING to queue one, `next_buffer(new)`
    being done there, and to POLL to wait for an event."""
    def __init__(self, read, write, poll):
        def setting(name, bits, text):
            r = CSRStorage(bits, name=name, description=text)
            setattr(self, name, r)
            return r.storage

        high = read.address_width + 2 - 32
        address = lambda name, text: Cat(setting(name, 32, text), setting(f"{name}_high", high, "Its bits 32 up."))[2:]
        self.transfers_at = address("transfer_ring", "The transfer ring's first TRB.")
        self.events_at = address("event_ring", "The event ring.")
        self.buffer_at = address("buffer", "The buffers, one after the other.")
        self.bell = setting("doorbell", 32, "The controller's doorbell register for the device.")
        self.ir = setting("interrupter", 32, "The registers of the event ring's interrupter.")
        self.bell_value = setting("doorbell_value", 32, "What to write to the doorbell.")
        self.target = setting("interrupter_number", 10, "The transfers' interrupter.")
        self.trbs = setting("event_trbs", 16, "TRBs of the event ring.")
        self.count = setting("buffers", BUFFERS, "How many buffers, 2 at least.")
        self.size = setting("buffer_size", 17, "Bytes of one, a power of two, 4 KiB to 64 KiB.")
        # written 1: start, 0: stop; read: 1 until the engine has stopped and makes no access any more
        self.run = CSR(1, name="run")
        self.error = CSRStatus(8, description="The controller's completion code of the transfer that ended the stream; 0: none.")
        self.transfers = CSRStatus(32, description="Transfers over since the start.")

        self.reader = LiteDRAMDMAReader(read, fifo_depth=getattr(read, "reads", 16))
        self.asked = Signal()
        # writing: one word, over when it is in memory (or the controller has it)
        self.w_address, self.w_data, self.w_go, self.written = Signal(write.address_width), Signal(32), Signal(), write.written
        w_cmd, w_word = Signal(), Signal()
        self.comb += [
            write.cmd.valid.eq(w_cmd), write.cmd.we.eq(1), write.cmd.addr.eq(self.w_address), write.cmd.last.eq(1),
            write.wdata.valid.eq(w_word), write.wdata.data.eq(self.w_data), write.wdata.we.eq(0xF),
        ]
        self.sync += [
            If(write.cmd.ready, w_cmd.eq(0)), If(write.wdata.ready, w_word.eq(0)),
            If(self.w_go, w_cmd.eq(1), w_word.eq(1)),
        ]

        self.new = Signal(BUFFERS)              # the next buffer to queue
        self.started, self.stopping = Signal(), Signal()
        self.ended = Signal()                   # the event was a transfer's
        self.left_over = Signal(17)             # the bytes it did not move
        self.fsm = fsm = FSM(reset_state="IDLE")
        self.poll = poll
        self.sync += If(fsm.ongoing("IDLE"), self.stopping.eq(0)).Elif(self.run.wr_stb & ~self.run.wr_data, self.stopping.eq(1))
        self.comb += [self.run.rd_data.eq(~fsm.ongoing("IDLE")), self.started.eq(fsm.ongoing("IDLE") & self.run.wr_stb & self.run.wr_data)]

    def first_word(self, n):
        return self.buffer_at + (n * self.size)[2:]     # (size is a power of two: Vivado makes a DSP or less of it)

    def next_buffer(self, n):
        return If(n == self.count - 1, NextValue(n, 0)).Else(NextValue(n, n + 1))

    def get(self, state, at, then, *got):
        """A state that reads the word at `at`."""
        reader, word = self.reader, self.reader.source
        self.fsm.act(state,
            reader.sink.address.eq(at), reader.sink.valid.eq(~self.asked),
            If(reader.sink.valid & reader.sink.ready, NextValue(self.asked, 1)),
            word.ready.eq(1),
            If(word.valid, NextValue(self.asked, 0), *got, NextState(then)))

    def put(self, state, at, value, then, *done):
        """Two states that write a word and wait until it is there."""
        self.fsm.act(state, self.w_go.eq(1), NextValue(self.w_address, at), NextValue(self.w_data, value), NextState(state + "-WAIT"))
        self.fsm.act(state + "-WAIT", If(self.written, *done, NextState(then)))

    def rings(self, length, first, queued, over, polling=()):
        """`length`: of the next buffer to queue; the states `first` after the start, `queued` after a buffer is in the ring, `over`
        after an event; `polling`: what POLL does unless it stops or looks."""
        fsm, get, put, word = self.fsm, self.get, self.put, self.reader.source
        segment, index, cycle = Signal.like(self.transfers_at), Signal(8), Signal()       # the next free TRB
        event, event_cycle = Signal(16), Signal()                                         # the next event
        control, link, link_high, wait = Signal(32), Signal(32), Signal(32), Signal(max=self.poll)
        trb = Cat(Constant(0, 2), index) + segment
        pointer = Signal(64)
        self.comb += pointer.eq(Cat(Constant(0, 2), self.first_word(self.new)))

        fsm.act("IDLE",
            If(self.started,
                NextValue(segment, self.transfers_at), NextValue(index, 0), NextValue(cycle, 1),
                NextValue(event, 0), NextValue(event_cycle, 1), NextValue(self.new, 0),
                NextValue(self.error.status, 0), NextValue(self.transfers.status, 0),
                NextState(first)))

        # a buffer into the ring; a link leads to the ring's next segment, and to the other cycle bit at its end
        get("RING", trb + 3, "RING-IS", NextValue(control, word.data))
        fsm.act("RING-IS", If(control[10:16] == LINK, NextState("LINK-LOW")).Else(NextState("QUEUE-LOW")))
        get("LINK-LOW", trb, "LINK-HIGH", NextValue(link, word.data))
        get("LINK-HIGH", trb + 1, "LINK-PASS", NextValue(link_high, word.data))
        put("LINK-PASS", trb + 3, Cat(cycle, control[1:]), "RING",
            NextValue(segment, Cat(link, link_high)[2:]), NextValue(index, 0), If(control[1], NextValue(cycle, ~cycle)))
        put("QUEUE-LOW", trb, pointer[:32], "QUEUE-HIGH")
        put("QUEUE-HIGH", trb + 1, pointer[32:], "QUEUE-STATUS")
        put("QUEUE-STATUS", trb + 2, Cat(length, Constant(0, 22 - len(length)), self.target), "QUEUE-CONTROL")
        # the cycle bit last: the TRB is the controller's from then on
        put("QUEUE-CONTROL", trb + 3, Cat(cycle, Constant((ON_COMPLETION | ON_SHORT | NORMAL << 10) >> 1, 31)), queued,
            NextValue(index, index + 1), self.next_buffer(self.new))
        put("DOORBELL", self.bell[2:], self.bell_value, "POLL", NextValue(wait, 0))

        # the oldest event
        at_event = Cat(Constant(0, 2), event) + self.events_at
        fsm.act("POLL",
            NextValue(wait, wait + 1),
            If(self.stopping, NextState("STOP"))
            .Elif(wait == self.poll - 1, NextValue(wait, 0), NextState("EVENT"))
            .Else(*polling))
        get("EVENT", at_event + 3, "EVENT-IS", NextValue(control, word.data))
        fsm.act("EVENT-IS", If(control[0] == event_cycle, NextState("EVENT-STATUS")).Else(NextState("POLL")))
        code = word.data[24:]
        get("EVENT-STATUS", at_event + 2, "EVENT-TAKEN",
            NextValue(self.ended, 0),
            If(control[10:16] == TRANSFER_EVENT,
                If((code == SUCCESS) | (code == SHORT_PACKET), NextValue(self.ended, 1), NextValue(self.left_over, word.data[:17]),
                ).Else(NextValue(self.error.status, code))),
            If(event == self.trbs - 1, NextValue(event, 0), NextValue(event_cycle, ~event_cycle)).Else(NextValue(event, event + 1)))
        put("EVENT-TAKEN", self.ir[2:] + 6, Cat(Constant(HANDLER_BUSY, 4), at_event[2:30]), "EVENT-TAKEN-HIGH")
        put("EVENT-TAKEN-HIGH", self.ir[2:] + 7, at_event[30:], over)
        # nothing more comes of this endpoint: the software takes it back
        fsm.act("FAILED", If(self.stopping, NextState("STOP")))


class BulkIn(Engine):
    """`source`: the device's bytes; without `taking` they are dropped. A buffer is queued again only once the pipeline has taken
    all of it, so a slow one makes the device wait and nothing is dropped."""
    def __init__(self, read, write, poll=POLL):
        Engine.__init__(self, read, write, poll)
        self.source = source = stream.Endpoint([("data", 8)])
        self.taking = Signal()
        fsm, reader, word = self.fsm, self.reader, self.reader.source
        filling, old = Signal(BUFFERS), Signal(BUFFERS)              # buffers to queue, the oldest queued
        words, left, lane = Signal(15), Signal(17), Signal(2)        # of the buffer handed on: words to ask for, bytes to give
        fetch = Signal.like(self.buffer_at)

        self.rings(self.size, first="RING", queued="QUEUED", over="OVER")
        fsm.act("IDLE", NextValue(filling, self.count), NextValue(old, 0))
        fsm.act("QUEUED",
            NextValue(filling, filling - 1),
            If(filling != 1, NextState("RING")).Else(NextState("DOORBELL")))
        fsm.act("STOP", NextState("IDLE"))
        got = Mux(self.ended, self.size - self.left_over, 0)
        fsm.act("OVER",
            NextValue(left, got), NextValue(words, (got + 3)[2:]), NextValue(fetch, self.first_word(old)), NextValue(lane, 0),
            NextState("HAND-ON"))
        # its bytes; a stop drops what the pipeline has not taken
        fsm.act("HAND-ON",
            reader.sink.address.eq(fetch), reader.sink.valid.eq(words != 0),
            If(reader.sink.valid & reader.sink.ready, NextValue(fetch, fetch + 1), NextValue(words, words - 1)),
            source.valid.eq(word.valid & (left != 0) & self.taking & ~self.stopping),
            If(word.valid & (left != 0) & (source.ready | ~self.taking | self.stopping),
                NextValue(left, left - 1), NextValue(lane, lane + 1),
                word.ready.eq((lane == 3) | (left == 1))),
            If(left == 0,
                If(self.error.status != 0, NextState("FAILED"))
                .Elif(self.ended, NextValue(filling, 1), self.next_buffer(old),
                      NextValue(self.transfers.status, self.transfers.status + 1), NextState("RING"))
                .Else(NextState("POLL"))))
        self.comb += source.data.eq(Array(word.data[8 * i:8 * i + 8] for i in range(4))[lane])


class BulkOut(Engine):
    """`sink`: bytes for the device. They gather in a buffer, which goes once it is full, or once its first byte is `delay` clocks old
    and the controller has nothing else to send: single bytes do not wait for others, and a steady stream makes long transfers.
    While all buffers are on their way the pipeline waits, and so it does while the engine does not run.
    `fill`: a second native port to write, for the bytes."""
    def __init__(self, read, write, fill, poll=POLL):
        Engine.__init__(self, read, write, poll)
        self.sink = sink = stream.Endpoint([("data", 8)])
        self.delay = CSRStorage(32, description="Clocks from a buffer's first byte until it goes, though not full.")
        fsm = self.fsm

        self.writer = writer = LiteDRAMDMAWriter(fill, fifo_depth=16)
        under_way = Signal(max=getattr(fill, "writes", 64) + 64)     # words not in memory yet
        self.sync += under_way.eq(under_way + (writer.sink.valid & writer.sink.ready) - fill.written)

        # filling: independent of the rings
        filled, base = Signal(BUFFERS), Signal.like(self.buffer_at)       # the buffer filled now, its first word
        free = Signal(BUFFERS)                                            # buffers not queued, that one included
        bytes_in, age = Signal(17), Signal(32)
        gathered, word_full, closing = Signal(32), Signal(), Signal()
        ready, length, taken, done = Signal(), Signal(17), Signal(), Signal()     # a buffer for the ring
        lane, full, old = bytes_in[:2], bytes_in == self.size, Signal()
        running = Signal()
        queued = Signal(BUFFERS)
        self.comb += [
            running.eq(~fsm.ongoing("IDLE") & ~self.stopping & (self.error.status == 0)),
            old.eq((bytes_in != 0) & (age >= self.delay.storage) & (queued == 0) & ~ready),
            # (a word gathered goes on in the clock the next byte comes, or on closing)
            sink.ready.eq(running & (free != 0) & ~closing & ~full & (~word_full | writer.sink.ready)),
            writer.sink.valid.eq(word_full), writer.sink.data.eq(gathered),
        ]
        at_word = Signal.like(self.buffer_at)
        self.comb += writer.sink.address.eq(at_word)
        self.sync += [
            If(word_full & writer.sink.ready, word_full.eq(0), at_word.eq(at_word + 1)),
            If(sink.valid & sink.ready,
                Array(gathered[8 * i:8 * i + 8] for i in range(4))[lane].eq(sink.data),
                bytes_in.eq(bytes_in + 1),
                If(lane == 3, word_full.eq(1))),
            If(bytes_in == 0, age.eq(0)).Elif(age < self.delay.storage, age.eq(age + 1)),
            # closing: the word begun, then all of them in memory, then the ring's turn
            If(running & ~closing & ~(sink.valid & sink.ready) & (full | old),
                closing.eq(1), If((lane != 0) & ~word_full, word_full.eq(1))),
            If(closing & ~word_full & (under_way == 0) & ~ready,
                ready.eq(1), length.eq(bytes_in), closing.eq(0), bytes_in.eq(0),
                If(filled == self.count - 1, filled.eq(0), at_word.eq(self.buffer_at)).Else(
                    filled.eq(filled + 1), at_word.eq(self.first_word(filled + 1)))),
            If(taken, ready.eq(0)),
            free.eq(free - (closing & ~word_full & (under_way == 0) & ~ready) + done),
            queued.eq(queued + taken - done),
            If(self.started, ready.eq(0), closing.eq(0), word_full.eq(0), bytes_in.eq(0), filled.eq(0), at_word.eq(self.buffer_at),
                free.eq(self.count), queued.eq(0)),
        ]

        self.rings(length, first="POLL", queued="QUEUED", over="OVER", polling=[If(ready, NextState("RING"))])
        fsm.act("QUEUED", taken.eq(1), NextState("DOORBELL"))
        fsm.act("OVER",
            If(self.error.status != 0, NextState("FAILED"))
            .Else(If(self.ended, done.eq(1), NextValue(self.transfers.status, self.transfers.status + 1)), NextState("POLL")))
        # what has not gone yet is dropped
        fsm.act("STOP", If(~word_full & (under_way == 0), NextState("IDLE")))


class Source(LiteXModule):
    """usb_bulk_in(): the engine's bytes, one a word, in the pipeline that asks for them; while it is stopped they are dropped."""
    def __init__(self, soc, enable):
        self.source_width = 8
        self.source = stream.Endpoint([("data", 32)])
        engine = soc.kr260_usb.bulk_in
        self.comb += [engine.source.connect(self.source), engine.taking.eq(enable)]


class Sink(LiteXModule):
    """usb_bulk_out(): the pipeline's bytes to the engine; the low 8 bits of a word."""
    def __init__(self, soc, enable):
        self.sink = stream.Endpoint([("data", 32)])
        self.comb += self.sink.connect(soc.kr260_usb.bulk_out.sink)


class USB(LiteXModule):
    """Both engines, each with ports of its own."""
    def __init__(self, get_port):
        self.bulk_in = BulkIn(get_port(mode="read"), get_port(mode="write"))
        self.bulk_out = BulkOut(get_port(mode="read"), get_port(mode="write"), get_port(mode="write"))


BLOCKS = {"usb_bulk_in": Source, "usb_bulk_out": Sink}


def add_to_soc(soc):
    soc.kr260_usb = USB(soc.sdram.crossbar.get_port)
