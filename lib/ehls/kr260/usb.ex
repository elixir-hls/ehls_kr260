defmodule EHLS.KR260.USB do
  @moduledoc """
  The KR260's own USB ports (the processor's) for circuits: a device's bulk IN goes from the controller into a pipeline by
  DMA, and a pipeline's bytes to its bulk OUT, without the CPU.

      defmodule MyApp.Radio do
        use EHLS, blocks: [EHLS.KR260.USB]

        definstance radio do
          usb_bulk_in() |> ...
        end
      end

      {:ok, dev} = EHLS.Nerves.USB.open(0x0BDA, 0x2838)
      :ok = EHLS.Nerves.USB.control_out(dev, 0x40, 0, 0x2148, 0x0110, <<0, 0>>)    # what the device needs, by the CPU
      {:ok, stream} = EHLS.KR260.USB.start(dev, 0x81)
      ...
      :ok = EHLS.KR260.USB.stop(stream)

    * `usb_bulk_in()`: source, the bytes the device sends, one a word, in its order. While the pipeline is full the device
      waits, and nothing is dropped on the way; while the instance is stopped the bytes are dropped.
    * `usb_bulk_out()`: sink, bytes for the device, one a word. They go together: a buffer full, or what has come once its
      first byte has waited `send_after:` and nothing else is on its way. While the device takes nothing, or no stream has
      been started, the pipeline waits. Where one transfer ends and the next begins says nothing to the device.

  Linux sets up the controller, the hubs and the device, and other devices on the same ports go on working. `start/3` has it
  give the endpoints to the circuits, which queue the transfers themselves; it needs `/dev/ehls_usb` in the board's kernel.
  Each of the two blocks has one endpoint at a time, both of one device or of two.

  A stream belongs to the process that started it: it ends with that process, as with `stop/1`, and before the FPGA is
  unloaded.
  """
  @compile {:no_warn_undefined, :hw_kernels}
  @behaviour EHLS.Blocks
  alias EHLS.Nerves.IO, as: Regs

  @gateware "kr260_usb"
  @engines [:bulk_in, :bulk_out]
  @w ~w(transfer_ring transfer_ring_high event_ring event_ring_high buffer buffer_high doorbell interrupter doorbell_value
        interrupter_number event_trbs buffers buffer_size run)a
  @r ~w(error transfers)a

  @impl true
  def soc, do: :litex

  @impl true
  def gateware, do: @gateware

  @impl true
  def blocks, do: %{usb_bulk_in: {:source, 0}, usb_bulk_out: {:sink, 0}}

  @impl true
  def waits, do: [:usb_bulk_in]

  @impl true
  def types, do: %{usb_bulk_in: {nil, :u8}, usb_bulk_out: {:u8, nil}}

  @impl true
  def peripherals, do: []

  @impl true
  def registers do
    both = for e <- @engines, {names, mode} <- [{@w, :w}, {@r, :r}], n <- names, do: {:"#{e}_#{n}", mode}
    Map.new([{:bulk_out_delay, :w} | both])
  end

  @doc """
  Starts the stream of a device's bulk endpoint, `0x81` (IN 1) from the device to `usb_bulk_in()`, `0x01` (OUT 1) from
  `usb_bulk_out()` to the device; or of an IN and an OUT of one interface, `[0x81, 0x01]`. Options:

    * `interface:` (0);
    * `buffers:` (16) and `buffer_size:` (16384, a power of two from 4096 to 65536) of each endpoint, which are what gathers
      while one side takes nothing;
    * `send_after:` (100): microseconds that bytes for the device wait for others, at most while nothing else is on its way;
    * `prepare:`, a function called when the endpoints are taken, just before the first transfer: for a device that sends all the
      time, whose own buffer would have overflowed since it was emptied any earlier. It gives `:ok`, or `{:error, _}`, which
      is then what `start/3` gives.

  `{:error, :ebusy}` when an endpoint, its interface or its circuit is in use, `{:error, :enoent}` without `/dev/ehls_usb`.
  """
  def start(%EHLS.Nerves.USB{} = dev, endpoints, opts \\ []) do
    endpoints = List.wrap(endpoints)

    opts =
      Keyword.validate!(opts, interface: 0, buffers: 16, buffer_size: 16384, send_after: 100, prepare: fn -> :ok end)

    buffers = opts[:buffers]
    if buffers not in 2..128, do: raise(ArgumentError, "buffers: #{inspect(buffers)}, not 2 to 128")
    engines = Enum.map(endpoints, &engine/1)

    if engines == [] or Enum.uniq(engines) != engines,
      do: raise(ArgumentError, "endpoints: an IN, an OUT, or one of each")

    pairs = for {ep, e} <- Enum.zip(endpoints, engines), do: {ep, reg(e, :run)}

    with {:ok, stream, addresses} <-
           Regs.usb_take(dev.bus, dev.device, opts[:interface], pairs, buffers, opts[:buffer_size]) do
      # whatever goes wrong from here on, the endpoints go back
      try do
        for {e, at} <- Enum.zip(engines, addresses), do: set_up(e, at, opts)

        with :ok <- opts[:prepare].(),
             :ok <- Regs.usb_run(stream) do
          {:ok, stream}
        else
          {:error, _} = error ->
            stop(stream)
            error
        end
      catch
        kind, reason ->
          stop(stream)
          :erlang.raise(kind, reason, __STACKTRACE__)
      end
    end
  end

  defp engine(endpoint) when endpoint in 0x81..0x8F, do: :bulk_in
  defp engine(endpoint) when endpoint in 0x01..0x0F, do: :bulk_out

  defp engine(endpoint),
    do: raise(ArgumentError, "endpoint #{inspect(endpoint)}: 0x81 to 0x8F (IN) or 0x01 to 0x0F (OUT)")

  defp set_up(e, at, opts) do
    for name <- ~w(transfer_ring event_ring buffer)a do
      write(e, name, at[name])
      write(e, :"#{name}_high", Bitwise.bsr(at[name], 32))
    end

    for name <- ~w(doorbell interrupter doorbell_value interrupter_number event_trbs)a, do: write(e, name, at[name])
    write(e, :buffers, opts[:buffers])
    write(e, :buffer_size, opts[:buffer_size])
    if e == :bulk_out, do: write(e, :delay, div(opts[:send_after] * EHLS.Nerves.FPGA.map().sys_clk_hz, 1_000_000))
  end

  @doc """
  Ends a stream; its endpoints are Linux's again. Bytes for the device that have not gone yet are dropped. `:ok` also for one
  that has ended.
  """
  defdelegate stop(stream), to: Regs, as: :usb_give_back

  @doc """
  The stream of `usb_bulk_in()` or `usb_bulk_out()` now: whether it is `running`, the `transfers` over since its start, and
  `error`, the controller's completion code (xHCI) of the transfer that ended it, or `nil`: 4 for one the device did not
  answer, 6 for a stall. A device taken away ends it without an error. When it has ended, `stop/1` and `start/3`.
  """
  def status(block \\ :usb_bulk_in) when block in [:usb_bulk_in, :usb_bulk_out] do
    e = if block == :usb_bulk_in, do: :bulk_in, else: :bulk_out
    error = Regs.reg_read(reg(e, :error))
    running = Regs.reg_read(reg(e, :run)) == 1
    %{running: running, transfers: Regs.reg_read(reg(e, :transfers)), error: if(error != 0, do: error)}
  end

  defp write(e, name, value), do: Regs.reg_write(reg(e, name), Bitwise.band(value, 0xFFFFFFFF))
  defp reg(e, name), do: :hw_kernels.reg(:kr260_usb, :"#{e}_#{name}")
end
