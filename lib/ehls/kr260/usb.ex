defmodule EHLS.KR260.USB do
  @moduledoc """
  The KR260's own USB ports (the processor's) for circuits: a device's bulk IN goes from the controller into a pipeline by
  DMA, without the CPU.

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

  Linux sets up the controller, the hubs and the device, and other devices on the same ports go on working. `start/3` has it
  give the endpoint to the circuit, which queues the transfers itself; it needs `/dev/ehls_usb` in the board's kernel. One
  stream at a time.

  A stream belongs to the processes that hold it: when none is left it ends, as with `stop/1`, and so does it before the
  FPGA is unloaded.
  """
  @compile {:no_warn_undefined, :hw_kernels}
  @behaviour EHLS.Blocks
  alias EHLS.Nerves.IO, as: Regs

  @gateware "kr260_usb"
  @w ~w(transfer_ring transfer_ring_high event_ring event_ring_high buffer buffer_high doorbell interrupter doorbell_value
        interrupter_number event_trbs buffers buffer_size run)a
  @r ~w(error transfers)a

  @impl true
  def soc, do: :litex

  @impl true
  def gateware, do: @gateware

  @impl true
  def blocks, do: %{usb_bulk_in: {:source, 0}}

  @impl true
  def waits, do: [:usb_bulk_in]

  @impl true
  def types, do: %{usb_bulk_in: {nil, :u8}}

  @impl true
  def peripherals, do: []

  @impl true
  def registers, do: Map.new(for(n <- @w, do: {n, :w}) ++ for(n <- @r, do: {n, :r}))

  @doc """
  Starts the stream of a device's bulk IN endpoint (`0x81`: IN 1). Options: `interface:` (0), `buffers:` (16) and
  `buffer_size:` (16384, a power of two from 4096 to 65536), which are what gathers while the pipeline takes nothing;
  `prepare:`, a function called when the endpoint is taken, just before the first transfer: for a device that sends all the
  time, whose own buffer would have overflowed since it was emptied any earlier. It gives `:ok`, or `{:error, _}`, which is
  then what `start/3` gives.

  `{:error, :ebusy}` when the endpoint, its interface or the circuit is in use, `{:error, :enoent}` without `/dev/ehls_usb`.
  """
  def start(%EHLS.Nerves.USB{} = dev, endpoint, opts \\ []) when endpoint in 0x81..0x8F do
    opts = Keyword.validate!(opts, interface: 0, buffers: 16, buffer_size: 16384, prepare: fn -> :ok end)
    buffers = opts[:buffers]
    if buffers not in 2..128, do: raise(ArgumentError, "buffers: #{inspect(buffers)}, not 2 to 128")

    with {:ok, stream, at} <-
           Regs.usb_take(dev.bus, dev.device, opts[:interface], endpoint, buffers, opts[:buffer_size], reg(:run)) do
      # whatever goes wrong from here on, the endpoint goes back
      try do
        for name <- ~w(transfer_ring event_ring buffer)a do
          write(name, at[name])
          write(:"#{name}_high", Bitwise.bsr(at[name], 32))
        end

        for name <- ~w(doorbell interrupter doorbell_value interrupter_number event_trbs)a, do: write(name, at[name])
        write(:buffers, buffers)
        write(:buffer_size, opts[:buffer_size])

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

  @doc "Ends a stream; the endpoint is Linux's again. `:ok` also for one that has ended."
  defdelegate stop(stream), to: Regs, as: :usb_give_back

  @doc """
  The stream now: whether it is `running`, the `transfers` handed on since its start, and `error`, the controller's
  completion code (xHCI) of the transfer that ended it, or `nil`: 4 for one the device did not answer, 6 for a stall. A
  device taken away ends it without an error. When it has ended, `stop/1` and `start/3`.
  """
  def status do
    error = Regs.reg_read(reg(:error))
    running = Regs.reg_read(reg(:run)) == 1
    %{running: running, transfers: Regs.reg_read(reg(:transfers)), error: if(error != 0, do: error)}
  end

  defp write(name, value), do: Regs.reg_write(reg(name), Bitwise.band(value, 0xFFFFFFFF))
  defp reg(name), do: :hw_kernels.reg(:kr260_usb, name)
end
