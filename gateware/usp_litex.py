"""The device backend for LiteX on Zynq UltraScale+ (hls_litex.add_hls's device): what a pin's options are in Vivado, and what a list's memory is made of."""
from litex.build.generic_platform import Misc


def pin_pull(pull):
    """up, down, none"""
    return [Misc(f"{'PULLUP' if pull == 'up' else 'PULLDOWN'}=TRUE")] if pull in ("up", "down") else []


def pad_constraints(platform, balls, endpoint):
    """A package's pads: drive (mA). The bank's voltage and the termination follow from the I/O standard here."""
    out = []
    if endpoint.get("drive") is not None:
        out.append(Misc(f"DRIVE={endpoint['drive']}"))
    if endpoint.get("diff_termination") == "off":
        out.append(Misc("DIFF_TERM_ADV=TERM_NONE"))
    return out


def list_memory(bits, depth):
    """The memory of a list that is read twice: in UltraRAM (each 4096 x 72 bits) where one takes the place of four block RAMs of 36 Kbit or more."""
    ultra = -(-bits // 72) * -(-depth // 4096)
    return {("ram_style", "ultra")} if bits * depth >= 4 * 36 * 1024 * ultra else set()
