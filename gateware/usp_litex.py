"""The device backend for LiteX on Zynq UltraScale+ (hls_litex.add_hls's device): what a pin's options are in Vivado."""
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
