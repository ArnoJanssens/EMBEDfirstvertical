#!/usr/bin/env python3
"""Generate a shared twiddle ROM for a forward radix-2 DIT FFT."""

import argparse
import math
from pathlib import Path


def generate_twiddles(n_point: int, width: int, output_path: Path) -> None:
    """Write W_N^0 through W_N^(N/2-1), with real above imaginary."""
    if n_point < 2 or (n_point & (n_point - 1)) != 0:
        raise ValueError("FFT size must be a power of two and at least 2.")
    if not 2 <= width <= 32:
        raise ValueError("Coefficient width must be between 2 and 32 bits.")

    # Match the FFT prototype: scale by 32767 for 16-bit Q1.15.
    scale = (1 << (width - 1)) - 1
    mask = (1 << width) - 1
    hex_digits = (2 * width + 3) // 4

    with output_path.open("w", encoding="ascii", newline="\n") as mem_file:
        for index in range(n_point // 2):
            angle = 2 * math.pi * index / n_point
            real = round(scale * math.cos(angle))
            imag = round(-scale * math.sin(angle))

            packed = ((real & mask) << width) | (imag & mask)
            mem_file.write(f"{packed:0{hex_digits}X}\n")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("n_point", type=int, help="FFT size, a power of two")
    parser.add_argument("--width", type=int, default=16, help="Bits per component (default: 16)")
    parser.add_argument("-o", "--output", type=Path, help="Output path (default: hdl/twiddle_<N>.mem)")
    args = parser.parse_args()
    output_path = args.output or Path(f"hdl/twiddle_{args.n_point}.mem")

    try:
        generate_twiddles(args.n_point, args.width, output_path)
    except (ValueError, OSError) as error:
        parser.exit(1, f"error: {error}\n")

    print(f"Wrote {args.n_point // 2} entries to {output_path}.")


if __name__ == "__main__":
    main()
