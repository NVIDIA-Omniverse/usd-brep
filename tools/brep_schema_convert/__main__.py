# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""python -m brep_schema_convert --to {new,old} INPUT (OUTPUT | --in-place)"""

import argparse
import sys

from .convert import ConversionError, convert_file


def main(argv=None):
    parser = argparse.ArgumentParser(
        prog="brep_schema_convert", description="Convert B-rep USD files between BrepArray (old) and PrelimBrep (new)."
    )
    parser.add_argument("--to", required=True, choices=("new", "old"), help="schema to convert to")
    parser.add_argument("input", help=".usda or .usdc file to convert")
    parser.add_argument("output", nargs="?", help="file to write; its extension picks the format")
    parser.add_argument("--in-place", action="store_true", help="overwrite the input instead of writing an output")
    args = parser.parse_args(argv)
    if (args.output is None) == (not args.in_place):
        parser.error("give either an output path or --in-place")
    try:
        converted = convert_file(args.input, args.input if args.in_place else args.output, args.to)
    except ConversionError as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    for path in converted:
        print(f"converted {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
