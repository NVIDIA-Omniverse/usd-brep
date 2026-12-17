# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Strip trailing whitespace from each line of the given files and end them with one LF.

prebuild and tools/CI/check_schema_regen.py run this on the plugInfo.json usdGenSchema writes:
it puts ", " between items, which leaves a space at the end of most lines, and the repository's
.editorconfig trims trailing whitespace. Only use it on files where a line-end space is never
data, as in JSON, where strings cannot span lines; the doc strings in generatedSchema.usda can.

    python trim_trailing_whitespace.py <file> [<file> ...]
"""

import sys
from pathlib import Path


def main(paths):
    for path in map(Path, paths):
        text = path.read_text(encoding="utf-8")
        trimmed = "\n".join(line.rstrip() for line in text.splitlines()) + "\n"
        if trimmed != text:
            path.write_text(trimmed, encoding="utf-8", newline="\n")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
