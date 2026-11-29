#!/usr/bin/env python3
"""Explicit refusal for unadapted legacy motion/control entrypoints."""
import os
import sys

print(os.path.basename(sys.argv[0]) +
      ": legacy motion/control is disabled for P6 RC1; use the reviewed v1 workflow.",
      file=sys.stderr)
raise SystemExit(2)
