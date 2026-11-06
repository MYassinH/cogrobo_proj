#!/usr/bin/env python3
"""Compatibility entrypoint for the current isolated staged-motion fixture."""

from test_staged_flower_motion import main


if __name__ == "__main__":
    raise SystemExit(main())
