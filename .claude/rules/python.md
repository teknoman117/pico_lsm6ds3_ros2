---
paths:
  - "**/*.py"
---

# Python code style

PEP 8 with ROS 2's line length and quotes. There is no formatter: do not run `black` or another one
over existing files.

- After changing Python code, run this in the package's directory. It must report nothing:
  `python3 -m flake8 --isolated --max-line-length 99 --extend-ignore A003,D,I .`
  ROS 2 images have flake8 with the plugins for it (`ament_flake8`).
- Lines have at most 99 columns. Indent by 4 spaces.
- Single quotes; double quotes for docstrings and for strings that contain a single quote.
- Files start with `# SPDX-License-Identifier: Apache-2.0`, after the `#!` line if there is one.
- Imports: standard library, third party and ROS, then this package. Blank line between groups.
- Names: `ClassName`, `function_name`, `variable_name`, `CONSTANT`, `_private`.
- No type annotations; a docstring gives units and meaning where the name does not.
- Comments are short, and say why, not what.
