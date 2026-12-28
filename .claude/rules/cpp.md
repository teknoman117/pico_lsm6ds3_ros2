---
paths:
  - "**/*.{cpp,hpp}"
---

# C++ code style

`.clang-format` decides the layout. It is ROS 2's own file, from `ament_clang_format`.

- After changing C++ code, run this in the package's directory: `clang-format -i src/*.?pp test/*.?pp`
- The `clang_format` test fails on any difference. Do not change `.clang-format`, add
  `// clang-format off` or remove the test to make it pass.
- If two versions of clang-format disagree on a line, reword the line (a local variable, for example).

What clang-format does not decide:

- C++17. The code compiles without warnings under `-Wall -Wextra -Wpedantic`.
- Files are `.cpp` and `.hpp`, and start with `// SPDX-License-Identifier: Apache-2.0`.
- Include guards are `FILE_NAME_HPP_`, not `#pragma once`.
- Includes: the file's own header, C and system headers, C++ standard headers, then the rest in
  quotes. Blank line between groups, sorted within.
- Names: `TypeName`, `function_name`, `variable_name`, `member_`, `kConstant`. Members of plain
  structs have no trailing underscore.
- Everything is in the package's namespace; what only one file uses is in an anonymous namespace.
  `using namespace` only in tests, with `// NOLINT(build/namespaces)`.
- Always braces around the body of `if`, `for` and `while`.
- Resources have an owner that frees them (RAII). No raw `new` or `delete`, unless a comment says why.
- Comments are short, and say why, not what.
