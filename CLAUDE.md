# scan135: notes for coding agents

- Follow the "Design rules" in README.md, in particular "Embedding: bindings, plugins,
  subprojects". Those rules came from downstream users (the Python bindings); do not
  undo them while refactoring, and apply them to new code (new install rules, new line
  inputs, new waits, new value types, new limits).
- Before committing: build and test (`cmake --preset debug && cmake --build --preset debug
  && ctest --preset debug`), and build the `scan135_docs` target, which fails on any
  Doxygen warning.
- User-visible changes go into CHANGELOG.md under "Unreleased" (add the heading if missing).
