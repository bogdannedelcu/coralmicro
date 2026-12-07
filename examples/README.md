# examples

- `sentai_runtime/`: the SentAI firmware (see its own README and `agent/`).
- `http_server/`: the minimal Coral HTTP server example, kept as a reference for the board's web server (not built: it no longer links since EXP-s281, camera buffers overflow m_ncamera).

All other Coral examples were removed on 2026-12-07.  They are kept in the tag `archive/examples-2026-12-07`
(also on GitHub).  To bring one back:

    git checkout archive/examples-2026-12-07 -- examples/<name>

then add `add_subdirectory(<name>)` to `examples/CMakeLists.txt`.
