# SSE — Space Syntax Engine (`v1.2.2`) · Standalone Windows Binaries & QGIS Plugin Archive

Pre-compiled **Standalone Native Rust Windows Executables (`.exe`)** and the official **QGIS 3.22–4.x (`Qt6 Ready`) Plugin Archive (`.zip`)** are distributed via **[GitHub Releases (`v1.2.2` / `releases/latest`)](https://github.com/napattan/sse-space-syntax/releases/latest)** rather than committed as binary blobs in Git history.

| Release Asset | Role & Capabilities |
| :--- | :--- |
| **`sse-desktop.exe`** | **Standalone Interactive Space Syntax Workstation GUI (`egui` / `eframe`)** — Zero-dependency desktop application supporting all 5 urban street network algorithms (`5-Step OSM Cleaner`, `Tulip-1024 ASA`, `Origin Step Depth`, `Topological Axial`, `Natural Roads`) **plus** high-speed architectural visibility (`VGA`, `2D Benedikt Isovists`, `60 FPS Gibson Visual Agents`), interactive `Intelligibility / Synergy R²` scatter plots, and live MCP TCP control (`127.0.0.1:9884`). |
| **`sse-cli.exe`** | **Headless Batch Solver & 9-Suite Mathematical Parity Runner** — Command-line engine for batch urban/architectural processing and automated `UCL depthmapX v0.8.0` mathematical parity benchmarks (`R² = 1.00000000`). |
| **`sse-mcp.exe`** | **9-Tool JSON-RPC `2.0` Model Context Protocol (MCP) Server** — Connects AI coding and spatial analysis agents directly to the Rust CSR solvers and the live `sse-desktop.exe` viewport over stdio + TCP (`127.0.0.1:9884`). |
| **`sse_v1.2.2.zip`** | **Official QGIS 3.22–4.x (`Qt5` / `Qt6 Ready`) Street Network Plugin** — Install via **QGIS → Plugins → Manage and Install Plugins → Install from ZIP** (or directly from the official [QGIS Plugin Repository (`plugins.qgis.org/plugins/sse/`)](https://plugins.qgis.org/plugins/sse/)). |

---

## Build From Source (All Platforms)

```bash
# Build native Rust workspace binaries (outputs to target/release/)
cargo build --release --workspace

# Run the 9-suite UCL depthmapX v0.8.0 mathematical parity benchmark
cargo run --release --bin sse-cli -- benchmark

# Launch the standalone desktop workstation GUI
cargo run --release --bin sse-desktop

# Start the 9-tool JSON-RPC 2.0 MCP server (stdio)
cargo run --release --bin sse-mcp
```
