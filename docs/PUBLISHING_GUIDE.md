# SSE — Space Syntax Engine (`v1.2.2`) Publishing & Release Guide

> **SSE — Space Syntax Engine (`v1.2.2`)**  
> Author: Napat (Tan) Phasundhiae (ณภัทร ฝาสันเทียะ) | Geospatial & Environmental Analyst  
> Target Platforms: GitHub (`napattan/sse-space-syntax`), Official QGIS Python Plugins Repository (`plugins.qgis.org`), PyPI (`pip install sse-space-syntax`), Zenodo Archive (`GPL-3.0-or-later`)

---

## 📋 Pre-Flight Checklist (`v1.2.2` Verified Green)

Before publishing to any public registry, verify all 5 automated release gates:

- [x] **Rust Core & CLI Verification**: `cargo test --workspace` and `sse-cli.exe benchmark` (`9/9` suites `PASS`).
- [x] **Python & QGIS Engine Unit Tests**: `python -m pytest tests/test_sse_engine.py -v` (including `test_depthmapx_tulip_1024_barnsbury_exact_parity` with `R² = 1.00000000` and `max|Δ| = 0.0000`).
- [x] **QGIS 3.22–4.x (`Qt6 Ready`) Scanner**: `check_qt6.py --qt6-strict` (`100% COMPLIANT`, `qgisMaximumVersion=4.99`).
- [x] **Deterministic Single-Root Zip Packaging**: `package_qgis.py` producing `sse_v1.2.2.zip` (single root `sse/`, `LICENSE`, `NOTICE`, `icon.png` `256×256` RGBA, 5 street network algorithms).
- [x] **Pre-Flight Security & Path Audit**: `audit_engine.py --platform qgis` and `audit_engine.py --platform github` (`0 Blocking`, zero hardcoded machine paths).

---

## 1. 🐙 GitHub Repository Setup, Push & `v1.2.2` Binary Release

Follow these steps to publish the repository and standalone Windows binaries (`sse-desktop.exe`, `sse-cli.exe`, `sse-mcp.exe`) to your GitHub profile (`https://github.com/napattan/sse-space-syntax`):

### Step 1.1: Create Remote Repository on GitHub
1. Open your browser and navigate to: `https://github.com/new` (or use `gh repo create`).
2. Repository name: `sse-space-syntax`
3. Description: `SSE — Space Syntax Engine (v1.2.2): Dual-Engine Native Rust Workstation (sse-desktop.exe / sse-cli.exe / sse-mcp.exe) & QGIS 3.22-4.x (Qt6 Ready) Processing Plugin with Exact UCL depthmapX Tulip-1024 Parity`
4. Visibility: **Public**
5. Do **NOT** initialize with README, `.gitignore`, or license (these already exist locally).

### Step 1.2: Initialize, Commit, Tag `v1.2.2` & Push from Local Directory

Open PowerShell in the `sse-space-syntax` repository root:

```powershell
# Stage all source, documentation, and benchmark plate files
git add .

# Create the v1.2.2 release commit
git commit -m "feat(v1.2.2): release SSE Space Syntax Engine v1.2.2 compliance & front-door update"

# Create annotated v1.2.2 release tag
git tag -a v1.2.2 -m "SSE — Space Syntax Engine v1.2.2 (GPL-3.0-or-later & Exact depthmapX Tulip-1024 Parity)"

# Link remote GitHub origin (if not already linked) and push main + tags
git branch -M main
git remote add origin https://github.com/napattan/sse-space-syntax.git
git push -u origin main --tags
```

### Step 1.3: Publish GitHub Release `v1.2.2` with Standalone Binaries & QGIS Zip
Using GitHub CLI (`gh`) or the GitHub web UI (`https://github.com/napattan/sse-space-syntax/releases/new`):

```powershell
gh release create v1.2.2 `
  sse-desktop.exe `
  sse-cli.exe `
  sse-mcp.exe `
  dist/sse_v1.2.2.zip `
  --title "SSE — Space Syntax Engine v1.2.2 (Rust Workstation + CLI + MCP + QGIS Qt6 Plugin)" `
  --notes "Dual-engine Space Syntax release featuring 100% bit-exact UCL depthmapX v0.8.0 Directed-Segment Tulip-1024 parity (R² = 1.00000000, max|Δ| = 0.0000), 35×–58× multi-core speedup, 5-Step P90 Adaptive Watertight OSM Cleaner, 16-Attribute Hillier Axial Analysis, Analytical 2D Benedikt Isovists, Gibson Ecological Visual Agents, and 9-tool JSON-RPC 2.0 MCP server."
```

---

## 2. 🗺️ Official QGIS Plugin Repository Release (`plugins.qgis.org`)

The 5-algorithm QGIS 3.22–4.x (`Qt5`/`Qt6 Ready`) Street Network Processing plugin is located at `sse/plugins/qgis_plugin/` and packaged into `dist/sse_v1.2.2.zip`.

### Step 2.1: Plugin Archive Structure (`sse/`)
The official QGIS Plugin Repository requires a single-root `.zip` archive (`sse/`) containing:
```text
sse/
├── __init__.py
├── metadata.txt
├── plugin.py
├── provider.py
├── dialog_cleaner.py
├── dialog_scatter.py
├── icon.png
├── LICENSE
├── NOTICE
├── README.md
├── algorithms/
├── core/
└── styles/
```

### Step 2.2: Build & Audit Deterministic Single-Root Release Archive
Run the `/xpublish` packaging and audit scripts from the repository root (`<XPUBLISH_SCRIPTS_DIR>` points to your local `xpublish/scripts` folder):
```powershell
python "<XPUBLISH_SCRIPTS_DIR>/check_qt6.py" "sse/plugins/qgis_plugin" --qt6-strict
python "<XPUBLISH_SCRIPTS_DIR>/package_qgis.py" "sse/plugins/qgis_plugin" --output-dir "dist" --package-name "sse"
python "<XPUBLISH_SCRIPTS_DIR>/audit_engine.py" "sse/plugins/qgis_plugin" --platform qgis
```
This outputs `dist/sse_v1.2.2.zip` (single-root `sse/`), verified against all Qt6, Flake8, Security, and Single-Root gates.

### Step 2.3: Upload to `plugins.qgis.org`
1. Navigate to: [https://plugins.qgis.org/plugins/add/](https://plugins.qgis.org/plugins/add/)
2. Sign in with your OSGeo ID account.
3. Click **Upload a plugin** and select `dist/sse_v1.2.2.zip`.
4. All required fields are automatically populated from `sse/metadata.txt`:
   - **Name**: `SSE — Space Syntax Engine`
   - **Version**: `1.2.2`
   - **Minimum QGIS Version**: `3.22`
   - **Maximum QGIS Version**: `4.99` (Qt6-ready)
   - **Experimental**: `False`
   - **Tracker / Repository**: `https://github.com/napattan/sse-space-syntax`

---

## 3. 🐍 PyPI Package Distribution (`pip install sse-space-syntax`)

Publishing to PyPI allows researchers and practitioners to install the Python API and CLI via `pip install sse-space-syntax[fast]`.

```powershell
# Install build & upload tools
python -m pip install --upgrade build twine

# Build sdist and wheel into dist/ (PEP 639 strict check)
$env:PYTHONWARNINGS="error"; python -m build

# Upload to official PyPI
python -m twine upload dist/sse_space_syntax*
```

---

## 4. 🔌 Out-of-Process CLI IPC Integration (`sse-cli.exe`)

External CAD/Grasshopper tools (such as MIT-licensed host integrations) do **not** link against `RhinoCommon` or bundle a `.gha` binary inside `SSE`. Instead, [`sse/plugins/grasshopper_csharp/SpaceSyntaxComponent.cs`](../sse/plugins/grasshopper_csharp/SpaceSyntaxComponent.cs) provides a thin, zero-`RhinoCommon` C# out-of-process IPC helper that exchanges temporary GeoJSON `FeatureCollection` files with `sse-cli.exe asa`.
