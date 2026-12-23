# VEGAPILOT Phase 7.2.1 — Toolchain Installation Report

**Status:** **`BLOCKED`** *(automated download gated by Cloudflare anti-bot challenge on `gitlab.com`)*  
**Branch:** `feature/phase7-2-1-vega-toolchain`  
**Baseline:** `02c25a0fda09f4aff873a8dc26cd4e5eab7cd53e` (`feature/phase7-2-hardware-dependency-resolution`)

## Host Environment Verified

- **OS:** Microsoft Windows 10 Home Single Language `10.0.19045` (`64-bit`)
- **PowerShell:** `5.1.19041.6456`
- **Free Disk Space (`C:`):** `57.88 GB`
- **Python:** `3.11.9`
- **WSL:** `C:\Windows\system32\wsl.exe` present (not used to bypass download gate)

## Download Block Evidence

`Invoke-WebRequest` against the verified `package_vega_index.json` archive URL for `riscv32-vega-elf-gcc` v002 (`https://gitlab.com/riscv-vega/vega-tools-windows/-/archive/e52770bd29e9d63e4fb36428c9c10208db8d6347/vega-tools-windows-e52770bd29e9d63e4fb36428c9c10208db8d6347.tar.bz2`) returned a **Cloudflare managed JavaScript/cookie challenge (`__cf_chl_opt`)**. Per safety guidelines, no bypass was attempted and no archive was saved or extracted.

## Reproducible Manual Installation Steps

1. In a standard browser, download `vega-tools-windows-e52770bd29e9d63e4fb36428c9c10208db8d6347.tar.bz2` (or install **VEGA ARIES Boards** via Arduino IDE Boards Manager using `https://gitlab.com/riscv-vega/vega-arduino/-/raw/main/package_vega_index.json`).
2. Verify checksum in PowerShell:
   ```powershell
   Get-FileHash -Algorithm SHA256 .\vega-tools-windows-e52770bd29e9d63e4fb36428c9c10208db8d6347.tar.bz2
   ```
   Expected: `2ACAEAAE1BEE30B799F8DE93FC7F220006F7D3E2783E8A14B4DEE1A1EF3BA8A3`.
3. Extract into an isolated directory outside the repository (never into `firmware/`).
4. Optionally download and SHA-256 verify `vegaxmodem` v002 (`7d43434d3db048953f6464fc885d577dc909d2f45763b166e9741292e69f76a1`) and `vegaflasher` v002 (`67a91574591e1ed6b8639202f976e7b08c7dd4392ae6836c33bb4c8807fcf88b`).
5. Re-run Phase 7.2.1 Work Packages C–E (`--version`, `-dumpmachine`, standalone C99 `.elf`, isolated CMake cross-build).
