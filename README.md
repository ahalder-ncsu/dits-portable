# DITS · Portable Distribution

Self-sufficient cross-platform distribution of **DITS (Digital Twin Simulator)** for **Windows (Native + WSL2)**, **Linux**, and **macOS**.
Copy this entire `dits-portable` folder to any machine, install the prerequisites below once, and run `python -m dits` directly from inside `dits-portable/` (no monorepo checkout required).

---

## 1. Windows Setup (Native + WSL2 for PX4 Firmware)

DITS runs **natively on Windows** for all simulation stages (1A/1B, 2A/2B), Stage 3 native C++ parity (with CMake + C++ compiler), Stage 4A/4B Pixhawk PIL over `COM*` serial ports, USB-C `.ulg` log downloads, and Stage 5 QGC MAVLink tandem flight.

Because PX4-Autopilot `v1.18.0` (NuttX + SITL) requires a POSIX build environment, **WSL2 (Ubuntu)** is used on Windows when you want to build PX4 SITL or `.px4` FMU firmware.

### A. Native Windows (PowerShell)

1. **Install Python 3.11, Git, CMake, and C++ Build Tools:**
   ```powershell
   winget install Python.Python.3.11
   winget install Git.Git
   winget install Kitware.CMake
   # Required for Stage 3 native C++ library (ae352_native.dll):
   winget install Microsoft.VisualStudio.2022.BuildTools --override "--quiet --wait --add Microsoft.VisualStudio.Workload.VCTools --includeRecommended"
   # Windows 10 only (already included on Windows 11) for native pywebview window:
   winget install Microsoft.EdgeWebView2Runtime
   ```
   *(Restart PowerShell after installing so `python`, `git`, and `cmake` are on `PATH`.)*

2. **Create `.venv`, install Python dependencies, and launch DITS:**
   ```powershell
   cd path\to\dits-portable
   python -m venv .venv
   .\.venv\Scripts\Activate.ps1
   python -m pip install --upgrade pip
   pip install -r requirements.txt

   # Launch DITS (native window) or headless browser mode:
   python -m dits
   python -m dits --headless --port 8770
   ```
   *(Optional: if you want to use Windows `COM*` ports from inside WSL2 instead of running DITS natively on Windows, install `pyserial` in your Windows Python too: `pip install pyserial`.)*

### B. WSL2 (Ubuntu) on Windows — Full PX4 SITL & `.px4` Firmware Builds

1. **Install WSL2 with Ubuntu (PowerShell as Administrator):**
   ```powershell
   wsl --install -d Ubuntu
   ```
   Reboot if prompted, open **Ubuntu**, and create your Linux username/password.

2. **Inside WSL2 Ubuntu, install system, C++, ARM GCC, and PX4 build dependencies:**
   ```bash
   sudo apt update && sudo apt install -y \
     git cmake ninja-build make gcc g++ python3 python3-venv python3-pip \
     gcc-arm-none-eabi binutils-arm-none-eabi libnewlib-arm-none-eabi \
     genromfs flex bison gperf libncurses-dev xxd zip unzip curl \
     pkg-config libtool automake autoconf ccache xz-utils

   # Verify GNU Arm newlib specs are present (required by PX4 NuttX):
   arm-none-eabi-g++ -print-file-name=nosys.specs
   arm-none-eabi-g++ -print-file-name=nano.specs
   ```

3. **Inside WSL2 Ubuntu, set up Python & DITS:**
   ```bash
   cd /mnt/c/path/to/dits-portable   # or copy dits-portable into ~/dits-portable for faster builds
   python3 -m venv .venv-wsl
   source .venv-wsl/bin/activate
   python -m pip install --upgrade pip
   pip install -r requirements.txt

   # Build host ae352_native library and clone PX4-Autopilot v1.18.0 (~/.cache/dits/PX4-Autopilot):
   python -m dits setup
   ```

4. **Launch DITS from WSL2 (browser opens on Windows at `http://127.0.0.1:8770/`):**
   ```bash
   python -m dits --headless --port 8770
   ```
   - **Windows COM ports from WSL2:** DITS automatically bridges `COM11` etc. to Windows `python.exe` (`pyserial` must be installed in Windows Python; set `AE352_WIN_PYTHON=/mnt/c/.../python.exe` if not on Windows `PATH`), **or** build `.px4` firmware in WSL2 and run `python -m dits` natively on Windows pointing to the built `.px4` file.
   - **Optional USB passthrough to WSL2 (`usbipd-win`):** In Windows PowerShell (`winget install dorssel.usbipd-win`), use `usbipd list` and `usbipd attach --wsl --busid <BUSID>` to pass Pixhawk USB-C or FTDI adapters directly into WSL2 `/dev/ttyACM*` / `/dev/ttyUSB*`.

---

## 2. Linux (Ubuntu / Debian) Setup

1. **Install system, C++, ARM GCC, PX4, and optional WebView packages:**
   ```bash
   sudo apt update && sudo apt install -y \
     git cmake ninja-build build-essential python3 python3-venv python3-pip python3-dev \
     gcc-arm-none-eabi binutils-arm-none-eabi libnewlib-arm-none-eabi \
     genromfs flex bison gperf libncurses-dev xxd zip unzip curl \
     pkg-config libtool automake autoconf ccache xz-utils

   # Optional: native desktop window dependencies for pywebview (GTK/WebKit):
   sudo apt install -y python3-gi gir1.2-webkit2-4.1 libgirepository1.0-dev libcairo2-dev

   # Allow serial/USB access for FTDI (TELEM2) and Pixhawk USB-C without sudo:
   sudo usermod -aG dialout "$USER"
   # Log out and back in for the dialout group to take effect.

   # Verify GNU Arm newlib specs:
   arm-none-eabi-g++ -print-file-name=nosys.specs
   arm-none-eabi-g++ -print-file-name=nano.specs
   ```

2. **Create `.venv`, install Python dependencies, and run setup:**
   ```bash
   cd path/to/dits-portable
   python3 -m venv .venv
   source .venv/bin/activate
   python -m pip install --upgrade pip
   pip install -r requirements.txt

   # Prepare native C++ controller & PX4-Autopilot v1.18.0:
   python -m dits setup
   ```

3. **Launch DITS:**
   ```bash
   python -m dits
   # Or headless browser mode (if GTK/WebKit is not installed):
   python -m dits --headless --port 8770
   ```

---

## 3. macOS Setup

1. **Install Xcode Command Line Tools, Python 3.11, CMake, Ninja, and GNU Arm Embedded:**
   ```bash
   xcode-select --install
   brew install python@3.11 cmake ninja
   brew install --cask gcc-arm-embedded

   # Verify GNU Arm newlib specs:
   arm-none-eabi-g++ -print-file-name=nosys.specs
   arm-none-eabi-g++ -print-file-name=nano.specs
   ```

2. **Create `.venv`, install Python dependencies, and run setup:**
   ```bash
   cd path/to/dits-portable
   /opt/homebrew/bin/python3.11 -m venv .venv
   source .venv/bin/activate
   python -m pip install --upgrade pip
   pip install -r requirements.txt

   # Prepare native C++ controller & PX4-Autopilot v1.18.0:
   python -m dits setup
   ```

3. **Launch DITS:**
   ```bash
   python -m dits
   # Or headless browser mode:
   python -m dits --headless --port 8770
   ```

---

## 4. PX4 Firmware Build, Flash & QGC Commands

- **Auto-managed PX4 checkout:** `python -m dits setup` (or clicking **Make SITL Firmware** / **Make FMU Firmware** in the UI) clones `PX4-Autopilot` `v1.18.0` into `~/.cache/dits/PX4-Autopilot` and builds out-of-tree into `~/.cache/dits/px4_build` without modifying upstream PX4.
- **Use an existing PX4 checkout:** Set `DITS_PX4_AUTOPILOT_DIR=/path/to/PX4-Autopilot` before launching `python -m dits`.
- **Optional manual in-tree PX4 install & build:**
  ```bash
  python -m dits install-px4 /path/to/PX4-Autopilot
  cd /path/to/PX4-Autopilot
  make px4_sitl_default          # Stage 3 SITL
  make px4_fmu-v6x_pil           # Stage 4A PIL-only
  make px4_fmu-v6x_pilmotors     # Stage 4A PIL + motor outputs + TELEM1 BMS
  ```
- **QGroundControl (QGC) MAVLink Shell commands:**
  `dits` auto-starts on boot (`rc.board_extras`) so `DITS_*` parameters appear immediately in QGC. In QGC → Analyze Tools → MAVLink Console:
  ```text
  dits start
  dits status
  dits stop
  ennoid_bms status
  ```
- **What `requirements.txt` installs:**
  Runtime (`numpy`, `scipy`, `websockets`, `pyserial`, `pymavlink`, `pyulog`, `pywebview`) plus all PX4 v1.18.0 build dependencies (`setuptools>=61,<81`, `kconfiglib`, `empy>=3.3,<4`, `pyros-genmsg`, `jinja2`, `jsonschema`, `pyyaml`, `packaging`, `future`, `toml`, `nunavut`).

---

## 5. Verify Installation

```bash
pip install pytest
python -m pytest
```

---

## 6. Git Workflow: Dev Branches & Updating from Master

- **Start your own dev branch (keeps `master` clean):**
  ```bash
  git checkout master
  git pull origin master
  git checkout -b dev-yourname
  ```
- **Pull latest `master` updates into your dev branch:**
  ```bash
  git fetch origin
  git merge origin/master      # or: git rebase origin/master
  ```
- **Push your dev branch to GitHub (or merge back into `master` if maintainer):**
  ```bash
  git push -u origin dev-yourname
  ```

