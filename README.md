# DITS · Portable Distribution

Self-sufficient cross-platform distribution of **DITS (Digital Twin Simulator)** for **Windows (WSL2 Ubuntu)**, **Linux (Ubuntu/Debian)**, and **macOS**.

With `dits-portable`, you can design your own custom multirotor aircraft model, optimize its controller, build custom **PX4 SITL** (`px4_sitl_default`) and **Pixhawk 6X PIL** (`px4_fmu-v6x_pil` / `px4_fmu-v6x_pilmotors`) firmware with your aircraft + controller baked in, and run full hardware-in-the-loop (PIL) simulation and QGC flight validation.

---

## Quick Overview: Dependencies & `PX4-Autopilot`

- **Repository:** `https://github.com/ahalder-ncsu/dits-portable`
- **Python requirement:** **Python 3.10 or newer** (**Python 3.11 recommended**). **Python 3.8 and 3.9 are not supported** (syntax and `numpy`/`scipy` dependencies require 3.10+). Check with `python3 --version` before creating `.venv`.
- **What `dits-portable` ships:** All DITS UI/backend code, Python physics & optimizer, host C++ controller sources (`dits/resources/cpp_native` + `dits/resources/dits`), Pixhawk drivers (`ennoid_bms`), uORB `.msg` definitions, and FMU board configs (`dits/resources/px4_extras`).
- **What `pip install -r requirements.txt` installs:** Every Python runtime and **PX4-Autopilot `v1.18.0`** build module required for **both** SITL (`px4_sitl_default`) and Pixhawk 6X PIL/FMU (`px4_fmu-v6x_pil`, `px4_fmu-v6x_pilmotors`) firmware builds:
  - Runtime: `numpy`, `scipy`, `websockets`, `pyserial`, `pymavlink`, `pyulog`, `pywebview`
  - PX4 `v1.18.0` build & codegen: `setuptools>=61,<81`, `kconfiglib`, `empy>=3.3,<4`, `pyros-genmsg`, `jinja2>=2.8`, `jsonschema`, `pyyaml`, `packaging`, `future`, `toml>=0.9`, `nunavut>=1.1.0`, `cerberus`, `lxml`, `lark`, `pycryptodome`, `pyelftools`, `pygments`, `psutil`, `requests`, `argcomplete`
- **How you get `PX4-Autopilot` (`v1.18.0`):** Because upstream `PX4-Autopilot` + its submodules (NuttX, MAVLink, CycloneDDS, uXRCE-DDS, etc.) is ~1.5+ GB, it is **not** bundled inside `dits-portable`.
  1. **Automatic (Recommended — runs during `python -m dits setup`):** Requires `git` and internet access. DITS clones `PX4-Autopilot` `v1.18.0` with all submodules into `~/.cache/dits/PX4-Autopilot` and builds out-of-tree into `~/.cache/dits/px4_build` without modifying upstream PX4.
  2. **Manual / existing / offline checkout:**
     ```bash
     git clone --branch v1.18.0 --depth 1 --recurse-submodules --shallow-submodules \
       https://github.com/PX4/PX4-Autopilot.git ~/PX4-Autopilot
     ```
     DITS automatically detects `~/PX4-Autopilot`, `~/.cache/dits/PX4-Autopilot`, a sibling `../PX4-Autopilot`, or any path set via `export DITS_PX4_AUTOPILOT_DIR=/path/to/PX4-Autopilot`.
     *(If you previously cloned `PX4-Autopilot` without submodules, run `git -C /path/to/PX4-Autopilot submodule update --init --recursive`.)*

---

## 1. Windows Setup (WSL2 Ubuntu — Required for SITL & PIL Firmware Builds)

Because building PX4-Autopilot `v1.18.0` SITL and Pixhawk `.px4` firmware for your custom aircraft design requires a POSIX toolchain (`ninja`/`make`, `g++`, `arm-none-eabi-gcc`, NuttX), Windows users run DITS inside **WSL2 (Ubuntu)** and view the UI in any Windows browser at `http://127.0.0.1:8770/`.

1. **Install WSL2 with Ubuntu 22.04+ (Windows PowerShell as Administrator):**
   ```powershell
   wsl --install -d Ubuntu
   ```
   Reboot if prompted, open the **Ubuntu** app from the Start Menu, and create your Linux username/password. *(Ubuntu 22.04/24.04 includes Python 3.10/3.12 out of the box; if you already have Ubuntu 20.04 with Python 3.8, see the Python upgrade step below.)*

2. **Check Python version (`>= 3.10` required) and install system, C++, ARM GCC, and PX4 build dependencies inside WSL2 Ubuntu:**
   ```bash
   python3 --version   # Must be 3.10+ (e.g. 3.10.x, 3.11.x, 3.12.x); NOT 3.8 or 3.9!
   ```
   If `python3 --version` is **3.8 or 3.9**, install Python 3.11 first:
   ```bash
   sudo apt update && sudo apt install -y software-properties-common
   sudo add-apt-repository -y ppa:deadsnakes/ppa
   sudo apt update && sudo apt install -y python3.11 python3.11-venv python3.11-dev
   ```
   Then install the system, C++, ARM GCC, and PX4 build dependencies:
   ```bash
   sudo apt update && sudo apt install -y \
     git cmake ninja-build make gcc g++ python3 python3-venv python3-pip python3-dev \
     gcc-arm-none-eabi binutils-arm-none-eabi libnewlib-arm-none-eabi \
     genromfs flex bison gperf libncurses-dev xxd zip unzip curl \
     pkg-config libtool automake autoconf ccache xz-utils \
     file bzip2 bc rsync libxml2-dev libxslt1-dev libxml2-utils xsltproc \
     libssl-dev libffi-dev

   # Verify GNU Arm newlib specs are present (required by PX4 NuttX):
   arm-none-eabi-g++ -print-file-name=nosys.specs
   arm-none-eabi-g++ -print-file-name=nano.specs
   ```

3. **Download `dits-portable` inside your WSL2 Linux home directory (`~/dits-portable`):**
   > **Important:** Clone (or copy) `dits-portable` directly inside `~/dits-portable` on the WSL2 Linux filesystem — **do not** run from `/mnt/c/...` (Windows NTFS mounts break Linux symlinks, git line endings / SHA-256 checks, and CMake/Ninja builds).
   ```bash
   cd ~
   git clone https://github.com/ahalder-ncsu/dits-portable.git
   cd ~/dits-portable
   ```
   *(If you downloaded the ZIP from GitHub on Windows instead of `git clone`, extract it and copy it into `~/dits-portable`, e.g. `cp -r /mnt/c/Users/<You>/Downloads/dits-portable-master ~/dits-portable`.)*

4. **Create `.venv` (with Python `>= 3.10`), install all Python dependencies + `pytest`, and run `setup`:**
   ```bash
   cd ~/dits-portable
   # If you installed python3.11 above (or have an old Python 3.8 .venv), remove any old .venv and use python3.11:
   # rm -rf .venv && python3.11 -m venv .venv
   python3 -m venv .venv
   source .venv/bin/activate
   python --version    # Verify Python 3.10+ inside .venv
   python -m pip install --upgrade pip
   pip install -r requirements.txt pytest

   # Builds host libae352_native.so, clones PX4-Autopilot v1.18.0 + submodules
   # into ~/.cache/dits/PX4-Autopilot, and verifies SITL + FMU toolchains:
   python -m dits setup
   ```
   Confirm `python -m dits setup` prints `Toolchain [px4_sitl_default]: OK` and `Toolchain [px4_fmu-v6x_pil]: OK`.

5. **Launch DITS from WSL2 (open `http://127.0.0.1:8770/` in Chrome/Edge on Windows):**
   ```bash
   source ~/dits-portable/.venv/bin/activate
   cd ~/dits-portable
   python -m dits --headless --port 8770
   ```

6. **Connecting Pixhawk 6X hardware (FTDI TELEM2 & USB-C) from WSL2:**
   - **Option 1 — Windows `COM*` port bridge (easiest for TELEM2):** Install `pyserial` once in your Windows Python (`pip install pyserial` in Windows PowerShell). DITS inside WSL2 automatically bridges `COM11` etc. to Windows `python.exe` (set `AE352_WIN_PYTHON=/mnt/c/.../python.exe` if needed).
   - **Option 2 — Direct USB passthrough into WSL2 (`usbipd-win`):** In Windows PowerShell (`winget install dorssel.usbipd-win`), run `usbipd list` and `usbipd attach --wsl --busid <BUSID>` to pass FTDI / Pixhawk USB-C directly into WSL2 `/dev/ttyUSB*` / `/dev/ttyACM*`.
   - **Flashing `.px4` in Windows QGroundControl:** Export the built `.px4` file in Stage 4A directly to your Windows Desktop (e.g. `/mnt/c/Users/<You>/Desktop/px4_fmu-v6x_pil.px4`) and flash it with QGroundControl on Windows.

---

## 2. Linux (Ubuntu / Debian) Setup

1. **Check Python version (`>= 3.10` required) and install system, C++, ARM GCC, PX4, and optional WebView packages:**
   ```bash
   python3 --version   # Must be 3.10+ (NOT 3.8 or 3.9). If < 3.10 on Ubuntu 20.04:
   # sudo apt update && sudo apt install -y software-properties-common && sudo add-apt-repository -y ppa:deadsnakes/ppa
   # sudo apt update && sudo apt install -y python3.11 python3.11-venv python3.11-dev
   ```
   ```bash
   sudo apt update && sudo apt install -y \
     git cmake ninja-build build-essential python3 python3-venv python3-pip python3-dev \
     gcc-arm-none-eabi binutils-arm-none-eabi libnewlib-arm-none-eabi \
     genromfs flex bison gperf libncurses-dev xxd zip unzip curl \
     pkg-config libtool automake autoconf ccache xz-utils \
     file bzip2 bc rsync libxml2-dev libxslt1-dev libxml2-utils xsltproc \
     libssl-dev libffi-dev

   # Optional: native desktop window dependencies for pywebview (GTK/WebKit):
   sudo apt install -y python3-gi gir1.2-webkit2-4.1 libgirepository1.0-dev libcairo2-dev

   # Allow serial/USB access for FTDI (TELEM2) and Pixhawk USB-C without sudo:
   sudo usermod -aG dialout "$USER"
   # Log out and back in for the dialout group to take effect.

   # Verify GNU Arm newlib specs:
   arm-none-eabi-g++ -print-file-name=nosys.specs
   arm-none-eabi-g++ -print-file-name=nano.specs
   ```

2. **Clone `dits-portable`, create `.venv`, install dependencies, and run `setup`:**
   ```bash
   git clone https://github.com/ahalder-ncsu/dits-portable.git
   cd dits-portable
   python3 -m venv .venv   # Or: python3.11 -m venv .venv if system python3 is < 3.10
   source .venv/bin/activate
   python --version        # Verify Python 3.10+ inside .venv
   python -m pip install --upgrade pip
   pip install -r requirements.txt pytest

   # Build native C++ controller, clone PX4-Autopilot v1.18.0 + submodules, and verify toolchains:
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

2. **Clone `dits-portable`, create `.venv` (Python `3.11`), install dependencies, and run `setup`:**
   *(macOS system `/usr/bin/python3` is often 3.9, so always use Homebrew `python3.11`.)*
   ```bash
   git clone https://github.com/ahalder-ncsu/dits-portable.git
   cd dits-portable
   /opt/homebrew/bin/python3.11 -m venv .venv   # On Intel Macs: /usr/local/bin/python3.11 -m venv .venv
   source .venv/bin/activate
   python --version                             # Verify Python 3.11.x
   python -m pip install --upgrade pip
   pip install -r requirements.txt pytest

   # Build native C++ controller, clone PX4-Autopilot v1.18.0 + submodules, and verify toolchains:
   python -m dits setup
   ```

3. **Launch DITS:**
   ```bash
   python -m dits
   # Or headless browser mode:
   python -m dits --headless --port 8770
   ```

---

## 4. End-to-End Workflow: Custom Aircraft → Optimize → SITL → PIL Firmware & Simulation

1. **Stage 1A / 1B — Design Your Custom Aircraft & Optimize Controller:**
   - Choose a preset or define your own multirotor (4–12 rotors, frame geometry, mass/inertia, rotor/motor KV, ESC scaling, battery model, ground-test curve fitting) in **1A · Aircraft & Env**.
   - Inspect BEMT / hover / stability margins and click **Optimize Controller** in **1B · Curves & Opt** to synthesize controller gains for your custom aircraft.
2. **Stage 2A / 2B — Tune & Simulate in Python:**
   - Run the offline benchmark gate and tune runtime limits/filters in **2A**, and fly interactively (Keyboard / Joystick / Missions) in **2B**.
3. **Stage 3 — Build Custom SITL Firmware & Verify C++ Parity:**
   - Click **Make SITL Firmware** (`px4_sitl_default`) to compile PX4 SITL with your custom aircraft profile + optimized controller baked in.
   - Click **Run Full 14-Mission Parity Gate** and **Replay in 3D** to verify bit-exact Python vs. C++ parity (`< 1e-10`).
4. **Stage 4A / 4B & Stage 5 — Build Custom Pixhawk 6X `.px4` Firmware & Simulate PIL:**
   - Select `px4_fmu-v6x_pil` (simulation-only PIL) or `px4_fmu-v6x_pilmotors` (bench motor output + TELEM1 BMS; see [PILMOTORS_README.txt](PILMOTORS_README.txt)) and click **Make FMU Firmware**. DITS compiles the `.px4` image with your custom aircraft + controller profile and auto-fills the `.px4` path and 64-hex **Build SHA-256**.
   - Click **Export .px4 for QGC**, flash the firmware in QGroundControl, connect a 3.3 V FTDI adapter to **TELEM2**, and in QGC → Analyze Tools → MAVLink Console verify:
     ```text
     dits start
     dits status
     ```
   - Click **Run PIL Protocol & 14-Mission Tests** or fly live/mission replay over Pixhawk 6X PIL in **Stage 4A**, inspect live uORB / USB-C `.ulg` logs in **Stage 4B**, and run QGC tandem flight in **Stage 5**.

---

## 5. Verify Installation (Tests)

Activate `.venv` and run the full test suite from inside `dits-portable/`:

```bash
source .venv/bin/activate
python -m pytest
```

---

## 6. Advanced: Manual In-Tree PX4 Build & Git Workflow

- **Optional manual in-tree PX4 install & build:**
  ```bash
  python -m dits install-px4 /path/to/PX4-Autopilot
  cd /path/to/PX4-Autopilot
  make px4_sitl_default          # Stage 3 SITL
  make px4_fmu-v6x_pil           # Stage 4A PIL-only
  make px4_fmu-v6x_pilmotors     # Stage 4A PIL + motor outputs + TELEM1 BMS
  ```
- **QGC MAVLink Shell commands:** `dits start`, `dits status`, `dits stop`, `ennoid_bms status`.
- **Git dev branch workflow:**
  ```bash
  git checkout master
  git pull origin master
  git checkout -b dev-yourname
  ```
  Update from `master`:
  ```bash
  git fetch origin
  git merge origin/master      # or: git rebase origin/master
  ```
  Push your branch:
  ```bash
  git push -u origin dev-yourname
  ```
