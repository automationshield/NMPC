# NMPC for AutomationShield

Embedded nonlinear model predictive control for **FurutaShield on NUCLEO-H753ZI**, using [acados](https://github.com/acados/acados). The four-state controller and estimator run on the board. Both IDE projects use the same firmware.

To tune the NMPC, edit the four matrices in the NMPC weight matrices section of the [MATLAB script](FurutaShield/MATLAB/generate_furuta.m) or the [Python script](FurutaShield/Python/generate.py) you run. Each generator uses its own values. Run it again, then build and upload. The terminal diagonals omit the input penalty.

## Get started

First clone the repository and prepare acados. Then generate the solvers **once using either MATLAB or Python**. Build and upload the firmware after generation succeeds.

Install Git and Python 3.11 or later. Open a terminal in the folder where you want to keep the repository, then follow the section for your system. Git downloads acados and its nested submodules at their pinned revisions. The preparation script applies the STM32 port to a local copy in `build/acados/`.

### Windows

Run these commands in **Command Prompt (CMD)** or **PowerShell**:

```text
git clone --recurse-submodules https://github.com/automationshield/NMPC.git
cd NMPC
python tools/prepare_acados.py
```

For [MATLAB generation](#generate-with-matlab), continue in the MATLAB Command Window. For [Python generation](#generate-with-python), create and activate a virtual environment using the commands for your shell.

**CMD**

```bat
python -m venv .venv
.venv\Scripts\activate.bat
```

**PowerShell**

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
```

### macOS

Open **Terminal** (Zsh or Bash):

```bash
git clone --recurse-submodules https://github.com/automationshield/NMPC.git
cd NMPC
python3 tools/prepare_acados.py
```

Continue with [MATLAB generation](#generate-with-matlab), or set up the environment for [Python generation](#generate-with-python):

```bash
python3 -m venv .venv
source .venv/bin/activate
```

### Linux

Open a terminal running **Bash** or **Zsh**:

```bash
git clone --recurse-submodules https://github.com/automationshield/NMPC.git
cd NMPC
python3 tools/prepare_acados.py
```

Continue with [MATLAB generation](#generate-with-matlab), or set up the environment for [Python generation](#generate-with-python):

```bash
python3 -m venv .venv
source .venv/bin/activate
```

## Generate with MATLAB

After preparing acados, open the repository root (`NMPC`) as the MATLAB **Current Folder**. The commands below run in the **MATLAB Command Window** or in the **MATLAB terminal** (`>>`) in VS Code.

**1. Install CasADi for MATLAB once per clone.** Run this block to download the official CasADi 3.7.2 archive for your MATLAB architecture and unpack it into `FurutaShield/MATLAB/casadi/`. The `matlab2018b` suffix is part of the upstream archive name, including for newer MATLAB releases. [CasADi 3.7.2 release](https://github.com/casadi/casadi/releases/tag/3.7.2)

```matlab
matlabDir = fullfile(pwd, 'FurutaShield', 'MATLAB');
assert(isfile(fullfile(matlabDir, 'generate_furuta.m')), 'Open the NMPC repository root first.');
platform.win64 = 'windows64';
platform.glnxa64 = 'linux64';
platform.maci64 = 'osx64';
platform.maca64 = 'osx_arm64';
archive = ['casadi-3.7.2-' platform.(computer('arch')) '-matlab2018b.zip'];
url = ['https://github.com/casadi/casadi/releases/download/3.7.2/' archive];
zipFile = websave([tempname '.zip'], url, weboptions('Timeout', 120));
casadiDir = fullfile(matlabDir, 'casadi');
unzip(zipFile, casadiDir);
delete(zipFile);
addpath(casadiDir);
assert(strcmp(casadi.CasadiMeta.version(), '3.7.2'), 'Expected CasADi 3.7.2.');
```

If you already have the MATLAB distribution of CasADi 3.7.2, you can reuse it by setting `CASADI_MATLAB_DIR` in MATLAB to the directory containing `+casadi` and the platform's `casadiMEX` file. Then proceed directly to step 2.

**2. Generate and install both solvers.** Open `FurutaShield/MATLAB/generate_furuta.m` and click **Run**. You can also run the script from the repository root:

```matlab
run('FurutaShield/MATLAB/generate_furuta.m');
```

The script copies the C sources into `FurutaShield/Firmware/acados_generated/` and the generated headers are in `FurutaShield/Config/`. Continue with [PlatformIO](#build-and-upload-with-platformio) or [STM32CubeIDE](#build-and-upload-with-stm32cubeide).

Windows uses the bundled Tera renderer. On macOS and Linux, the acados MATLAB interface downloads the renderer on first use. For manual setup, place the executable for your platform in `build/acados/bin/t_renderer`. [Tera renderer releases](https://github.com/acados/tera_renderer/releases/tag/v0.2.0)

## Generate with Python

In the terminal where you activated the virtual environment for [Windows](#windows), [macOS](#macos) or [Linux](#linux), run the following from the repository root. The same commands work in CMD, PowerShell, Bash and Zsh.

```sh
python -m pip install -r FurutaShield/Python/requirements.txt
python FurutaShield/Python/generate.py
```

The generator writes its export to `FurutaShield/Python/build/generated`. By default it installs the files needed by both IDEs. To export elsewhere, use `--output DIR`. Add `--install` to install that export as well. Windows uses the bundled Tera renderer. On Linux and macOS, the Python generator prompts to download the matching renderer on first use.

## Repository layout

```
FurutaShield/
  STM32CubeIDE/  # import this project in STM32CubeIDE
  PlatformIO/    # open this folder in VS Code with PlatformIO
  MATLAB/        # model and NMPC + MHE C code generation
  Python/        # equivalent model and C code generation
  Config/        # shared controller parameters, weights and estimator selection
  Firmware/      # shared application and STM32 drivers; solvers are generated locally
acados/          # Git submodule pointing to the official acados repository
ports/acados/    # STM32 timing port, generator adaptations and target configuration
tools/          # build configuration, generation checks and project maintenance
```

The two IDE projects compile **the same firmware sources**. No source files or generated solvers have to be copied between them. Repository paths are derived from project locations, not a user's home directory. You may open just `FurutaShield/PlatformIO` or import just `FurutaShield/STM32CubeIDE`; opening two projects is unnecessary.

## Build and upload with PlatformIO

1. Install VS Code and the PlatformIO IDE extension.
2. Open `FurutaShield/PlatformIO`.
3. Connect the NUCLEO's ST-LINK USB interface and select **Build**, then **Upload** in PlatformIO.
4. Open **Serial Monitor** at **921600 baud**.

In the **PlatformIO terminal** on Windows, macOS or Linux, run these commands from the repository root:

```sh
pio run --project-dir FurutaShield/PlatformIO
pio run --project-dir FurutaShield/PlatformIO --target upload
pio device monitor --baud 921600
```

If an ordinary Windows terminal cannot find `pio`, you can upload using the default PlatformIO installation path.

**CMD**

```bat
"%USERPROFILE%\.platformio\penv\Scripts\platformio.exe" run --project-dir FurutaShield\PlatformIO --target upload
```

**PowerShell**

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe" run --project-dir FurutaShield\PlatformIO --target upload
```

The initial build installs the pinned PlatformIO platform and toolchain if needed. Subsequent firmware builds reuse the locally generated sources. Run the generator again after changing the model, solver settings or weights.

For a swing-up comparison, select `furuta_h753zi_swing_seed_test` in PlatformIO. It initializes the solver's predicted input to 10 rad/s² near the downward position. The motor still uses the input computed by NMPC. The default profile `furuta_h753zi` uses a zero initial input guess.

## Build and upload with STM32CubeIDE

1. Use **File > Import > General > Existing Projects into Workspace**.
2. Select `FurutaShield/STM32CubeIDE` and import `FurutaShield_NMPC`.
3. Leave **Copy projects into workspace** unchecked, so the relative links to shared sources keep their meaning.
4. Build **Debug** or **Release**, then use **Run/Debug As > STM32 C/C++ Application**, with the board connected through ST-LINK.
5. Use your serial terminal at **921600 baud**.

No personal include paths or acados installation directories need to be entered. The generated solver and its required acados C sources are compiled directly. CubeIDE linked files use `PARENT-2-PROJECT_LOC`; compiler paths use `${ProjDirPath}`.

For an optional headless build, run the following from the repository root with STM32CubeIDE installed. Use `python3` on macOS and Linux if your virtual environment is inactive.

```sh
python tools/build_cube.py
python tools/build_cube.py --configuration Release
```

Set `STM32CUBEIDE_HOME`, or pass `--ide PATH_TO_STM32CUBEIDEC`, if it is not found automatically. The helper builds only; it never uploads.

## Start the experiment

- Attach FurutaShield to the intended NUCLEO-H753ZI interface and supply the motor driver as required by your hardware.
- Before reset, leave the pendulum freely hanging and stationary for automatic angle calibration. Upright is zero radians; hanging is pi radians.
- Wait for the serial **Press USER button** message and press the board's USER button to start.
- RESET ends the run. Firmware also checks arm travel and the 20 ms computation deadline.

Arm position is derived from generated motor steps; the AS5600 measures the pendulum. This is not an independent arm encoder. Default arm reference is zero; the potentiometer and automated reference sequences are disabled in the public baseline.

## Default controller and estimator switch

`FurutaShield/Config/nmpc_config.h` is shared by both IDEs:

```c
#define NMPC_ESTIMATOR 1  /* 1 = EKF, 2 = MHE */
```

Rebuild and upload after changing it. MHE uses its own arrival information and does not require a concurrent EKF. Startup uses finite differences until the MHE window is ready.

The baseline is a four-state NMPC with full-condensing HPIPM, a 20 ms period, N=10, exact Hessians, MIRROR regularization and RK4 with four substeps. Two fixed cost-weight sets switch between swing-up and stabilization. The generated MHE uses N=8 and a dedicated HPIPM solver.

In both generators the four states are arm angle, arm angular velocity, pendulum angle and pendulum angular velocity. The input is arm angular acceleration. To follow the example from design to firmware:

| What to inspect | File |
| --- | --- |
| Continuous dynamics and physical parameters | [MATLAB model equations](FurutaShield/MATLAB/furuta_rhs.m), [Python model equations](FurutaShield/Python/furuta_rhs.py) |
| NMPC costs, constraints and MHE residuals | [MATLAB generator](FurutaShield/MATLAB/generate_furuta.m) or [Python generator](FurutaShield/Python/generate.py) |
| Swing-up and stabilization weight switching | [CTRL_nmpc.cpp](FurutaShield/Firmware/Application/User/Core/Src/CTRL_nmpc.cpp) |
| Feedback, motor update and preparation in each sample | [control_fnc.c](FurutaShield/Firmware/Application/User/Core/Src/control_fnc.c) |

The MATLAB and Python scripts define the physical model coefficients, input and travel limits, regularization and estimator noise settings. The generator writes the weight and model headers used by both IDEs. This release fixes the period at 20 ms and the controller horizon at N=10; changing those requires reviewing the hardware schedule as well.

## Compare MATLAB and Python exports (optional)

Both generators use the same controller configuration and physical model. Either generator can produce the C sources without compiling native desktop acados libraries.

After running both generators, compare their exports in the terminal with the Python virtual environment active:

```sh
python tools/verify_generators.py
```

For the optional compiled-C check, pass the path to a native GCC compiler with `--cc`.

The check compares solver dimensions, costs, constraints, key solver settings and runtime headers. With GCC, it compiles both exported ODE/discrete models and compares them on 100 inputs each. See `VALIDATION.json` for the checks performed on this snapshot; a successful build is not an independent hardware validation.

## acados version and licensing

The `acados/` submodule points to [upstream commit 7e1d115](https://github.com/acados/acados/tree/7e1d1152c1babd6ea04af1c9d73444fe8381057b). The [port patch](ports/acados/stm32-and-codegen.patch) shows every project-specific change applied to those sources during preparation. See [dependency provenance and licenses](DEPENDENCIES.md) for the timing and code-generation details.
