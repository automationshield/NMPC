"""Single source manifest and compiler inputs for both STM32 projects."""

from pathlib import Path
import json

ROOT = Path(__file__).resolve().parents[1]
FIRMWARE = ROOT / "FurutaShield/Firmware"
INCLUDES = [
    "FurutaShield/Config",
    "FurutaShield/Firmware/Core/Inc",
    "FurutaShield/Firmware/Application/User/Core/Inc",
    "FurutaShield/Firmware/Drivers/STM32H7xx_HAL_Driver/Inc",
    "FurutaShield/Firmware/Drivers/STM32H7xx_HAL_Driver/Inc/Legacy",
    "FurutaShield/Firmware/Drivers/BSP/STM32H7xx_Nucleo",
    "FurutaShield/Firmware/Drivers/CMSIS/Device/ST/STM32H7xx/Include",
    "FurutaShield/Firmware/Drivers/CMSIS/Include",
    "FurutaShield/Firmware/acados_generated/mpc",
    "FurutaShield/Firmware/acados_generated/mhe",
    "build/acados",
    "build/acados/interfaces",
    "build/acados/acados",
    "build/acados/external",
    "build/acados/external/blasfeo/include",
    "build/acados/external/hpipm/include",
    "build/acados/external/hpipm/ocp_qp",
]
DEFINES = [
    "DEBUG",
    "STM32H753xx",
    "USE_HAL_DRIVER",
    "USE_PWR_LDO_SUPPLY",
    "USE_NUCLEO_144",
    "CORE_CM7",
    "ARM_MATH_CM7",
    "MEASURE_TIMINGS",
    "__STM32__",
    "K_MAX_STACK=300",
    "MF_PANELMAJ",
    "MF=PANELMAJ",
    "BLAS_API",
    "LA_HIGH_PERFORMANCE",
    "USE_C99_MATH",
    "TARGET_GENERIC",
    "HPIPM_TARGET=GENERIC",
    "BLASFEO_TARGET=GENERIC",
    "EXT_DEP=OFF",
    "EXT_DEP_MALLOC=1",
    "TARGET=GENERIC",
    "LA=HIGH_PERFORMANCE",
]
SOURCES = json.loads((ROOT / "FurutaShield/sources.json").read_text())


def validate():
    if not (ROOT / "build/acados/acados/utils/timing.c").is_file():
        raise FileNotFoundError(
            "Prepare the dependencies first: python tools/prepare_acados.py (from the repository root)."
        )
    generated_files = [
        FIRMWARE / "acados_generated/mpc/acados_solver_FurutaShield.h",
        FIRMWARE / "acados_generated/mhe/acados_solver_furuta_mhe.h",
        ROOT / "FurutaShield/Config/nmpc_parameters.h",
        ROOT / "FurutaShield/Config/nmpc_weights.h",
    ]
    if not all(path.is_file() for path in generated_files):
        raise FileNotFoundError(
            "Generate and install the FurutaShield solvers first. Run "
            "python FurutaShield/Python/generate.py --install from the repository root, "
            "or run the generate_furuta.m script in MATLAB. See README.md."
        )
    for name in SOURCES:
        p = (ROOT / name).resolve()
        if not p.is_relative_to(ROOT) or not p.is_file():
            raise FileNotFoundError(name)
    for name in INCLUDES:
        if not (ROOT / name).is_dir():
            raise FileNotFoundError(name)
