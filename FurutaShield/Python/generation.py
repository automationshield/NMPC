"""Postprocessing shared generated solver interfaces, weights, and installation."""

import re
import shutil

import numpy as np


def apply_firmware_options(out):
    source = out / "mpc/acados_solver_FurutaShield.c"
    contents = source.read_text()
    # Let the firmware select these options at compile time.
    contents = contents.replace(
        '#include "acados_solver_FurutaShield.h"',
        '#include "acados_solver_FurutaShield.h"\n#include "nmpc_qp_config.h"',
    )
    for name, macro in [
        ("nlp_solver_exact_hessian", "DEF_NMPC_EXACT_HESSIAN"),
        ("sim_method_num_steps", "DEF_NMPC_INTEGRATION_STEPS"),
        ("qp_solver_iter_max", "DEF_NMPC_QP_ITER_MAX"),
    ]:
        contents, matches = re.subn(
            r"(int " + name + r" = )\d+;", r"\g<1>" + macro + ";", contents
        )
        if matches != 1:
            raise RuntimeError("Generated hook missing: " + name)
    source.write_text(contents)


HEADER = "#pragma once\n/* Generated from the generation script; do not edit. */\n"


def write_firmware_headers(out, config, weights):
    lines = []
    for name, matrix in weights.items():
        diagonal = np.diag(matrix)
        values = ", ".join(format(value, ".17g") for value in diagonal)
        lines.append(
            f"static const double NMPC_W_{name.upper()}[{len(diagonal)}] = {{{values}}};"
        )
    (out / "nmpc_weights.h").write_text(
        "#pragma once\n/* Edit the weight matrices in the generation script. */\n"
        + "\n".join(lines) + "\n"
    )
    model = config["model"]
    inertia = model["inertia"] + model["m"] * model["l"] ** 2
    constants = {
        "NMPC_MODEL_K": model["m"] * model["l"] / inertia,
        "NMPC_MODEL_DAMPING": model["damping"] / inertia,
        "NMPC_MODEL_G": model["g"],
        "NMPC_MODEL_ARM_LENGTH": model["arm_length"],
        "NMPC_MODEL_PEND_LENGTH": model["l"],
        "NMPC_INPUT_LIMIT": config["input_limit"],
        "NMPC_ARM_LIMIT": config["arm_limit"],
        "NMPC_CAPTURE_ANGLE": config["capture_angle"],
        "DEF_NMPC_SWING_REG_EPSILON": config["regularization"]["swing"],
        "DEF_NMPC_STAB_REG_EPSILON": config["regularization"]["stabilization"],
    }
    names = {
        "arm_accel_sigma": "ARM_ACCEL_SIGMA",
        "pendulum_accel_sigma": "PEND_ACCEL_SIGMA",
        "swing_accel_sigma": "SWING_ACCEL_SIGMA",
        "arm_angle_sigma": "ARM_MEAS_SIGMA_RAD",
        "pendulum_angle_sigma": "PEND_MEAS_SIGMA_RAD",
    }
    for name, suffix in names.items():
        for observer in ["EKF", "MHE"]:
            constants[f"DEF_{observer}_{suffix}"] = config["estimator"][name]
    text = HEADER
    text += "".join(
        f"#define {name} {value:.17g}\n" for name, value in constants.items()
    )
    (out / "nmpc_parameters.h").write_text(text)


def install_sources(root, out):
    target = root / "FurutaShield/Firmware/acados_generated"
    # Only install source/header files; desktop projects and absolute-path JSON remain in build/.
    for name in ["mpc", "mhe"]:
        for source in (out / name).rglob("*"):
            if not source.is_file() or source.suffix not in [".c", ".h"]:
                continue
            if source.name.startswith(("main_", "acados_mex_")):
                continue
            if "CMakeFiles" in source.parts:
                continue
            destination = target / name / source.relative_to(out / name)
            destination.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, destination)
    shutil.copy2(out / "nmpc_weights.h", root / "FurutaShield/Config/nmpc_weights.h")
    shutil.copy2(
        out / "nmpc_parameters.h", root / "FurutaShield/Config/nmpc_parameters.h"
    )
