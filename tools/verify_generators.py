"""Compare MATLAB/Python OCP data and optional native generated dynamics."""

from pathlib import Path
import argparse
import json
import ctypes as C
import os
import subprocess
import numpy as np

ROOT = Path(__file__).resolve().parents[1]


def normal(v):
    """Unwrap arrays serialized by MATLAB JSONlab before comparing exports."""
    if v is None:
        return []
    if isinstance(v, dict):
        if "_ArrayData_" in v:
            return v["_ArrayData_"]
        return {k: normal(x) for k, x in v.items()}
    if isinstance(v, list):
        return [normal(x) for x in v]
    return v


def equal(x, y):
    x, y = normal(x), normal(y)
    if x == y:
        return True
    try:
        x = np.asarray(x, dtype=float)
        y = np.asarray(y, dtype=float)
        return x.size == y.size and np.allclose(
            x.ravel(), y.ravel(), atol=1e-13, rtol=1e-13, equal_nan=True
        )
    except (ValueError, TypeError):
        return False


def native_pair(left, right, cc, work):
    ptr = C.POINTER(C.c_double)
    rng = np.random.default_rng(1701)
    max_error = 0.0
    for kind, rel, symbol in [
        (
            "ode",
            "mpc/FurutaShield_model/FurutaShield_expl_ode_fun.c",
            "FurutaShield_expl_ode_fun",
        ),
        (
            "mhe",
            "mhe/furuta_mhe_model/furuta_mhe_dyn_disc_phi_fun.c",
            "furuta_mhe_dyn_disc_phi_fun",
        ),
    ]:
        functions = []
        for number, base in enumerate([left, right]):
            lib = work / (kind + str(number) + (".dll" if os.name == "nt" else ".so"))
            env = os.environ.copy()
            env["PATH"] = (
                str(Path(cc).resolve().parent) + os.pathsep + env.get("PATH", "")
            )
            subprocess.run(
                [str(cc), "-shared", "-O2", str(base / rel), "-lm", "-o", str(lib)],
                env=env,
                check=True,
                capture_output=True,
            )
            fn = getattr(C.CDLL(str(lib)), symbol)
            fn.argtypes = [
                C.POINTER(ptr),
                C.POINTER(ptr),
                C.c_void_p,
                C.c_void_p,
                C.c_int,
            ]
            fn.restype = C.c_int
            functions.append(fn)
        for _ in range(100):
            x = rng.uniform([-2, -10, -np.pi, -10], [2, 10, np.pi, 10]).astype(
                "float64"
            )
            u = np.array([rng.uniform(-100, 100)])
            w = rng.normal(size=2)
            inputs = (ptr * 3)(
                x.ctypes.data_as(ptr),
                (u if kind == "ode" else w).ctypes.data_as(ptr),
                u.ctypes.data_as(ptr),
            )
            results = []
            for fn in functions:
                y = np.empty(4)
                outputs = (ptr * 1)(y.ctypes.data_as(ptr))
                assert fn(inputs, outputs, None, None, 0) == 0
                results.append(y)
            error = float(np.max(np.abs(results[0] - results[1])))
            max_error = max(error, max_error)
            if not np.allclose(results[0], results[1], atol=1e-11, rtol=1e-12):
                raise AssertionError((kind, error))
    return max_error


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", type=Path)
    args = parser.parse_args()
    left = ROOT / "FurutaShield/Python/build/generated"
    right = ROOT / "FurutaShield/MATLAB/build/generated"
    checked = []
    solver_keys = [
        "N_horizon",
        "tf",
        "integrator_type",
        "nlp_solver_type",
        "qp_solver",
        "hessian_approx",
        "qp_solver_iter_max",
        "qp_solver_warm_start",
        "qp_solver_tol_stat",
        "qp_solver_tol_eq",
        "qp_solver_tol_ineq",
        "qp_solver_tol_comp",
        "sim_method_num_stages",
        "sim_method_num_steps",
        "regularize_method",
        "reg_epsilon",
        "cost_scaling",
    ]
    for name in ["mpc", "mhe"]:
        x = json.loads((left / (name + ".json")).read_text())
        y = json.loads((right / (name + ".json")).read_text())
        for section in ["dims", "cost", "constraints"]:
            for key in set(x[section]) & set(y[section]):
                assert equal(x[section][key], y[section][key]), (name, section, key)
                checked.append(name + "." + section + "." + key)
        for key in solver_keys:
            assert equal(x["solver_options"].get(key), y["solver_options"].get(key)), (
                name,
                "solver_options",
                key,
            )
            checked.append(name + ".solver_options." + key)
    assert (left / "nmpc_weights.h").read_text() == (
        right / "nmpc_weights.h"
    ).read_text(), "Different runtime weights"
    assert (left / "nmpc_parameters.h").read_text() == (
        right / "nmpc_parameters.h"
    ).read_text(), "Different runtime model/noise parameters"
    work = ROOT / "build/generator-check"
    work.mkdir(parents=True, exist_ok=True)
    report = {
        "solver_settings_match": True,
        "weights_match": True,
        "checked_fields": len(checked),
        "checked_field_names": sorted(checked),
        "native_dynamics_compared": False,
    }
    if args.cc:
        report["native_dynamics_max_error"] = native_pair(left, right, args.cc, work)
        report["native_dynamics_compared"] = True
        report["native_samples_per_model"] = 100
    (work / "result.json").write_text(json.dumps(report, indent=2) + "\n")
    print(
        json.dumps(
            {k: v for k, v in report.items() if k != "checked_field_names"}, indent=2
        )
    )


if __name__ == "__main__":
    main()
