"""Compile the shared firmware and pinned acados source snapshot."""

from SCons.Script import DefaultEnvironment

from build_config import ROOT, INCLUDES, DEFINES, SOURCES, validate

Import("env")
validate()
env.Append(
    CPPPATH=[str(ROOT / p) for p in INCLUDES],
    CPPDEFINES=DEFINES,
    CCFLAGS=["-include", "nmpc_config.h", "-fno-strict-aliasing"],
    CFLAGS=["-std=gnu11"],
    CXXFLAGS=["-std=gnu++14", "-fno-use-cxa-atexit"],
    LINKFLAGS=[
        "-mcpu=cortex-m7",
        "-mfpu=fpv5-d16",
        "-mfloat-abi=hard",
        "-mthumb",
        "--specs=nosys.specs",
        "--specs=nano.specs",
    ],
)
for i, name in enumerate(SOURCES):
    source = ROOT / name
    env.BuildSources(
        "$BUILD_DIR/shared_%03d" % i,
        str(source.parent),
        src_filter=["+<" + source.name + ">"],
    )
env.Depends(
    DefaultEnvironment().get("PIOBUILDFILES", []),
    [
        str(ROOT / "FurutaShield/Config" / name)
        for name in ["nmpc_config.h", "nmpc_parameters.h", "nmpc_weights.h"]
    ],
)
