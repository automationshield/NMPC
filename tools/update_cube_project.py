"""Refresh CubeIDE linked sources and compiler paths from the shared build configuration."""

from pathlib import Path
import xml.etree.ElementTree as ET
from build_config import ROOT, SOURCES, INCLUDES, DEFINES, validate


def update_build_settings(cube):
    build_tree = ET.parse(cube / ".cproject")
    for configuration in build_tree.findall(".//cconfiguration"):
        for artifact in configuration.findall(".//configuration"):
            artifact.set("artifactName", "FurutaShield_NMPC")
        for builder in configuration.findall(".//builder"):
            builder.set("parallelizationNumber", "4")
            builder.set(
                "buildPath",
                "${workspace_loc:/${ProjName}}/"
                + ("Release" if "release" in configuration.get("id", "") else "Debug"),
            )
        for option in configuration.findall(".//option"):
            kind = option.get("superClass", "")
            values = None
            if "includepaths" in kind:
                values = ['"${ProjDirPath}/../../' + inc + '"' for inc in INCLUDES]
            if kind.endswith(".definedsymbols"):
                values = DEFINES
            if kind.endswith("compiler.option.otherflags"):
                values = ["-include nmpc_config.h", "-fno-strict-aliasing"]
            if values is not None:
                for child in list(option):
                    option.remove(child)
                for v in values:
                    ET.SubElement(
                        option, "listOptionValue", {"builtIn": "false", "value": v}
                    )
            if kind.endswith("linker.option.script"):
                option.set("value", "${ProjDirPath}/../Firmware/STM32H753ZITX_FLASH.ld")
            if kind.endswith("option.optimization.level"):
                option.set("value", kind + ".value.o3")
            if "debug.option.cpuclock" in kind:
                option.set("value", "480")
        for tool in configuration.findall(".//tool"):
            kind = tool.get("superClass", "")
            if kind.endswith((".tool.c.compiler", ".tool.cpp.compiler")):
                flag_kind = kind + ".option.otherflags"
                if not any(
                    option.get("superClass") == flag_kind
                    for option in tool.findall("option")
                ):
                    option = ET.SubElement(
                        tool,
                        "option",
                        {
                            "id": tool.get("id") + ".sharedflags",
                            "name": "Other flags",
                            "superClass": flag_kind,
                            "valueType": "stringList",
                            "useByScannerDiscovery": "true",
                        },
                    )
                    for value in ["-include nmpc_config.h", "-fno-strict-aliasing"]:
                        ET.SubElement(
                            option,
                            "listOptionValue",
                            {"builtIn": "false", "value": value},
                        )
        for entries in configuration.findall(".//sourceEntries"):
            for child in list(entries):
                entries.remove(child)
            ET.SubElement(
                entries,
                "entry",
                {
                    "flags": "VALUE_WORKSPACE_PATH|RESOLVED",
                    "kind": "sourcePath",
                    "name": "Sources",
                },
            )
    ET.indent(build_tree, space="  ")
    build_tree.write(cube / ".cproject", encoding="UTF-8", xml_declaration=True)
    p = cube / ".cproject"
    text = p.read_text(encoding="utf-8")
    p.write_text(
        text.replace("<cproject ", "<?fileVersion 4.0.0?>\n<cproject ", 1),
        encoding="utf-8",
    )


def update_source_links(cube):
    project = ET.parse(cube / ".project")
    project_root = project.getroot()
    project_root.find("name").text = "FurutaShield_NMPC"
    for node in project_root.findall("linkedResources"):
        project_root.remove(node)
    links = ET.SubElement(project_root, "linkedResources")

    def link(name, resource_type, uri):
        node = ET.SubElement(links, "link")
        for key, value in [
            ("name", name),
            ("type", str(resource_type)),
            ("locationURI", uri),
        ]:
            ET.SubElement(node, key).text = value

    link("Sources", 2, "virtual:/virtual")
    folders = set()
    for name in SOURCES:
        parts = Path(name).parts[:-1]
        for i in range(1, len(parts) + 1):
            folders.add("Sources/" + "/".join(parts[:i]))
    for folder in sorted(folders, key=lambda x: (x.count("/"), x)):
        link(folder, 2, "virtual:/virtual")
    for name in SOURCES:
        link("Sources/" + name, 1, "PARENT-2-PROJECT_LOC/" + name)
    ET.indent(project, space="  ")
    project.write(cube / ".project", encoding="UTF-8", xml_declaration=True)


def update():
    validate()
    cube = ROOT / "FurutaShield/STM32CubeIDE"
    update_build_settings(cube)
    update_source_links(cube)
    print("Updated CubeIDE project:", len(SOURCES), "sources")


if __name__ == "__main__":
    update()
