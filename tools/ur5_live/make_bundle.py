"""Build a private CB3 bundle using a local PolyScope template and verified installation."""
import argparse
import gzip
import hashlib
import json
import shutil
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from ethernet import PC, ROBOT, address
from profile_air import BUILD

HERE = Path(__file__).resolve().parent
NAME = f"UR5_AirPrint_{BUILD}"
POLYSCOPE = "3.15.8.106339"
INSTALLATION = ("default.installation", "default.variables")
FILES = (NAME + ".urp", "airprint.script", *INSTALLATION, "READ_ME.txt")


def local_template():
    return HERE / NAME / (NAME + ".urp")


def hashes(folder):
    return {name: hashlib.sha256((folder / name).read_bytes()).hexdigest() for name in FILES}


def program(template, script):
    try:
        root = ET.fromstring(gzip.decompress(template.read_bytes()))
    except (ET.ParseError, EOFError) as exc:
        raise ValueError("Invalid PolyScope program") from exc
    if root.tag != "URProgram" or root.get("lastSavedIn") != POLYSCOPE:
        raise ValueError(f"Use a CB3 program saved in PolyScope {POLYSCOPE}")
    if root.get("installation") != "default" or root.find("kinematics") is None:
        raise ValueError("Use a local CB3 program with the verified default installation")
    # Retain the local robot metadata. Replace the complete executable tree.
    root.set("name", NAME)
    root.set("directory", ".")
    root.set("installationRelativePath", "default")
    for child in list(root):
        if child.tag != "kinematics":
            root.remove(child)
    outer = ET.SubElement(root, "children")
    main = ET.SubElement(outer, "MainProgram", runOnlyOnce="true", InitVariablesNode="false")
    children = ET.SubElement(main, "children")
    ET.SubElement(children, "Comment", comment="Connect PC. Play opens Ethernet. Start trace is a separate operator command.")
    file = ET.SubElement(children, "Script", type="File")
    ET.SubElement(file, "cachedContents").text = script
    ET.SubElement(file, "file").text = "airprint.script"
    expression = ET.SubElement(ET.SubElement(children, "Script", type="Line"), "expression")
    for char in "ap_main()":
        ET.SubElement(expression, "ExpressionChar", character=char)
    return gzip.compress(ET.tostring(root, encoding="utf-8", xml_declaration=True), mtime=0)


def export_endpoint(parent, host, peer, template=None):
    host, peer = address(host), address(peer)
    if host == peer:
        raise ValueError("Use distinct addresses for the PC and UR5.")
    template = Path(template) if template else local_template()
    source = template.parent
    if template.name == NAME + ".urp" and (source / "manifest.json").is_file():
        manifest = json.loads((source / "manifest.json").read_text())
        if hashes(source) != manifest.get("sha256"):
            raise ValueError("Local Air Print bundle differs from its release manifest")
    script = (HERE / "airprint.script").read_text(encoding="ascii")
    original = f'global ap_pc = "{PC}"'
    if script.count(original) != 1 or f"global ap_build = {BUILD}" not in script:
        raise ValueError("Unexpected pendant script version or address definition")
    script = script.replace(original, f'global ap_pc = "{host}"')
    urp = program(template, script)
    target = Path(parent) / f"{NAME}_PC_{host.replace('.', '_')}"
    if target.exists():
        raise FileExistsError(f"{target} already exists. Choose a different parent folder.")
    with tempfile.TemporaryDirectory(dir=parent) as tmp:
        stage = Path(tmp) / "bundle"
        stage.mkdir()
        for name in INSTALLATION:
            shutil.copyfile(source / name, stage / name)
        (stage / (NAME + ".urp")).write_bytes(urp)
        (stage / "airprint.script").write_bytes(script.encode("ascii"))
        (stage / "READ_ME.txt").write_text(
            f"UR5 Air Print, CB3 {POLYSCOPE}\nPC {host} / UR5 {peer}, ports 50001 and 50000.\n"
            "Private cell bundle. Check the installation, tool, workspace, and ready joints.\n"
            "Review the validated trajectory and obtain lab authorization before any physical test.\n"
            "Connect PC, then press Play on the pendant to connect. Start trace sends the job.\n"
            "Repeat the checks and preview after a stop or fault.\n", encoding="ascii")
        manifest = dict(build=BUILD, polyscope=POLYSCOPE, sha256=hashes(stage))
        (stage / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
        stage.rename(target)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("template", type=Path, help="Local .urp next to default.installation and default.variables")
    parser.add_argument("parent", type=Path, help="Existing parent directory for a new private bundle")
    parser.add_argument("--host", default=PC)
    parser.add_argument("--peer", default=ROBOT)
    args = parser.parse_args()
    print(export_endpoint(args.parent, args.host, args.peer, args.template))
