#!/usr/bin/env python3
"""Build the KSP 1.12 flight planner against the installed MechJeb libraries."""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import tempfile

PROJECT = Path(__file__).resolve().parent
MANAGED = ("Assembly-CSharp", "UnityEngine", "UnityEngine.CoreModule", "UnityEngine.IMGUIModule", "UnityEngine.AnimationModule",
           "UnityEngine.InputLegacyModule", "UnityEngine.SharedInternalsModule", "UnityEngine.TextRenderingModule", "UnityEngine.UI")


def build(game: Path, check_argo: bool) -> None:
    managed = game / "KSP_x64_Data/Managed"
    mechjeb = game / "GameData/MechJeb2/Plugins"
    references = [managed / f"{name}.dll" for name in MANAGED]
    references += [mechjeb / name for name in ("MechJebLib.dll", "MechJebLibBindings.dll")]
    for assembly in references:
        if not assembly.is_file():
            raise SystemExit(f"Required assembly not found: {assembly}")
    output = PROJECT / "dist/GameData/FlightPlanner/Plugins/FlightPlanner.dll"
    output.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run(["mcs", "-sdk:4.8", "-langversion:7.2", "-warnaserror", "-optimize+", "-target:library",
                    f"-out:{output}", *(f"-r:{path}" for path in references),
                    *sorted((PROJECT / "src").glob("*.cs"))], check=True)
    print(output)
    with tempfile.TemporaryDirectory(prefix="flight-planner-") as temporary:
        ballistic_test = Path(temporary) / "BallisticsChecks.exe"
        subprocess.run(["mcs", "-sdk:4.8", "-langversion:7.2", "-warnaserror", "-optimize+",
                        f"-out:{ballistic_test}", PROJECT / "src/Ballistics.cs",
                        PROJECT / "tests/BallisticsChecks.cs"], check=True)
        subprocess.run(["mono", ballistic_test], check=True, timeout=30)
        simple_test = Path(temporary) / "SimpleChecks.exe"
        simple_sources = [PROJECT / "src" / name for name in
                          ("SimpleRocket.cs", "SimpleAscent.cs", "SimpleOptimizer.cs", "Ballistics.cs")]
        subprocess.run(["mcs", "-sdk:4.8", "-langversion:7.2", "-warnaserror", "-nowarn:0649", "-optimize+",
                        f"-out:{simple_test}", *simple_sources, PROJECT / "tests/SimpleChecks.cs"], check=True)
        subprocess.run(["mono", simple_test, PROJECT / "tests/argo-1-1m.tsv", PROJECT / "tests/veles.tsv"],
                       check=True, timeout=180)
        resonance_test = Path(temporary) / "ResonanceChecks.exe"
        compile_test = ["mcs", "-sdk:4.8", "-langversion:7.2", "-warnaserror", "-optimize+",
                        f"-r:{mechjeb / 'MechJebLib.dll'}"]
        environment = {**os.environ, "MONO_PATH": str(mechjeb)}
        subprocess.run([*compile_test, f"-out:{resonance_test}", PROJECT / "src/Resonance.cs", PROJECT / "src/OrbitalSpeed.cs",
                        PROJECT / "tests/ResonanceChecks.cs"], check=True)
        subprocess.run(["mono", resonance_test], check=True, timeout=30, env=environment)
        stage_test = Path(temporary) / "StageSizingChecks.exe"
        game_references = references[:-2]
        subprocess.run([*compile_test, f"-out:{stage_test}", PROJECT / "src/StageSizing.cs",
                        PROJECT / "src/StageEngineCatalog.cs", PROJECT / "src/TankSizing.cs", PROJECT / "src/RealFuelsTanks.cs",
                        PROJECT / "tests/StageSizingChecks.cs",
                        *(f"-r:{path}" for path in game_references)], check=True)
        # Resolve game APIs without replacing Mono's own standard library with KSP's bundled one.
        for assembly in game_references:
            (Path(temporary) / assembly.name).symlink_to(assembly)
        subprocess.run(["mono", stage_test], check=True, timeout=30, env=environment)
        payload_test = Path(temporary) / "PayloadChecks.exe"
        subprocess.run([*compile_test, f"-out:{payload_test}", PROJECT / "src/PayloadSelection.cs",
                        PROJECT / "tests/PayloadChecks.cs", *(f"-r:{path}" for path in game_references)], check=True)
        subprocess.run(["mono", payload_test], check=True, timeout=30, env=environment)
        if check_argo:
            test = Path(temporary) / "ArgoChecks.exe"
            subprocess.run([*compile_test, "-nowarn:0649", f"-out:{test}",
                            PROJECT / "src/Planner.cs", *simple_sources,
                            PROJECT / "src/StageSizing.cs", PROJECT / "src/TankSizing.cs",
                            PROJECT / "src/SizingTrajectory.cs", PROJECT / "tests/ArgoChecks.cs"], check=True)
            subprocess.run(["mono", test, PROJECT / "tests/argo-1-1m.tsv", PROJECT / "tests/veles.tsv",
                           PROJECT / "tests/argo-1-2ml.tsv"], check=True, timeout=180,
                           env=environment)
    subprocess.run([sys.executable, PROJECT / "scripts/package.py"], check=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ksp-root", type=Path, required=True)
    parser.add_argument("--check-argo", action="store_true")
    args = parser.parse_args()
    build(args.ksp_root.resolve(), args.check_argo)
