"""Restore a historical MATLAB snapshot from shared P2 bytes and own additions.

Only source code is used. No original Live Script or teaching prose is needed.
Generated output is local and must not be committed to the repository.
"""
from pathlib import Path
import argparse
import hashlib
import json

ROOT = Path(__file__).resolve().parents[2]


def restore(recipe_path: Path) -> bytes:
    recipe_path = recipe_path.resolve()
    data = json.loads(recipe_path.read_text(encoding="utf-8"))
    if data["format"] != 1:
        raise ValueError("Unsupported reconstruction format")
    base_path = (ROOT / data["base"]).resolve()
    own_path = (recipe_path.parent / data["additions"]).resolve()
    if not base_path.is_relative_to(ROOT) or not own_path.is_relative_to(ROOT):
        raise ValueError("Source reference leaves the repository")
    base, own = base_path.read_bytes(), own_path.read_bytes()
    if hashlib.sha256(base).hexdigest() != data["base_sha256"]:
        raise ValueError("Shared P2 source differs from the recorded reference")
    output = bytearray()
    for operation in data["operations"]:
        if "own" in operation:
            offset, length = operation["own"]
            output.extend(own[offset:offset + length])
        else:
            for gap, (offset, length) in zip(operation["gaps"], operation["parts"]):
                output.extend(gap.encode("utf-8"))
                output.extend(base[offset:offset + length])
            output.extend(operation["gaps"][-1].encode("utf-8"))
    if hashlib.sha256(output).hexdigest() != data["original_sha256"]:
        raise ValueError("Reconstructed source does not match the recorded source")
    return bytes(output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recipe", nargs="?", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--verify-all", action="store_true")
    args = parser.parse_args()
    if args.verify_all:
        index = json.loads((ROOT / "PROJECT/Tools/Provenance/historical_source_index.json").read_text())
        for item in index["snapshots"]:
            restore(ROOT / item["recipe"])
        print(f"Verified {len(index['snapshots'])} byte-identical historical sources.")
    elif args.recipe:
        output = args.output or args.recipe.with_name(args.recipe.name.removesuffix(".recipe.json") + "_local.m")
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_bytes(restore(args.recipe))
        print(output.resolve())
    else:
        parser.error("Provide a recipe or --verify-all")


if __name__ == "__main__":
    main()
