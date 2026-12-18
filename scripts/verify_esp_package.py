#!/usr/bin/env python3
"""Verify ESP-IDF packed component/example archives and manifest versions."""

from __future__ import annotations

import argparse
import pathlib
import sys
import tarfile
import yaml

NAMESPACE = "tinyalg"
COMPONENTS = ("s3box_display", "s3box_audio", "s3box_imu")

ALLOWED_ROOT_FILES = {
    "CMakeLists.txt",
    "idf_component.yml",
    "LICENSE",
    "README.md",
}

ALLOWED_SRC_EXTS = {".h", ".hpp", ".c", ".cpp"}

REQUIRED_EX_FILES = {
    "demo/CMakeLists.txt",
    "demo/README.md",
    "demo/sdkconfig.defaults",
    "demo/main/CMakeLists.txt",
    "demo/main/idf_component.yml",
    "demo/main/main.c",
}


def norm_path(raw: str) -> str:
    parts = [p for p in pathlib.PurePosixPath(raw).parts if p not in ("/", ".")]
    return "/".join(parts)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--dist-dir",
        default="dist",
        type=pathlib.Path,
        help="Directory containing .tgz archives created by 'compote component pack'",
    )
    parser.add_argument(
        "--expected-tag",
        default="",
        help="Git tag name (e.g. v0.1.0 or 0.1.0) to match against manifest versions",
    )
    return parser.parse_args()


def verify_manifests(expected_tag: str) -> str:
    versions: dict[str, str] = {}
    for comp in COMPONENTS:
        yml_path = pathlib.Path("components") / comp / "idf_component.yml"
        with open(yml_path, encoding="utf-8") as f:
            meta = yaml.safe_load(f) or {}
        versions[comp] = str(meta.get("version", "")).strip()

    uniq = set(versions.values())
    if len(uniq) != 1 or "" in uniq:
        raise ValueError(f"Component version mismatch across manifests: {versions}")

    idf_ver = uniq.pop()

    # Check examples/demo/main/idf_component.yml stays aligned
    demo_yml = pathlib.Path("examples/demo/main/idf_component.yml")
    with open(demo_yml, encoding="utf-8") as f:
        demo_meta = yaml.safe_load(f) or {}
    deps = demo_meta.get("dependencies") or {}

    expected_spec = f"^{idf_ver}"
    for comp in COMPONENTS:
        key = f"{NAMESPACE}/{comp}"
        entry = deps.get(key)
        if not isinstance(entry, dict):
            raise ValueError(f"{demo_yml}: missing dependency entry '{key}'")
        if str(entry.get("version", "")).strip() != expected_spec:
            raise ValueError(
                f"{demo_yml}: '{key}' version is '{entry.get('version')}', expected '{expected_spec}'"
            )
        expected_override = f"../../../components/{comp}"
        if str(entry.get("override_path", "")).strip() != expected_override:
            raise ValueError(
                f"{demo_yml}: '{key}' override_path is '{entry.get('override_path')}', "
                f"expected '{expected_override}'"
            )

    if expected_tag.strip():
        raw_tag = expected_tag.strip()
        tag_ver = raw_tag.removeprefix("v")
        if idf_ver != tag_ver:
            raise ValueError(
                f"Tag mismatch: git tag ({raw_tag}) != idf_component.yml ({idf_ver})"
            )
        print(f"OK: Tag and all component manifests matched ({idf_ver})")
    else:
        print(f"OK: All component and demo manifests matched ({idf_ver})")

    return idf_ver


def verify_component_archive(dist_dir: pathlib.Path, comp: str) -> None:
    comp_archives = sorted(
        p for p in dist_dir.glob(f"{comp}_*.tgz") if not p.name.endswith("_examples.tgz")
    )
    if len(comp_archives) != 1:
        raise ValueError(f"Expected 1 archive for {comp}, found: {comp_archives}")

    with tarfile.open(comp_archives[0], "r:gz") as tf:
        comp_files = {norm_path(m.name) for m in tf.getmembers() if m.isfile()}

    print(f"Packed files in {comp_archives[0].name}:")
    for name in sorted(comp_files):
        print(f"  {name}")

    required_files = {
        "CMakeLists.txt",
        "idf_component.yml",
        "LICENSE",
        "README.md",
        f"{comp}.c",
        f"include/{comp}.h",
    }

    missing = sorted(required_files - comp_files)
    if missing:
        raise ValueError(f"{comp}: missing required files in archive: {missing}")

    unexpected: list[str] = []
    for f in sorted(comp_files):
        p = pathlib.PurePosixPath(f)
        if any(part.startswith(".") for part in p.parts):
            unexpected.append(f)
        elif len(p.parts) == 1:
            if p.parts[0] not in ALLOWED_ROOT_FILES and p.suffix.lower() not in ALLOWED_SRC_EXTS:
                unexpected.append(f)
        else:
            if p.parts[0] not in ("include", "src") or p.suffix.lower() not in ALLOWED_SRC_EXTS:
                unexpected.append(f)

    if unexpected:
        raise ValueError(f"{comp}: unexpected files in archive: {unexpected}")


def verify_examples_archive(dist_dir: pathlib.Path) -> None:
    all_ex_archives = sorted(dist_dir.glob("*_examples.tgz"))
    disp_ex_archives = sorted(dist_dir.glob("s3box_display_*_examples.tgz"))

    if len(all_ex_archives) != 1 or all_ex_archives != disp_ex_archives:
        raise ValueError(
            f"Expected exactly 1 examples archive (s3box_display_*_examples.tgz), "
            f"found: {all_ex_archives}"
        )

    with tarfile.open(disp_ex_archives[0], "r:gz") as tf:
        ex_files = {norm_path(m.name) for m in tf.getmembers() if m.isfile()}

    print(f"Packed files in {disp_ex_archives[0].name}:")
    for name in sorted(ex_files):
        print(f"  {name}")

    ex_rel_files: set[str] = set()
    for f in ex_files:
        parts = pathlib.PurePosixPath(f).parts
        if parts[0] == "demo":
            ex_rel_files.add("/".join(parts))
        elif len(parts) > 1:
            ex_rel_files.add("/".join(parts[1:]))
        else:
            ex_rel_files.add(f)

    if ex_rel_files != REQUIRED_EX_FILES:
        missing_ex = sorted(REQUIRED_EX_FILES - ex_rel_files)
        extra_ex = sorted(ex_rel_files - REQUIRED_EX_FILES)
        raise ValueError(
            f"Examples archive mismatch (missing={missing_ex}, unexpected={extra_ex})"
        )


def main() -> int:
    args = parse_args()
    try:
        verify_manifests(args.expected_tag)
        for comp in COMPONENTS:
            verify_component_archive(args.dist_dir, comp)
        verify_examples_archive(args.dist_dir)
    except (OSError, ValueError, yaml.YAMLError, tarfile.TarError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1

    print("OK: All component and example archives verified.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
