"""Paths shared by the portable ISC experiment runners."""
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RTL = ROOT / "rtl"
BUILD = Path(os.environ.get("ISC_BUILD_DIR", ROOT / "build")).expanduser().resolve()
CV32_ROOT = Path(os.environ.get("CV32E40P_DIR", ROOT / "deps/cv32e40p")).expanduser().resolve()
RISCV_PREFIX = os.environ.get("RISCV_PREFIX", "riscv32-unknown-elf-")


def receipt_path(filename):
    directory = BUILD / "results"
    directory.mkdir(parents=True, exist_ok=True)
    return directory / filename


def require_cv32():
    if not (CV32_ROOT / "rtl/cv32e40p_core.sv").is_file():
        raise SystemExit("Set CV32E40P_DIR to a CV32E40P checkout. See README.md.")
