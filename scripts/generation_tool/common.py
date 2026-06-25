from __future__ import annotations

from pathlib import Path


HASH_DIR_NAME = "hash"
FNV_OFFSET_BASIS = 0xCBF29CE484222325
FNV_PRIME = 0x00000100000001B3


def sanitize_cpp_identifier(raw_name: str) -> str:
    name = "".join(ch if (ch.isalnum() or ch == "_") else "_" for ch in raw_name)
    if not name:
        name = "dev"
    if not (name[0].isalpha() or name[0] == "_"):
        name = f"dev_{name}"
    return name


def format_cpp_float(value: float) -> str:
    if float(value).is_integer():
        return f"{value:.1f}f"
    return f"{value}f"


def toml_cpp_token(value: object) -> str:
    if isinstance(value, str):
        return value
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        return format_cpp_float(value)
    raise RuntimeError(f"Unsupported literal for generated C++ token: {value!r}")


def _parse_u32_literal(text: str) -> int | None:
    trimmed = text.strip()
    if trimmed.startswith(("0x", "0X")):
        normalized = trimmed[2:].replace("_", "")
        try:
            return int(normalized, 16)
        except ValueError:
            return None

    normalized = trimmed.replace("_", "")
    try:
        return int(normalized, 10)
    except ValueError:
        return None


def toml_u32_value(value: object, field_name: str) -> int:
    if isinstance(value, int) and not isinstance(value, bool):
        if value < 0 or value > 0xFFFFFFFF:
            raise RuntimeError(f"{field_name} out of range for u32: {value}")
        return value

    if isinstance(value, str):
        parsed = _parse_u32_literal(value)
        if parsed is None:
            raise RuntimeError(
                f"invalid {field_name} literal '{value}', expected decimal or 0x-prefixed"
            )
        if parsed < 0 or parsed > 0xFFFFFFFF:
            raise RuntimeError(f"{field_name} out of range for u32: {value}")
        return parsed

    raise RuntimeError(f"invalid {field_name} type: {value!r}")


def _format_u32_cpp_literal(value: int) -> str:
    return f"0x{value:X}U"


def format_u32_array_initializer(values: list[int]) -> str:
    return ", ".join(_format_u32_cpp_literal(value) for value in values)


def fnv1a_64_hex(data: bytes) -> str:
    hashed = FNV_OFFSET_BASIS
    for byte in data:
        hashed ^= byte
        hashed = (hashed * FNV_PRIME) & 0xFFFFFFFFFFFFFFFF
    return f"{hashed:016x}"


def _tool_root() -> Path:
    return Path(__file__).resolve().parent


def _hash_root() -> Path:
    return _tool_root() / HASH_DIR_NAME


def _hash_sidecar_path(path: Path) -> Path:
    file_name = path.name if path.name else "generated"
    scoped = fnv1a_64_hex(str(path).encode())
    return _hash_root() / f"{file_name}.{scoped}.hash"


def _legacy_hash_sidecar_path(path: Path) -> Path:
    return path.with_name(f"{path.name}.hash")


def _compute_tool_source_hash() -> str:
    combined = bytearray()
    for path in sorted(_tool_root().glob("*.py")):
        combined.extend(path.read_bytes())
    return fnv1a_64_hex(bytes(combined))


def tool_source_hash() -> str:
    if not hasattr(tool_source_hash, "_value"):
        tool_source_hash._value = _compute_tool_source_hash()
    return tool_source_hash._value


def _tool_hash_path() -> Path:
    return _hash_root() / "tool.hash"


def _persist_tool_hash(hashed: str) -> None:
    path = _tool_hash_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(f"{hashed}\n")


def init_tool_hash() -> None:
    _persist_tool_hash(tool_source_hash())


def write_if_changed_with_hash(path: Path, content: str) -> bool:
    hash_path = _hash_sidecar_path(path)
    legacy_hash_path = _legacy_hash_sidecar_path(path)
    tool_hash = tool_source_hash()
    new_hash = fnv1a_64_hex(content.encode() + tool_hash.encode())

    hash_path.parent.mkdir(parents=True, exist_ok=True)

    if path.exists() and hash_path.exists():
        if hash_path.read_text().strip() == new_hash:
            if legacy_hash_path.exists():
                legacy_hash_path.unlink()
            return False

    path.write_text(content)
    hash_path.write_text(f"{new_hash}\n")
    _persist_tool_hash(tool_hash)
    if legacy_hash_path.exists():
        legacy_hash_path.unlink()
    return True
