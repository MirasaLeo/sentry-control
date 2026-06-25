from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from common import write_if_changed_with_hash


@dataclass(eq=True)
class TopicEchoField:
    cpp_type: str
    name: str
    array_size: str | None


@dataclass(eq=True)
class TopicEchoStruct:
    name: str
    fields: list[TopicEchoField]


def strip_cpp_line_comment(line: str) -> str:
    return line.split("//", 1)[0]


def parse_topic_echo_struct_name(line: str) -> str | None:
    trimmed = strip_cpp_line_comment(line).strip()
    if not trimmed.startswith("struct "):
        return None

    rest = trimmed[len("struct ") :]
    chars: list[str] = []
    for ch in rest:
        if ch.isalnum() or ch == "_":
            chars.append(ch)
        else:
            break

    return "".join(chars) or None


def parse_topic_echo_field(line: str) -> TopicEchoField | None:
    trimmed = strip_cpp_line_comment(line).strip()
    if not trimmed or trimmed in {"public:", "private:", "protected:"} or not trimmed.endswith(";"):
        return None

    declaration = trimmed[:-1].strip()
    if "=" in declaration:
        declaration = declaration.split("=", 1)[0].strip()
    if not declaration:
        return None

    open_bracket = declaration.rfind("[")
    if open_bracket != -1:
        close_rel = declaration[open_bracket + 1 :].find("]")
        if close_rel == -1:
            return None

        close_bracket = open_bracket + 1 + close_rel
        before_bracket = declaration[:open_bracket].rstrip()
        parts = before_bracket.split()
        if not parts:
            return None

        name = parts[-1]
        cpp_type = before_bracket[: len(before_bracket) - len(name)].strip()
        if not cpp_type:
            return None

        return TopicEchoField(
            cpp_type=cpp_type,
            name=name,
            array_size=declaration[open_bracket + 1 : close_bracket].strip(),
        )

    parts = declaration.split()
    if not parts:
        return None

    name = parts[-1]
    cpp_type = declaration[: len(declaration) - len(name)].strip()
    if not cpp_type:
        return None

    return TopicEchoField(cpp_type=cpp_type, name=name, array_size=None)


def parse_topic_echo_structs(content: str) -> list[TopicEchoStruct]:
    structs: list[TopicEchoStruct] = []
    pending_struct_name: str | None = None
    current_struct_name: str | None = None
    current_fields: list[TopicEchoField] = []

    for raw_line in content.splitlines():
        trimmed = strip_cpp_line_comment(raw_line).strip()
        if not trimmed:
            continue

        if pending_struct_name is not None and trimmed.startswith("{"):
            current_struct_name = pending_struct_name
            current_fields = []
            pending_struct_name = None
            if trimmed == "{":
                continue

        if current_struct_name is not None:
            if trimmed.startswith("};"):
                structs.append(TopicEchoStruct(name=current_struct_name, fields=current_fields))
                current_struct_name = None
                current_fields = []
                continue

            field = parse_topic_echo_field(trimmed)
            if field is not None:
                current_fields.append(field)
            continue

        name = parse_topic_echo_struct_name(trimmed)
        if name is not None:
            if "{" in trimmed:
                current_struct_name = name
                current_fields = []
            else:
                pending_struct_name = name

    return structs


def _parse_array_size_literal(expr: str) -> int | None:
    try:
        return int(expr.strip(), 10)
    except ValueError:
        return None


def topic_echo_array_count_field(
    struct_def: TopicEchoStruct, field: TopicEchoField
) -> str | None:
    if field.array_size is None:
        return None

    for suffix in ("_len", "_count"):
        candidate = f"{field.name}{suffix}"
        if any(other.array_size is None and other.name == candidate for other in struct_def.fields):
            return candidate

    return None


def topic_echo_array_preview(field: TopicEchoField) -> int | None:
    if field.array_size is None:
        return None

    size = _parse_array_size_literal(field.array_size)
    if size is None or size <= 16:
        return None
    return 16


def collect_registered_topic_echo_types(content: str) -> set[str]:
    macro_name = "REGISTER_TOPIC_ECHO"
    sanitized = "".join(strip_cpp_line_comment(line) + "\n" for line in content.splitlines())

    registered: set[str] = set()
    scan_from = 0
    while True:
        relative_pos = sanitized.find(macro_name, scan_from)
        if relative_pos == -1:
            break

        index = relative_pos + len(macro_name)
        while index < len(sanitized) and sanitized[index].isspace():
            index += 1

        if index >= len(sanitized) or sanitized[index] != "(":
            scan_from = index
            continue
        index += 1

        while index < len(sanitized) and sanitized[index].isspace():
            index += 1

        start = index
        while index < len(sanitized) and (sanitized[index].isalnum() or sanitized[index] == "_"):
            index += 1

        if start != index:
            registered.add(sanitized[start:index])

        scan_from = index

    return registered


def generate_topic_echo_registration(struct_def: TopicEchoStruct) -> str:
    lines: list[str] = []
    if not struct_def.fields:
        lines.append(f"REGISTER_TOPIC_ECHO({struct_def.name})")
        return "\n".join(lines) + "\n"

    lines.append(f"REGISTER_TOPIC_ECHO({struct_def.name},")
    for index, field in enumerate(struct_def.fields):
        if field.array_size is not None:
            count_field = topic_echo_array_count_field(struct_def, field)
            if count_field is not None:
                rendered_field = (
                    f"    TOPIC_ECHO_COUNTED_ARRAY_FIELD({field.name}, {count_field}, 16)"
                )
            else:
                preview = topic_echo_array_preview(field)
                if preview is not None:
                    rendered_field = (
                        f"    TOPIC_ECHO_ARRAY_FIELD_PREVIEW({field.name}, {preview})"
                    )
                else:
                    rendered_field = f"    TOPIC_ECHO_ARRAY_FIELD({field.name})"
        else:
            rendered_field = f"    TOPIC_ECHO_FIELD({field.name})"

        if index + 1 < len(struct_def.fields):
            lines.append(f"{rendered_field},")
        else:
            lines.append(f"{rendered_field})")

    return "\n".join(lines) + "\n"


def generate_topic_echo_code(
    structs: list[TopicEchoStruct], manual_registered: set[str]
) -> str:
    lines = [
        "// Auto-generated by generation_tool topic-echo.",
        "// Source: lib/topic_package/package.hpp",
        "// Types listed in topic_echo_manual.inc are skipped here.",
        "// Do not edit by hand.",
        "",
    ]

    generated_count = 0
    for struct_def in structs:
        if struct_def.name in manual_registered:
            continue
        lines.append(generate_topic_echo_registration(struct_def).rstrip("\n"))
        lines.append("")
        generated_count += 1

    if generated_count == 0:
        lines.append(
            "// No auto-generated topic echo registrations. All package.hpp structs are covered manually."
        )

    return "\n".join(lines) + "\n"


def generate_topic_echo_file(package_hpp_path: Path, manual_path: Path, out_path: Path) -> None:
    package_content = package_hpp_path.read_text()
    structs = parse_topic_echo_structs(package_content)

    if manual_path.exists():
        manual_content = manual_path.read_text()
    else:
        manual_content = ""

    manual_registered = collect_registered_topic_echo_types(manual_content)
    generated = generate_topic_echo_code(structs, manual_registered)

    out_path.parent.mkdir(parents=True, exist_ok=True)

    wrote = write_if_changed_with_hash(out_path, generated)
    if wrote:
        print(
            f"Generated: {out_path} ({len(structs)} package struct(s), {len(manual_registered)} manual registration(s))"
        )
    else:
        print(
            f"Skipped (hash unchanged): {out_path} ({len(structs)} package struct(s), {len(manual_registered)} manual registration(s))"
        )
