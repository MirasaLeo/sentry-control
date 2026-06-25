from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

from common import write_if_changed_with_hash

try:
    import tomllib
except ModuleNotFoundError:  # pragma: no cover
    import tomli as tomllib


@dataclass
class ParamValue:
    value: object
    use_hex: bool


@dataclass
class ParamInstance:
    fields: dict[str, ParamValue]
    use_constexpr: bool


@dataclass
class ConfigFile:
    name: str
    groups: dict[str, dict[str, ParamInstance]]


@dataclass
class HexHints:
    instance_hex_fields: set[str] = field(default_factory=set)
    default_hex_fields: set[str] = field(default_factory=set)


def _sorted_dict(mapping: dict[str, object]) -> dict[str, object]:
    return {key: mapping[key] for key in sorted(mapping)}


def hex_field_key(category: str, instance: str, field_name: str) -> str:
    if not instance:
        return f"{category}::{field_name}"
    return f"{category}::{instance}::{field_name}"


def default_hex_key(category: str, field_name: str) -> str:
    return f"{category}::{field_name}"


def parse_hex_literal(text: str) -> int | None:
    trimmed = text.strip()
    if not trimmed.startswith(("0x", "0X")):
        return None
    normalized = trimmed[2:].replace("_", "")
    try:
        return int(normalized, 16)
    except ValueError:
        return None


def parse_table_header(line: str) -> tuple[bool, str, str] | None:
    stripped = line.strip()
    if stripped.startswith("[[") and stripped.endswith("]]"):
        inner = stripped[2:-2]
    elif stripped.startswith("[") and stripped.endswith("]"):
        inner = stripped[1:-1]
    else:
        return None

    segments = [segment.strip() for segment in inner.split(".") if segment.strip()]
    if not segments:
        return None

    if segments[0] == "default":
        is_default = True
        start_idx = 1
    else:
        is_default = False
        start_idx = 0

    if start_idx >= len(segments):
        return None

    category = segments[start_idx]
    instance = ".".join(segments[start_idx + 1 :]) if len(segments) > start_idx + 1 else ""
    return is_default, category, instance


def collect_hex_hints(content: str) -> HexHints:
    hints = HexHints()

    current_category = ""
    current_instance = ""
    current_is_default = False

    for raw_line in content.splitlines():
        line = raw_line.split("#", 1)[0].strip()
        if not line:
            continue

        parsed_header = parse_table_header(line)
        if parsed_header is not None:
            current_is_default, current_category, current_instance = parsed_header
            continue

        if "=" not in line or not current_category:
            continue

        left, right = line.split("=", 1)
        field_name = left.strip()
        if not field_name:
            continue

        token = right.strip().rstrip(";").strip()
        unquoted = token.strip("\"'")
        if not unquoted.startswith(("0x", "0X")):
            continue

        if current_is_default:
            hints.default_hex_fields.add(default_hex_key(current_category, field_name))
        else:
            hints.instance_hex_fields.add(
                hex_field_key(current_category, current_instance, field_name)
            )

    return hints


def table_to_param_values(
    category: str,
    instance: str,
    table: dict[str, object],
    hints: HexHints,
    is_default: bool,
) -> tuple[dict[str, ParamValue], bool]:
    out: dict[str, ParamValue] = {}
    use_constexpr = False

    for field_name, value in table.items():
        if not is_default and field_name == "variable":
            use_constexpr = isinstance(value, str) and value.lower() == "n"
            continue

        if is_default:
            use_hex = default_hex_key(category, field_name) in hints.default_hex_fields
        else:
            use_hex = hex_field_key(category, instance, field_name) in hints.instance_hex_fields

        if use_hex and isinstance(value, str):
            parsed = parse_hex_literal(value)
            if parsed is not None:
                value = parsed

        out[field_name] = ParamValue(value=value, use_hex=use_hex)

    return _sorted_dict(out), use_constexpr


def merge_with_default(
    defaults: dict[str, dict[str, ParamValue]],
    category: str,
    instance: dict[str, ParamValue],
) -> dict[str, ParamValue]:
    if category not in defaults:
        return _sorted_dict(instance)

    merged = dict(defaults[category])
    merged.update(instance)
    return _sorted_dict(merged)


def parse_config(name: str, content: str) -> ConfigFile:
    table = tomllib.loads(content)
    hex_hints = collect_hex_hints(content)

    defaults: dict[str, dict[str, ParamValue]] = {}
    default_table = table.get("default")
    if isinstance(default_table, dict):
        for cat_name, cat_val in default_table.items():
            if isinstance(cat_val, dict):
                fields, _ = table_to_param_values(cat_name, "", cat_val, hex_hints, True)
                defaults[cat_name] = fields
            elif isinstance(cat_val, list) and cat_val and isinstance(cat_val[0], dict):
                fields, _ = table_to_param_values(cat_name, "", cat_val[0], hex_hints, True)
                defaults[cat_name] = fields
    defaults = _sorted_dict(defaults)

    groups: dict[str, dict[str, ParamInstance]] = {}

    for key, value in table.items():
        if key == "default":
            continue

        if isinstance(value, dict):
            all_sub = bool(value) and all(
                isinstance(sub_value, (dict, list)) for sub_value in value.values()
            )

            if all_sub:
                category: dict[str, ParamInstance] = {}
                for inst_name, inst_val in value.items():
                    if isinstance(inst_val, dict):
                        instance_values, use_constexpr = table_to_param_values(
                            key, inst_name, inst_val, hex_hints, False
                        )
                        merged = merge_with_default(defaults, key, instance_values)
                        category[inst_name] = ParamInstance(
                            fields=merged, use_constexpr=use_constexpr
                        )
                    elif isinstance(inst_val, list) and inst_val and isinstance(inst_val[0], dict):
                        instance_values, use_constexpr = table_to_param_values(
                            key, inst_name, inst_val[0], hex_hints, False
                        )
                        merged = merge_with_default(defaults, key, instance_values)
                        category[inst_name] = ParamInstance(
                            fields=merged, use_constexpr=use_constexpr
                        )
                groups[key] = _sorted_dict(category)
            else:
                instance_values, use_constexpr = table_to_param_values(
                    key, "", value, hex_hints, False
                )
                merged = merge_with_default(defaults, key, instance_values)
                groups[key] = {
                    "": ParamInstance(fields=merged, use_constexpr=use_constexpr)
                }
        elif isinstance(value, list):
            category = {}
            if len(value) == 1 and isinstance(value[0], dict):
                instance_values, use_constexpr = table_to_param_values(
                    key, "", value[0], hex_hints, False
                )
                merged = merge_with_default(defaults, key, instance_values)
                category[""] = ParamInstance(fields=merged, use_constexpr=use_constexpr)
            else:
                for index, item in enumerate(value):
                    if not isinstance(item, dict):
                        continue
                    instance_name = f"_{index}"
                    instance_values, use_constexpr = table_to_param_values(
                        key, instance_name, item, hex_hints, False
                    )
                    merged = merge_with_default(defaults, key, instance_values)
                    category[instance_name] = ParamInstance(
                        fields=merged, use_constexpr=use_constexpr
                    )
            groups[key] = _sorted_dict(category)

    return ConfigFile(name=name, groups=_sorted_dict(groups))


def format_value(param_value: ParamValue) -> str:
    value = param_value.value
    if isinstance(value, bool):
        return "true" if value else "false"

    if isinstance(value, float):
        rendered = str(value)
        if "." in rendered or "e" in rendered or "E" in rendered:
            return f"{rendered}f"
        return f"{rendered}.0f"

    if isinstance(value, int):
        if param_value.use_hex and value >= 0:
            return f"0x{value:X}"
        return str(value)

    if isinstance(value, str):
        if param_value.use_hex:
            parsed = parse_hex_literal(value)
            if parsed is not None:
                return f"0x{parsed:X}"
        return f"\"{value}\""

    return f"/* unsupported: {value} */"


def cpp_type(param_value: ParamValue) -> str:
    value = param_value.value
    if isinstance(value, bool):
        return "bool"
    if isinstance(value, float):
        return "float"
    if isinstance(value, int):
        return "int"
    if isinstance(value, str):
        return "const char*"
    return "/* unknown */"


def param_meta_value_type(param_value: ParamValue) -> str:
    value = param_value.value
    if isinstance(value, bool):
        return "ValueType::kBool"
    if isinstance(value, float):
        return "ValueType::kFloat"
    if isinstance(value, int):
        return "ValueType::kInt"
    if isinstance(value, str):
        return "ValueType::kString"
    return "ValueType::kString"


def param_meta_formatter(param_value: ParamValue) -> str:
    value = param_value.value
    if isinstance(value, bool):
        return "format_entry_value<bool>"
    if isinstance(value, float):
        return "format_entry_value<float>"
    if isinstance(value, int):
        return "format_entry_value<int>"
    if isinstance(value, str):
        return "format_entry_value<const char*>"
    return "format_entry_value<const char*>"


def param_meta_setter(param_value: ParamValue, read_only: bool) -> str:
    if read_only:
        return "nullptr"

    value = param_value.value
    if isinstance(value, bool):
        return "set_entry_value<bool>"
    if isinstance(value, float):
        return "set_entry_value<float>"
    if isinstance(value, int):
        return "set_entry_value<int>"
    if isinstance(value, str):
        return "nullptr"
    return "nullptr"


def param_entry_path(
    config_name: str, category: str, instance_name: str | None, field_name: str
) -> str:
    if instance_name is None:
        return f"{config_name}.{category}.{field_name}"
    return f"{config_name}.{category}.{instance_name}.{field_name}"


def param_value_pointer_expr(
    config_name: str,
    category: str,
    instance_name: str | None,
    field_name: str,
    read_only: bool,
) -> str:
    if instance_name is not None and read_only:
        return f"&param::{config_name}::{category}::{instance_name}_t::{field_name}"
    if instance_name is not None and not read_only:
        return f"&param::{config_name}::{category}::{instance_name}.{field_name}"
    if read_only:
        return f"&param::{config_name}::{category}_t::{field_name}"
    return f"&param::{config_name}::{category}.{field_name}"


def _join_lines(lines: list[str]) -> str:
    return "\n".join(lines) + "\n"


def generate_param_hpp(configs: list[ConfigFile]) -> str:
    lines = [
        "#pragma once",
        "",
        "/// @file param_generated.hpp",
        "/// @brief Auto-generated parameter constants from TOML config files.",
        "/// @note DO NOT EDIT - generated by gen_param_hpp",
        "",
    ]

    for config in configs:
        lines.append(f"namespace param::{config.name} {{")
        lines.append("")

        for category in sorted(config.groups):
            instances = config.groups[category]
            if len(instances) == 1 and "" in instances:
                instance = instances[""]
                struct_name = category
                lines.append(f"    struct {struct_name}_t {{")
                for field_name in sorted(instance.fields):
                    value = instance.fields[field_name]
                    if instance.use_constexpr:
                        lines.append(
                            f"        static constexpr {cpp_type(value)} {field_name} = {format_value(value)};"
                        )
                    else:
                        lines.append(
                            f"        {cpp_type(value)} {field_name} = {format_value(value)};"
                        )
                lines.append("    };")
                if instance.use_constexpr:
                    lines.append(f"    inline constexpr {struct_name}_t {struct_name} {{}};")
                else:
                    lines.append(f"    inline {struct_name}_t {struct_name} {{}};")
                lines.append("")
            else:
                lines.append(f"    namespace {category} {{")
                for inst_name in sorted(instances):
                    fields = instances[inst_name]
                    name = "value" if inst_name == "" else inst_name
                    lines.append(f"        struct {name}_t {{")
                    for field_name in sorted(fields.fields):
                        value = fields.fields[field_name]
                        if fields.use_constexpr:
                            lines.append(
                                f"            static constexpr {cpp_type(value)} {field_name} = {format_value(value)};"
                            )
                        else:
                            lines.append(
                                f"            {cpp_type(value)} {field_name} = {format_value(value)};"
                            )
                    lines.append("        };")
                    if fields.use_constexpr:
                        lines.append(f"        inline constexpr {name}_t {name} {{}};")
                    else:
                        lines.append(f"        inline {name}_t {name} {{}};")
                    lines.append("")

                lines.append(f"    }} // namespace {category}")
                lines.append("")

        lines.append(f"}} // namespace param::{config.name}")
        lines.append("")

    return _join_lines(lines)


def generate_param_registry_hpp(configs: list[ConfigFile]) -> str:
    lines = [
        "#pragma once",
        "",
        "/// @file param_registry_generated.hpp",
        "/// @brief Auto-generated shell registry for parameters defined in TOML config files.",
        "/// @note DO NOT EDIT - generated by gen_param_hpp",
        "",
        "#include <cstddef>",
        "#include <cstdio>",
        "#include <cstdlib>",
        "#include <cstring>",
        "#include <cerrno>",
        "",
        "#include \"param_generated.hpp\"",
        "",
        "namespace param::meta {",
        "",
        "enum class ValueType {",
        "    kInt,",
        "    kFloat,",
        "    kBool,",
        "    kString",
        "};",
        "",
        "struct Entry {",
        "    const char* path;",
        "    ValueType type;",
        "    bool read_only;",
        "    const void* value_ptr;",
        "    void (*format)(const void* value_ptr, char* buffer, std::size_t size);",
        "    bool (*set)(const void* value_ptr, const char* text);",
        "",
        "    bool writable() const",
        "    {",
        "        return !read_only && set != nullptr;",
        "    }",
        "};",
        "",
        "inline bool equals_ignore_ascii_case(const char* lhs, const char* rhs)",
        "{",
        "    if (lhs == nullptr || rhs == nullptr) {",
        "        return lhs == rhs;",
        "    }",
        "",
        "    while (*lhs != '\\0' && *rhs != '\\0') {",
        "        char a = *lhs;",
        "        char b = *rhs;",
        "        if (a >= 'A' && a <= 'Z') {",
        "            a = static_cast<char>(a - 'A' + 'a');",
        "        }",
        "        if (b >= 'A' && b <= 'Z') {",
        "            b = static_cast<char>(b - 'A' + 'a');",
        "        }",
        "        if (a != b) {",
        "            return false;",
        "        }",
        "        ++lhs;",
        "        ++rhs;",
        "    }",
        "",
        "    return *lhs == *rhs;",
        "}",
        "",
        "template <typename T>",
        "inline void format_entry_value(const void* value_ptr, char* buffer, std::size_t size);",
        "",
        "template <>",
        "inline void format_entry_value<float>(const void* value_ptr, char* buffer, std::size_t size)",
        "{",
        "    const auto value = *static_cast<const float*>(value_ptr);",
        "    std::snprintf(buffer, size, \"%.6g\", static_cast<double>(value));",
        "}",
        "",
        "template <>",
        "inline void format_entry_value<int>(const void* value_ptr, char* buffer, std::size_t size)",
        "{",
        "    std::snprintf(buffer, size, \"%d\", *static_cast<const int*>(value_ptr));",
        "}",
        "",
        "template <>",
        "inline void format_entry_value<bool>(const void* value_ptr, char* buffer, std::size_t size)",
        "{",
        "    std::snprintf(buffer, size, \"%s\", *static_cast<const bool*>(value_ptr) ? \"true\" : \"false\");",
        "}",
        "",
        "template <>",
        "inline void format_entry_value<const char*>(const void* value_ptr, char* buffer, std::size_t size)",
        "{",
        "    const auto value = *static_cast<const char* const*>(value_ptr);",
        "    std::snprintf(buffer, size, \"%s\", value != nullptr ? value : \"(null)\");",
        "}",
        "",
        "template <typename T>",
        "inline bool set_entry_value(const void* value_ptr, const char* text);",
        "",
        "template <>",
        "inline bool set_entry_value<float>(const void* value_ptr, const char* text)",
        "{",
        "    if (text == nullptr) {",
        "        return false;",
        "    }",
        "    char* end = nullptr;",
        "    errno = 0;",
        "    const float value = std::strtof(text, &end);",
        "    if (end == text || *end != '\\0' || errno == ERANGE) {",
        "        return false;",
        "    }",
        "    *const_cast<float*>(static_cast<const float*>(value_ptr)) = value;",
        "    return true;",
        "}",
        "",
        "template <>",
        "inline bool set_entry_value<int>(const void* value_ptr, const char* text)",
        "{",
        "    if (text == nullptr) {",
        "        return false;",
        "    }",
        "    char* end = nullptr;",
        "    errno = 0;",
        "    const long value = std::strtol(text, &end, 0);",
        "    if (end == text || *end != '\\0' || errno == ERANGE) {",
        "        return false;",
        "    }",
        "    *const_cast<int*>(static_cast<const int*>(value_ptr)) = static_cast<int>(value);",
        "    return true;",
        "}",
        "",
        "template <>",
        "inline bool set_entry_value<bool>(const void* value_ptr, const char* text)",
        "{",
        "    if (text == nullptr) {",
        "        return false;",
        "    }",
        "    bool value = false;",
        "    if (equals_ignore_ascii_case(text, \"1\") || equals_ignore_ascii_case(text, \"true\") || equals_ignore_ascii_case(text, \"on\") || equals_ignore_ascii_case(text, \"yes\")) {",
        "        value = true;",
        "    } else if (equals_ignore_ascii_case(text, \"0\") || equals_ignore_ascii_case(text, \"false\") || equals_ignore_ascii_case(text, \"off\") || equals_ignore_ascii_case(text, \"no\")) {",
        "        value = false;",
        "    } else {",
        "        return false;",
        "    }",
        "    *const_cast<bool*>(static_cast<const bool*>(value_ptr)) = value;",
        "    return true;",
        "}",
        "",
        "inline constexpr Entry kEntries[] = {",
    ]

    for config in configs:
        for category in sorted(config.groups):
            instances = config.groups[category]
            if len(instances) == 1 and "" in instances:
                instance = instances[""]
                for field_name in sorted(instance.fields):
                    value = instance.fields[field_name]
                    lines.append(
                        "    { "
                        f"\"{param_entry_path(config.name, category, None, field_name)}\", "
                        f"{param_meta_value_type(value)}, "
                        f"{'true' if instance.use_constexpr else 'false'}, "
                        f"{param_value_pointer_expr(config.name, category, None, field_name, instance.use_constexpr)}, "
                        f"{param_meta_formatter(value)}, "
                        f"{param_meta_setter(value, instance.use_constexpr)} "
                        "},"
                    )
            else:
                for inst_name in sorted(instances):
                    fields = instances[inst_name]
                    entry_name = "value" if inst_name == "" else inst_name
                    for field_name in sorted(fields.fields):
                        value = fields.fields[field_name]
                        lines.append(
                            "    { "
                            f"\"{param_entry_path(config.name, category, entry_name, field_name)}\", "
                            f"{param_meta_value_type(value)}, "
                            f"{'true' if fields.use_constexpr else 'false'}, "
                            f"{param_value_pointer_expr(config.name, category, entry_name, field_name, fields.use_constexpr)}, "
                            f"{param_meta_formatter(value)}, "
                            f"{param_meta_setter(value, fields.use_constexpr)} "
                            "},"
                        )

    lines.extend(
        [
            "};",
            "",
            "inline constexpr std::size_t kEntryCount = sizeof(kEntries) / sizeof(kEntries[0]);",
            "",
            "inline const Entry* find_entry(const char* path)",
            "{",
            "    if (path == nullptr) {",
            "        return nullptr;",
            "    }",
            "    for (std::size_t i = 0; i < kEntryCount; ++i) {",
            "        if (std::strcmp(kEntries[i].path, path) == 0) {",
            "            return &kEntries[i];",
            "        }",
            "    }",
            "    return nullptr;",
            "}",
            "} // namespace param::meta",
        ]
    )

    return _join_lines(lines)


def print_usage(program: str) -> None:
    print(
        "Usage:\n"
        f"  {program} topic-echo <package_hpp> <manual_inc> <output_inc>\n"
        "\n"
        f"  {program} <param_dir> <can_toml> <output_dir>\n"
        f"  {program} <param_dir> <can_toml> <task_toml> <param_out_dir> <can_out_dir> <task_out_dir>\n"
        "\n"
        "Topic-echo mode generates default `REGISTER_TOPIC_ECHO(...)` entries for\n"
        "structs in `package.hpp` that are not already present in `manual_inc`.\n"
        "\n"
        "Legacy mode generates `param_generated.hpp` and `can_generated.*` into one directory.\n"
        "Full mode additionally generates `task_generated.*` into its own directory.",
        file=__import__("sys").stderr,
    )


def collect_param_configs(param_dir: Path) -> list[ConfigFile]:
    param_paths = sorted(
        path
        for path in param_dir.iterdir()
        if path.is_file() and path.suffix.lower() == ".toml"
    )

    if not param_paths:
        raise RuntimeError(f"No TOML files found in {param_dir}")

    configs: list[ConfigFile] = []
    for path in param_paths:
        stem = path.stem
        content = path.read_text()
        configs.append(parse_config(stem, content))

    return configs


def generate_param_files(param_dir: Path, out_dir: Path) -> None:
    configs = collect_param_configs(param_dir)
    hpp = generate_param_hpp(configs)
    registry_hpp = generate_param_registry_hpp(configs)

    out_dir.mkdir(parents=True, exist_ok=True)

    out_path = out_dir / "param_generated.hpp"
    wrote_param = write_if_changed_with_hash(out_path, hpp)

    registry_out_path = out_dir / "param_registry_generated.hpp"
    wrote_registry = write_if_changed_with_hash(registry_out_path, registry_hpp)

    if wrote_param or wrote_registry:
        print(f"Generated: {out_path} and {registry_out_path}")
    else:
        print(f"Skipped (hash unchanged): {out_path} and {registry_out_path}")
