from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from common import format_cpp_float
from common import format_u32_array_initializer
from common import sanitize_cpp_identifier
from common import toml_cpp_token
from common import toml_u32_value
from common import write_if_changed_with_hash

try:
    import tomllib
except ModuleNotFoundError:  # pragma: no cover
    import tomli as tomllib


@dataclass
class CanDevice:
    name: str
    dev_type: str
    interface: object
    receive_id: object
    transmit_id: object
    ratio: float | None = None
    init_position: float | None = None
    phi_f: float | None = None

    @classmethod
    def from_dict(cls, data: dict[str, object]) -> "CanDevice":
        return cls(
            name=data["name"],
            dev_type=data["type"],
            interface=data["interface"],
            receive_id=data["receive_id"],
            transmit_id=data["transmit_id"],
            ratio=data.get("ratio"),
            init_position=data.get("init_position"),
            phi_f=data.get("phi_f"),
        )

    def which_can(self) -> int:
        if isinstance(self.interface, int) and not isinstance(self.interface, bool):
            parsed = self.interface
        elif isinstance(self.interface, str):
            digits = "".join(ch for ch in self.interface if ch.isdigit())
            parsed = int(digits) if digits else 0
        else:
            parsed = 0

        if 1 <= parsed <= 3:
            return parsed

        raise RuntimeError(
            f"invalid can_devices.interface for '{self.name}', expected 1/2/3"
        )

    def receive_id_literal(self) -> str:
        return toml_cpp_token(self.receive_id)

    def transmit_id_literal(self) -> str:
        return toml_cpp_token(self.transmit_id)

    def transmit_id_u32(self) -> int:
        return toml_u32_value(self.transmit_id, "can_devices.transmit_id")


@dataclass
class RenderedCanDevice:
    name: str
    dev_type: str
    enum_name: str
    motor_ident: str
    which_can: int
    receive_id_literal: str
    transmit_id_literal: str
    transmit_id_value: int
    ratio: float
    init_position: float
    phi_f: float | None
    board_can_type: str | None


def validate_can_type(dev_type: str) -> None:
    valid = dev_type in {
        "LK_MOTOR_9025",
        "DJI_MOTOR_6020",
        "DJI_MOTOR_3508",
        "DJI_MOTOR_2006",
        "DM_MOTOR_4310",
        "CAP",
        "BOARD",
    }
    if not valid:
        raise RuntimeError(f"Unsupported can_devices.type='{dev_type}'")


def can_motor_class(dev_type: str) -> str | None:
    if dev_type in {"DJI_MOTOR_6020", "DJI_MOTOR_3508", "DJI_MOTOR_2006"}:
        return "module::can_motor::dji::Motor"
    if dev_type == "DM_MOTOR_4310":
        return "module::can_motor::dm::Motor"
    return None


def is_cap_type(dev_type: str) -> bool:
    return dev_type == "CAP"


def is_board_type(dev_type: str) -> bool:
    return dev_type == "BOARD"


def board_can_type(name: str) -> str:
    return "SLAVE" if "slave" in name.lower() else "HOST"


def board_publisher_info_type(board_type: str) -> str:
    if board_type == "HOST":
        return "module::board::SlaveToHost"
    if board_type == "SLAVE":
        return "module::board::HostToSlave"
    raise RuntimeError(f"Invalid board_can_type: {board_type}")


def render_can_devices(devices: list[CanDevice]) -> list[RenderedCanDevice]:
    used_names: dict[str, int] = {}
    rendered: list[RenderedCanDevice] = []

    for dev in devices:
        validate_can_type(dev.dev_type)

        base_name = sanitize_cpp_identifier(dev.name)
        if base_name in used_names:
            used_names[base_name] += 1
            enum_name = f"{base_name}_{used_names[base_name]}"
        else:
            used_names[base_name] = 0
            enum_name = base_name

        if dev.dev_type == "DM_MOTOR_4310":
            if dev.phi_f is None:
                raise RuntimeError(
                    f"missing can_devices.phi_f for '{dev.name}' of type '{dev.dev_type}'"
                )
            phi_f = dev.phi_f
        else:
            phi_f = dev.phi_f

        rendered.append(
            RenderedCanDevice(
                name=dev.name,
                dev_type=dev.dev_type,
                enum_name=enum_name,
                motor_ident=f"motor_{enum_name}",
                which_can=dev.which_can(),
                receive_id_literal=dev.receive_id_literal(),
                transmit_id_literal=dev.transmit_id_literal(),
                transmit_id_value=dev.transmit_id_u32(),
                ratio=1.0 if dev.ratio is None else dev.ratio,
                init_position=0.0 if dev.init_position is None else dev.init_position,
                phi_f=phi_f,
                board_can_type=board_can_type(dev.name) if is_board_type(dev.dev_type) else None,
            )
        )

    return rendered


def collect_unique_transmit_ids_by_interface(
    devices: list[RenderedCanDevice], interface: int
) -> list[int]:
    seen: set[int] = set()
    ids: list[int] = []
    for dev in devices:
        if dev.which_can != interface:
            continue
        if dev.transmit_id_value not in seen:
            seen.add(dev.transmit_id_value)
            ids.append(dev.transmit_id_value)
    return ids


def _append_motor_dispatch(lines: list[str], dev: RenderedCanDevice) -> None:
    lines.extend(
        [
            f"    module::static_dispatch::CanEntry {{ {dev.receive_id_literal}, [](const struct can_frame& frame) {{",
            f"                                           {dev.motor_ident}.can_data_solve(frame);",
            f"                                           {dev.motor_ident}.update_info();",
            f"                                           app::MotorInfo info {{ {dev.motor_ident}.motor_angle_, {dev.motor_ident}.delta_angle_, {dev.motor_ident}.motor_vel_, {dev.motor_ident}.motor_torque_, {dev.motor_ident}.temperature_ }};",
            f"                                           motor_pub_{dev.enum_name}.publish(info);",
        ]
    )


def _append_cap_dispatch(lines: list[str], dev: RenderedCanDevice, single: bool) -> None:
    lines.append(
        f"    module::static_dispatch::CanEntry {{ {dev.receive_id_literal}, [](const struct can_frame& frame) {{"
    )
    if single:
        lines.append(f"                                           cap_{dev.enum_name}.new_can_solve(frame);")
    else:
        lines.append(f"                                           if(cap_{dev.enum_name}.can_solve_callback_) {{")
        lines.append(f"                                               cap_{dev.enum_name}.can_solve_callback_(frame);")
        lines.append("                                               ")
    lines.extend(
        [
            f"                                           app::CapInfo info {{ cap_{dev.enum_name}.new_feedback.statusCode, cap_{dev.enum_name}.real_feedback.chassisPower, cap_{dev.enum_name}.real_feedback.refereePower, cap_{dev.enum_name}.real_feedback.chassisPowerLimit, cap_{dev.enum_name}.new_feedback.capEnergy }};",
            f"                                           cap_pub_{dev.enum_name}.publish(info);",
        ]
    )


def _append_board_dispatch(lines: list[str], dev: RenderedCanDevice) -> None:
    board_type = dev.board_can_type
    assert board_type is not None
    info_type = board_publisher_info_type(board_type)
    lines.extend(
        [
            f"    module::static_dispatch::CanEntry {{ {dev.receive_id_literal}, [](const struct can_frame& frame) {{",
            f"                                           board_{dev.enum_name}.can_data_solve(frame);",
            f"                                           auto& data = std::get<{info_type}>(board_{dev.enum_name}.rx_data());",
            f"                                           board_pub_{dev.enum_name}.publish(data);",
        ]
    )


def write_dispatch_table(
    lines: list[str], table_name: str, devices: list[RenderedCanDevice]
) -> None:
    count = len(devices)
    if count == 0:
        lines.append(
            f"constinit module::static_dispatch::CanDispatchTable<0> {table_name}(std::array<module::static_dispatch::CanEntry, 0> {{}});"
        )
        lines.append("")
        return

    if count == 1:
        dev = devices[0]
        lines.append(
            f"constinit module::static_dispatch::CanDispatchTable<1> {table_name}("
        )
        if can_motor_class(dev.dev_type) is not None:
            _append_motor_dispatch(lines, dev)
            lines.append("                                       } });")
        elif is_cap_type(dev.dev_type):
            _append_cap_dispatch(lines, dev, single=True)
            lines.append("                                       } });")
        elif is_board_type(dev.dev_type):
            _append_board_dispatch(lines, dev)
            lines.append("                                       } });")
        else:
            lines.append(
                f"    module::static_dispatch::CanEntry {{ {dev.receive_id_literal}, nullptr }});"
            )
        lines.append("")
        return

    lines.append(
        f"constinit module::static_dispatch::CanDispatchTable<{count}> {table_name}("
    )
    for index, dev in enumerate(devices):
        if can_motor_class(dev.dev_type) is not None:
            _append_motor_dispatch(lines, dev)
            lines.append("                                       } }" + ("," if index + 1 < count else ""))
        elif is_cap_type(dev.dev_type):
            _append_cap_dispatch(lines, dev, single=False)
            lines.append("                                       } } }" + ("," if index + 1 < count else ""))
        elif is_board_type(dev.dev_type):
            _append_board_dispatch(lines, dev)
            lines.append("                                       } }" + ("," if index + 1 < count else ""))
        else:
            suffix = "," if index + 1 < count else ""
            lines.append(
                f"    module::static_dispatch::CanEntry {{ {dev.receive_id_literal}, nullptr }}{suffix}"
            )
    lines.append(");")
    lines.append("")


def motor_constructor_args(dev: RenderedCanDevice) -> str | None:
    if dev.dev_type in {"DJI_MOTOR_6020", "DJI_MOTOR_3508", "DJI_MOTOR_2006"}:
        return (
            f"CanType::{dev.dev_type}, {dev.receive_id_literal}, "
            f"{format_cpp_float(dev.ratio)}, {format_cpp_float(dev.init_position)}"
        )
    if dev.dev_type == "DM_MOTOR_4310":
        assert dev.phi_f is not None
        return (
            f"CanType::{dev.dev_type}, {dev.receive_id_literal}, "
            f"{format_cpp_float(dev.ratio)}, {format_cpp_float(dev.phi_f)}, "
            f"{format_cpp_float(dev.init_position)}"
        )
    return None


def _join_lines(lines: list[str]) -> str:
    return "\n".join(lines) + "\n"


def generate_can_code(devices: list[CanDevice]) -> tuple[str, str]:
    rendered = render_can_devices(devices)
    total_count = len(rendered)

    can1_devices = [dev for dev in rendered if dev.which_can == 1]
    can2_devices = [dev for dev in rendered if dev.which_can == 2]
    can3_devices = [dev for dev in rendered if dev.which_can == 3]
    can1_transmit_ids = collect_unique_transmit_ids_by_interface(rendered, 1)
    can2_transmit_ids = collect_unique_transmit_ids_by_interface(rendered, 2)
    can3_transmit_ids = collect_unique_transmit_ids_by_interface(rendered, 3)

    hpp = [
        "#pragma once",
        "",
        "#include <stdint.h>",
        "#include <array>",
        "#include <variant>",
        "",
        "#include \"module/can_manager/static_dispatch.hpp\"",
        "#include \"module/cap/cap.hpp\"",
        "#include \"module/board/can/can_host.hpp\"",
        "#include \"module/motor/can_motor/motor.hpp\"",
        "#include \"module/topic/topic.hpp\"",
        "#include \"topic_package/package.hpp\"",
        "",
        "enum class CanName {",
    ]
    for index, dev in enumerate(rendered):
        hpp.append(f"    {dev.enum_name} = {index},")
    hpp.extend(
        [
            "};",
            "",
            "enum class CanType {",
            "    LK_MOTOR_9025,",
            "    DJI_MOTOR_6020,",
            "    DJI_MOTOR_3508,",
            "    DJI_MOTOR_2006,",
            "    DM_MOTOR_4310,",
            "    CAP,",
            "    HOST,",
            "    SLAVE",
            "};",
            "",
            "struct CanConfig {",
            "    const char* name;",
            "    uint8_t which_can;",
            "    CanType type;",
            "    uint32_t receive_id;",
            "    uint32_t transmit_id;",
            "    std::variant<module::can_motor::MotorBase*, module::cap::Cap*, module::board::CAN*> ptr;",
            "};",
            "",
            f"constexpr int g_can_config_count = {total_count};",
            f"constexpr int g_can1_count = {len(can1_devices)};",
            f"constexpr int g_can2_count = {len(can2_devices)};",
            f"constexpr int g_can3_count = {len(can3_devices)};",
            f"extern const std::array<uint32_t, {len(can1_transmit_ids)}> g_can1_transmit_ids;",
            f"extern const std::array<uint32_t, {len(can2_transmit_ids)}> g_can2_transmit_ids;",
            f"extern const std::array<uint32_t, {len(can3_transmit_ids)}> g_can3_transmit_ids;",
            f"extern const CanConfig g_can_configs[{total_count}];",
            f"extern constinit module::static_dispatch::CanDispatchTable<{len(can1_devices)}> can1_table;",
            f"extern constinit module::static_dispatch::CanDispatchTable<{len(can2_devices)}> can2_table;",
            f"extern constinit module::static_dispatch::CanDispatchTable<{len(can3_devices)}> can3_table;",
            "void init_generated_motor_publishers();",
        ]
    )

    cc = [
        "#include \"can_generated.hpp\"",
        "#include \"module/motor/can_motor/motor.hpp\"",
        "#include \"module/board/can/can_host.hpp\"",
        "#include \"module/motor/can_motor/dji_motor/motor.hpp\"",
        "#include \"module/motor/can_motor/dm_motor/motor.hpp\"",
        "#include \"module/topic/topic.hpp\"",
        "#include \"topic_package/package.hpp\"",
        "",
    ]

    for dev in rendered:
        class_name = can_motor_class(dev.dev_type)
        if class_name is not None:
            constructor_args = motor_constructor_args(dev)
            assert constructor_args is not None
            cc.append(f"{class_name} {dev.motor_ident} {{ {constructor_args} }};")
        if is_cap_type(dev.dev_type):
            cc.append(f"module::cap::Cap cap_{dev.enum_name} {{}};")
        if is_board_type(dev.dev_type):
            assert dev.board_can_type is not None
            cc.append(
                f"module::board::CAN board_{dev.enum_name} {{ module::board::Type::{dev.board_can_type}, {dev.transmit_id_literal} }};"
            )

    for dev in rendered:
        if can_motor_class(dev.dev_type) is not None:
            cc.append(f"module::topic::Publisher<app::MotorInfo> motor_pub_{dev.enum_name};")
        elif is_cap_type(dev.dev_type):
            cc.append(f"module::topic::Publisher<app::CapInfo> cap_pub_{dev.enum_name};")
        elif is_board_type(dev.dev_type):
            assert dev.board_can_type is not None
            info_type = board_publisher_info_type(dev.board_can_type)
            cc.append(f"module::topic::Publisher<{info_type}> board_pub_{dev.enum_name};")

    if any(can_motor_class(dev.dev_type) is not None for dev in rendered):
        cc.append("")

    cc.extend(
        [
            "void init_generated_motor_publishers()",
            "{",
            "    auto& mc = module::topic::MessageCenter::instance();",
        ]
    )
    for dev in rendered:
        if can_motor_class(dev.dev_type) is not None:
            cc.append(
                f"    (void)mc.register_topic(motor_pub_{dev.enum_name}, \"/fb/motor/{dev.name}\");"
            )
        elif is_cap_type(dev.dev_type):
            cc.append(
                f"    (void)mc.register_topic(cap_pub_{dev.enum_name}, \"/fb/cap/{dev.name}\");"
            )
        elif is_board_type(dev.dev_type):
            cc.append(
                f"    (void)mc.register_topic(board_pub_{dev.enum_name}, \"/fb/board/{dev.name}\");"
            )
    cc.extend(["}", ""])

    cc.extend(
        [
            f"const CanConfig g_can_configs[{total_count}]",
            "    = {",
        ]
    )
    for dev in rendered:
        if can_motor_class(dev.dev_type) is not None:
            dev_ptr = f"&{dev.motor_ident}"
        elif is_cap_type(dev.dev_type):
            dev_ptr = f"&cap_{dev.enum_name}"
        elif is_board_type(dev.dev_type):
            dev_ptr = f"&board_{dev.enum_name}"
        else:
            dev_ptr = "nullptr"

        dev_type_name = dev.board_can_type if is_board_type(dev.dev_type) else dev.dev_type
        cc.append(
            f"          {{ \"{dev.name}\", {dev.which_can}, CanType::{dev_type_name}, {dev.receive_id_literal}, {dev.transmit_id_literal}, {dev_ptr} }},"
        )
    cc.extend(
        [
            "      };",
            "",
            f"const std::array<uint32_t, {len(can1_transmit_ids)}> g_can1_transmit_ids = {{{format_u32_array_initializer(can1_transmit_ids)}}};",
            f"const std::array<uint32_t, {len(can2_transmit_ids)}> g_can2_transmit_ids = {{{format_u32_array_initializer(can2_transmit_ids)}}};",
            f"const std::array<uint32_t, {len(can3_transmit_ids)}> g_can3_transmit_ids = {{{format_u32_array_initializer(can3_transmit_ids)}}};",
        ]
    )

    write_dispatch_table(cc, "can1_table", can1_devices)
    write_dispatch_table(cc, "can2_table", can2_devices)
    write_dispatch_table(cc, "can3_table", can3_devices)

    return _join_lines(hpp), _join_lines(cc)


def generate_can_files(can_toml_path: Path, out_dir: Path) -> None:
    can_content = can_toml_path.read_text()
    can_cfg = tomllib.loads(can_content)
    devices = [CanDevice.from_dict(device) for device in can_cfg["can_devices"]]

    can_hpp, can_cc = generate_can_code(devices)

    out_dir.mkdir(parents=True, exist_ok=True)

    hpp_path = out_dir / "can_generated.hpp"
    wrote_hpp = write_if_changed_with_hash(hpp_path, can_hpp)

    cc_path = out_dir / "can_generated.cc"
    wrote_cc = write_if_changed_with_hash(cc_path, can_cc)

    if wrote_hpp or wrote_cc:
        print(f"Generated: {hpp_path} and {cc_path}")
    else:
        print(f"Skipped (hash unchanged): {hpp_path} and {cc_path}")
