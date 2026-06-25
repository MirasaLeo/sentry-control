from __future__ import annotations

import sys
from pathlib import Path

import can_gen
import common
import param
import task_gen
import topic_echo


def main(argv: list[str]) -> int:
    common.init_tool_hash()

    if len(argv) == 5 and argv[1] == "topic-echo":
        package_hpp_path = Path(argv[2])
        manual_path = Path(argv[3])
        out_path = Path(argv[4])
        topic_echo.generate_topic_echo_file(package_hpp_path, manual_path, out_path)
        return 0

    if len(argv) == 4:
        param_dir = Path(argv[1])
        can_toml_path = Path(argv[2])
        out_dir = Path(argv[3])

        param.generate_param_files(param_dir, out_dir)
        can_gen.generate_can_files(can_toml_path, out_dir)
        return 0

    if len(argv) == 7:
        param_dir = Path(argv[1])
        can_toml_path = Path(argv[2])
        task_toml_path = Path(argv[3])
        param_out_dir = Path(argv[4])
        can_out_dir = Path(argv[5])
        task_out_dir = Path(argv[6])

        param.generate_param_files(param_dir, param_out_dir)
        can_gen.generate_can_files(can_toml_path, can_out_dir)
        task_gen.generate_task_files(task_toml_path, task_out_dir)
        return 0

    param.print_usage(argv[0])
    return 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
