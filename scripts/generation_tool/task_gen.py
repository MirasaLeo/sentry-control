from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import re

from common import toml_cpp_token
from common import write_if_changed_with_hash

try:
    import tomllib
except ModuleNotFoundError:  # pragma: no cover
    import tomli as tomllib


@dataclass
class TaskSpec:
    name: str
    priority: int
    stack_size: int
    entry_function: str
    daemon_timeout_ms: int | None = None
    parameters: list[object] | None = None
    options: object | None = None
    delay_start: object | None = None
    period_us: int | None = None
    trigger_sem: str | None = None
    custom_init: bool | None = None

    @classmethod
    def from_dict(cls, data: dict[str, object]) -> "TaskSpec":
        return cls(
            name=data["name"],
            priority=data["priority"],
            stack_size=data["stack_size"],
            entry_function=data["entry_function"],
            daemon_timeout_ms=data.get("daemon_timeout_ms"),
            parameters=data.get("parameters"),
            options=data.get("options"),
            delay_start=data.get("delay_start"),
            period_us=data.get("period_us"),
            trigger_sem=data.get("trigger_sem"),
            custom_init=data.get("custom_init"),
        )


CPP_IDENTIFIER_RE = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*$")


def _is_cpp_identifier(token: str) -> bool:
    return CPP_IDENTIFIER_RE.match(token) is not None


def _require_cpp_identifier(token: object, field_name: str, task_name: str) -> str:
    if not isinstance(token, str) or not _is_cpp_identifier(token):
        raise RuntimeError(
            f"task '{task_name}' has invalid {field_name}={token!r}, expected a C++ identifier"
        )
    return token


def _validate_task_spec(task: TaskSpec) -> None:
    task.entry_function = _require_cpp_identifier(
        task.entry_function, "entry_function", task.name
    )

    if task.period_us is not None and task.trigger_sem is not None:
        raise RuntimeError(
            f"task '{task.name}' must provide only one trigger: period_us or trigger_sem"
        )

    if task.period_us is None and task.trigger_sem is None:
        if task.custom_init is not None:
            raise RuntimeError(
                f"task '{task.name}' sets custom_init without generated-entry mode"
            )
        return

    if task.custom_init is not None and not isinstance(task.custom_init, bool):
        raise RuntimeError(
            f"task '{task.name}' has invalid custom_init={task.custom_init!r}, expected true/false"
        )

    if task.period_us is not None:
        if not isinstance(task.period_us, int) or isinstance(task.period_us, bool):
            raise RuntimeError(
                f"task '{task.name}' has invalid period_us={task.period_us!r}, expected a positive integer"
            )
        if task.period_us <= 0:
            raise RuntimeError(
                f"task '{task.name}' has invalid period_us={task.period_us}, expected > 0"
            )

    if task.trigger_sem is not None:
        task.trigger_sem = _require_cpp_identifier(
            task.trigger_sem, "trigger_sem", task.name
        )


def _task_parameters(task: TaskSpec) -> list[str]:
    params = ["NULL", "NULL", "NULL"]
    if task.parameters is None:
        return params

    if len(task.parameters) > 3:
        raise RuntimeError(
            f"task '{task.name}' has {len(task.parameters)} parameters, expected at most 3"
        )

    for index, value in enumerate(task.parameters):
        params[index] = toml_cpp_token(value)

    return params


def _join_lines(lines: list[str]) -> str:
    return "\n".join(lines) + "\n"


def _generated_entry_enabled(task: TaskSpec) -> bool:
    return task.period_us is not None or task.trigger_sem is not None


def _daemon_service_enabled(task: TaskSpec) -> bool:
    return task.daemon_timeout_ms is not None


def _task_delay_start(task: TaskSpec) -> str:
    if task.delay_start is None:
        return "K_FOREVER"
    return toml_cpp_token(task.delay_start)


def _append_generated_entry_header(
    header: list[str],
    task: TaskSpec,
    declared_sems: set[str],
) -> None:
    header.extend(
        [
            f"// Generated task entry for {task.name}",
            f"inline constexpr bool {task.name}_uses_generated_entry = true;",
            f"inline constexpr bool {task.name}_has_daemon_service = {'true' if _daemon_service_enabled(task) else 'false'};",
        ]
    )

    if task.period_us is not None:
        header.append(
            f"inline constexpr uint32_t {task.name}_period_us = {task.period_us};"
        )

    if task.trigger_sem is not None and task.trigger_sem not in declared_sems:
        header.append(f"extern struct k_sem {task.trigger_sem};")
        declared_sems.add(task.trigger_sem)

    header.extend(
        [
            "namespace generated::task {",
            f"struct {task.name}_tag {{}};",
            "",
            "template <>",
            f"struct TaskHooks<{task.name}_tag> {{",
        ]
    )

    if task.custom_init:
        header.append("    static void init(void *p1, void *p2, void *p3);")
    else:
        header.extend(
            [
                "    static void init(void *p1, void *p2, void *p3)",
                "    {",
                "        ARG_UNUSED(p1);",
                "        ARG_UNUSED(p2);",
                "        ARG_UNUSED(p3);",
                "    }",
            ]
        )

    header.extend(
        [
            "    static void loop(const LoopContext& context);",
            "};",
            "} // namespace generated::task",
        ]
    )

    header.append("")


def _append_generated_entry_source(source: list[str], task: TaskSpec) -> None:
    timer_name = f"{task.name}_timer_"
    if task.period_us is not None:
        source.extend(
            [
                f"K_TIMER_DEFINE({timer_name}, NULL, NULL);",
                "",
            ]
        )

    source.extend(
        [
            f"void {task.entry_function}(void *p1, void *p2, void *p3)",
            "{",
        ]
    )

    if _daemon_service_enabled(task):
        source.extend(
            [
                "    auto* daemon = module::daemon::Daemon::handler();",
                "    assert_always(daemon != nullptr);",
                f"    constexpr char daemon_service_name[] = \"{task.name}\";",
                "    auto* daemon_service = daemon->register_service(",
                "        daemon_service_name, sizeof(daemon_service_name) - 1,",
                f"        {task.name}_daemon_timeout_ms);",
                "    assert_always(daemon_service != nullptr);",
                "",
            ]
        )
    else:
        source.extend(
            [
                "    module::daemon::Service* daemon_service = nullptr;",
                "",
            ]
        )

    source.extend(
        [
            f"    generated::task::TaskHooks<generated::task::{task.name}_tag>::init(p1, p2, p3);",
            "",
        ]
    )

    period_us_literal = f"{task.period_us}U" if task.period_us is not None else "0U"
    source.extend(
        [
            "    generated::task::LoopContext context {",
            "        .p1 = p1,",
            "        .p2 = p2,",
            "        .p3 = p3,",
            "        .daemon_service = daemon_service,",
            "        .dt_s = 0.0f,",
            f"        .period_us = {period_us_literal},",
            "        .now_ns = algorithm::time::get_current_time_ns(),",
            "        .iteration = 0U,",
            "    };",
            "    uint64_t last_wakeup_ns = context.now_ns;",
            "",
        ]
    )

    if task.period_us is not None:
        source.extend(
            [
                f"    k_timer_start(&{timer_name}, K_USEC({task.period_us}), K_USEC({task.period_us}));",
                "",
                "    for (;;) {",
                f"        auto res = k_timer_status_sync(&{timer_name});",
                "#if CONFIG_THREAD_PERIOD_WARN",
                "        if (res != 1) {",
                f"            LOG_ERR(\"{task.name} timer expired: %d\", static_cast<int>(res));",
                "        }",
                "#endif",
                "",
                "        context.now_ns = algorithm::time::get_current_time_ns();",
                "        context.dt_s = static_cast<float>(context.now_ns - last_wakeup_ns) * 1e-9f;",
                "        last_wakeup_ns = context.now_ns;",
                f"        generated::task::TaskHooks<generated::task::{task.name}_tag>::loop(context);",
                "        ++context.iteration;",
                "    }",
                "}",
                "",
            ]
        )
        return

    assert task.trigger_sem is not None
    source.extend(
        [
            "    for (;;) {",
            f"        k_sem_take(&{task.trigger_sem}, K_FOREVER);",
            "        context.now_ns = algorithm::time::get_current_time_ns();",
            "        context.dt_s = static_cast<float>(context.now_ns - last_wakeup_ns) * 1e-9f;",
            "        last_wakeup_ns = context.now_ns;",
            f"        generated::task::TaskHooks<generated::task::{task.name}_tag>::loop(context);",
            "        ++context.iteration;",
            "    }",
            "}",
            "",
        ]
    )


def generate_task_code(tasks: list[TaskSpec]) -> tuple[str, str]:
    header: list[str] = []
    source: list[str] = []
    globals_out: list[str] = []
    body: list[str] = []
    declared_sems: set[str] = set()

    for task in tasks:
        _validate_task_spec(task)

    header.extend(
        [
            "#pragma once",
            "#include <cstdint>",
            "#include \"module/daemon/daemon.hpp\"",
            "#include <zephyr/kernel.h>",
            "",
            "namespace generated::task {",
            "struct LoopContext {",
            "    void* p1;",
            "    void* p2;",
            "    void* p3;",
            "    module::daemon::Service* daemon_service;",
            "    float dt_s;",
            "    uint32_t period_us;",
            "    uint64_t now_ns;",
            "    uint32_t iteration;",
            "};",
            "",
            "template <typename TaskTag>",
            "struct TaskHooks;",
            "} // namespace generated::task",
            "",
            "void all_tasks_start();",
            "",
        ]
    )

    source.extend(
        [
            "#include \"task_generated.hpp\"",
            "",
            "#include \"time/time.hpp\"",
            "#include \"utility/user_assert.hpp\"",
            "",
            "#if CONFIG_THREAD_PERIOD_WARN",
            "#include \"zephyr/logging/log.h\"",
            "LOG_MODULE_REGISTER(task_generated, LOG_LEVEL_INF);",
            "#endif",
            "",
        ]
    )

    body.extend(
        [
            "void all_tasks_start()",
            "{",
        ]
    )

    for task in tasks:
        if task.daemon_timeout_ms is not None and task.daemon_timeout_ms < 0:
            raise RuntimeError(
                f"task '{task.name}' has invalid daemon_timeout_ms={task.daemon_timeout_ms}, must be >= 0"
            )

        params = _task_parameters(task)
        options = toml_cpp_token(task.options) if task.options is not None else "0"
        delay_start = _task_delay_start(task)

        header.extend(
            [
                f"// Task: {task.name}",
                f"extern void {task.entry_function}(void *p1, void *p2, void *p3);",
                f"extern k_tid_t {task.name}_tid;",
                f"extern struct k_thread {task.name}_thread_data;",
                "",
            ]
        )

        if _daemon_service_enabled(task):
            header.extend(
                [
                    f"inline constexpr uint32_t {task.name}_daemon_timeout_ms = {task.daemon_timeout_ms};",
                    "",
                ]
            )

        if _generated_entry_enabled(task):
            _append_generated_entry_header(
                header,
                task,
                declared_sems,
            )

        globals_out.extend(
            [
                f"// Definition for {task.name}",
                f"K_THREAD_STACK_DEFINE({task.name}_stack, {task.stack_size});",
                f"struct k_thread {task.name}_thread_data;",
                f"k_tid_t {task.name}_tid;",
                "",
            ]
        )

        body.extend(
            [
                f"    {task.name}_tid = k_thread_create(",
                f"        &{task.name}_thread_data, {task.name}_stack,",
                f"        K_THREAD_STACK_SIZEOF({task.name}_stack),",
                f"        {task.entry_function}, {params[0]}, {params[1]}, {params[2]},",
                f"        {task.priority}, {options}, {delay_start});",
                f"    k_thread_name_set({task.name}_tid, \"{task.name}\");",
                "",
            ]
        )

        if delay_start == "K_FOREVER":
            body.append(f"    k_thread_start({task.name}_tid);")
            body.append("")

    body.append("}")

    source.extend(globals_out)
    for task in tasks:
        if _generated_entry_enabled(task):
            _append_generated_entry_source(source, task)
    source.extend(body)
    return _join_lines(header), _join_lines(source)


def generate_task_files(task_toml_path: Path, out_dir: Path) -> None:
    task_content = task_toml_path.read_text()
    task_cfg = tomllib.loads(task_content)
    tasks = [TaskSpec.from_dict(task) for task in task_cfg.get("tasks", [])]

    task_hpp, task_cc = generate_task_code(tasks)

    out_dir.mkdir(parents=True, exist_ok=True)

    hpp_path = out_dir / "task_generated.hpp"
    wrote_hpp = write_if_changed_with_hash(hpp_path, task_hpp)

    cc_path = out_dir / "task_generated.cc"
    wrote_cc = write_if_changed_with_hash(cc_path, task_cc)

    if wrote_hpp or wrote_cc:
        print(f"Generated: {hpp_path} and {cc_path}")
    else:
        print(f"Skipped (hash unchanged): {hpp_path} and {cc_path}")
