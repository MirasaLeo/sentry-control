#if CONFIG_SHELL
#pragma once

#include "zephyr/kernel.h"
namespace debug::shell {
#if CONFIG_SHELL_PARAM_DEBUG_MODE
extern ::k_sem gimbal_shell_param_change_sem;
extern ::k_sem shoot_shell_param_change_sem;
extern ::k_sem chassis_shell_param_change_sem;
#endif
void shell_init();
void ensure_topic_echo_hook_registered();
}
#endif