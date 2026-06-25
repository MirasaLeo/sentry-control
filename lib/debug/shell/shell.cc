#if CONFIG_SHELL
#include "./shell.hpp"
#include "topic_package/package.hpp"
#include "module/board/can/can_host.hpp"
#include "module/topic/topic.hpp"
#include "param_registry_generated.hpp"
#include "zephyr/kernel.h"
#include "zephyr/shell/shell.h"
#include <array>
#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <tuple>
#include <type_traits>

namespace {
using TopicEchoHandler = int (*)(const struct shell* sh, const char* topic_name, const char* type_name);
using TopicEnsureSlot = bool (*)(const char* topic_name);
constexpr std::size_t kTopicEchoSubscriberDepth = 2;
constexpr std::size_t kTopicEchoSlotsPerType = 10;
constexpr std::size_t kTopicEchoTypeNameLen = 32;
constexpr std::size_t kTopicEchoThreadStackSize = 2048;
constexpr int64_t kTopicEchoPrintPeriodMs = 50;

template <typename T>
struct TopicEchoSlot {
    bool used = false;
    char topic_name[module::topic::MAX_TOPIC_NAME_LEN] = { 0 };
    module::topic::Subscriber<T, kTopicEchoSubscriberDepth> sub;
};

template <typename T>
static std::array<TopicEchoSlot<T>, kTopicEchoSlotsPerType> g_topic_echo_slots;

template <typename T>
TopicEchoSlot<T>* find_topic_echo_slot(const char* topic_name)
{
    for (auto& slot : g_topic_echo_slots<T>) {
        if (slot.used && std::strncmp(slot.topic_name, topic_name, module::topic::MAX_TOPIC_NAME_LEN) == 0) {
            return &slot;
        }
    }

    return NULL;
}

template <typename T>
void clear_topic_echo_slot(TopicEchoSlot<T>& slot)
{
    T stale { };
    while (slot.sub.pop(stale)) {
    }
}

template <typename T>
bool ensure_topic_echo_slot(const char* topic_name)
{
    if (topic_name == NULL) {
        return false;
    }

    auto* existing = find_topic_echo_slot<T>(topic_name);
    if (existing != NULL) {
        return true;
    }

    for (auto& slot : g_topic_echo_slots<T>) {
        if (!slot.used) {
            std::strncpy(slot.topic_name, topic_name, module::topic::MAX_TOPIC_NAME_LEN - 1);
            slot.topic_name[module::topic::MAX_TOPIC_NAME_LEN - 1] = '\0';
            if (!module::topic::MessageCenter::instance().subscribe(slot.sub, slot.topic_name)) {
                slot.used = false;
                slot.topic_name[0] = '\0';
                return false;
            }
            slot.used = true;
            clear_topic_echo_slot(slot);
            return true;
        }
    }

    return false;
}

K_THREAD_STACK_DEFINE(topic_echo_stack, kTopicEchoThreadStackSize);
static struct k_thread topic_echo_thread;

struct TopicEchoThreadCtx {
    const struct shell* sh = NULL;
    TopicEchoHandler handler = NULL;
    char topic_name[module::topic::MAX_TOPIC_NAME_LEN] = { 0 };
    char type_name[kTopicEchoTypeNameLen] = { 0 };
};

static TopicEchoThreadCtx g_topic_echo_ctx;

struct TopicEchoSession {
    std::atomic<bool> active { false };
    std::atomic<bool> stop { false };
};

static TopicEchoSession g_topic_echo_session;

void topic_echo_thread_entry(void* p1, void* p2, void* p3)
{
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    auto* ctx = static_cast<TopicEchoThreadCtx*>(p1);
    if (ctx == NULL || ctx->handler == NULL || ctx->sh == NULL) {
        g_topic_echo_session.active.store(false, std::memory_order_release);
        g_topic_echo_session.stop.store(false, std::memory_order_release);
        return;
    }

    (void)ctx->handler(ctx->sh, ctx->topic_name, ctx->type_name);
    g_topic_echo_session.active.store(false, std::memory_order_release);
    g_topic_echo_session.stop.store(false, std::memory_order_release);
}

void topic_echo_bypass_cb(const struct shell* sh, uint8_t* data, size_t len, void* user_data)
{
    ARG_UNUSED(sh);
    ARG_UNUSED(user_data);

    static bool saw_caret = false;

    for (size_t i = 0; i < len; ++i) {
        const uint8_t byte = data[i];
        if (byte == 0x03U || byte == 0x1BU || byte == 'q' || byte == 'Q' || (saw_caret && (byte == 'C' || byte == 'c'))) {
            g_topic_echo_session.stop.store(true, std::memory_order_release);
            saw_caret = false;
            break;
        }

        saw_caret = (byte == '^');
    }
}

std::size_t buffer_pos_from_snprintf(std::size_t buffer_size, int written)
{
    if (buffer_size == 0) {
        return 0;
    }

    if (written < 0) {
        return buffer_size - 1;
    }

    const auto count = static_cast<std::size_t>(written);
    return count >= buffer_size ? buffer_size - 1 : count;
}

template <typename T>
void append_topic_value_repr(char* buffer, std::size_t buffer_size, std::size_t& pos, const T& value)
{
    if (buffer_size == 0 || pos >= buffer_size) {
        return;
    }

    int written = 0;
    if constexpr (std::is_same_v<T, bool>) {
        written = std::snprintf(buffer + pos, buffer_size - pos, "%u", value ? 1U : 0U);
    } else if constexpr (std::is_enum_v<T>) {
        written = std::snprintf(buffer + pos, buffer_size - pos, "%d", static_cast<int>(value));
    } else if constexpr (std::is_floating_point_v<T>) {
        written = std::snprintf(buffer + pos, buffer_size - pos, "%.4f", static_cast<double>(value));
    } else if constexpr (std::is_integral_v<T> && std::is_signed_v<T>) {
        written = std::snprintf(buffer + pos, buffer_size - pos, "%lld", static_cast<long long>(value));
    } else if constexpr (std::is_integral_v<T> && std::is_unsigned_v<T>) {
        written = std::snprintf(buffer + pos, buffer_size - pos, "%llu", static_cast<unsigned long long>(value));
    } else {
        written = std::snprintf(buffer + pos, buffer_size - pos, "<unsupported>");
    }

    pos += buffer_pos_from_snprintf(buffer_size - pos, written);
    if (pos >= buffer_size) {
        pos = buffer_size - 1;
    }
}

void append_topic_text(char* buffer, std::size_t buffer_size, std::size_t& pos, const char* text)
{
    if (buffer_size == 0 || pos >= buffer_size) {
        return;
    }

    const int written = std::snprintf(buffer + pos, buffer_size - pos, "%s", text);
    pos += buffer_pos_from_snprintf(buffer_size - pos, written);
    if (pos >= buffer_size) {
        pos = buffer_size - 1;
    }
}

template <typename T>
void print_topic_scalar_field(const struct shell* sh, const char* field_name, const T& value)
{
    char line[128] = { 0 };
    std::size_t pos = buffer_pos_from_snprintf(sizeof(line), std::snprintf(line, sizeof(line), "  %s=", field_name));
    append_topic_value_repr(line, sizeof(line), pos, value);
    line[sizeof(line) - 1] = '\0';
    shell_print(sh, "%s", line);
}

template <typename T, std::size_t N>
void print_topic_array_field(const struct shell* sh, const char* field_name, const T (&values)[N], std::size_t count, std::size_t preview)
{
    char line[256] = { 0 };
    std::size_t pos = buffer_pos_from_snprintf(sizeof(line), std::snprintf(line, sizeof(line), "  %s=[", field_name));
    const std::size_t actual_count = count < N ? count : N;
    const std::size_t shown_count = preview < actual_count ? preview : actual_count;

    for (std::size_t i = 0; i < shown_count; ++i) {
        if (i != 0) {
            append_topic_text(line, sizeof(line), pos, ",");
        }
        append_topic_value_repr(line, sizeof(line), pos, values[i]);
    }

    if (shown_count < actual_count) {
        append_topic_text(line, sizeof(line), pos, ",...");
    }

    append_topic_text(line, sizeof(line), pos, "]");
    line[sizeof(line) - 1] = '\0';
    shell_print(sh, "%s", line);
}

template <typename T, std::size_t N>
void print_topic_array_field(const struct shell* sh, const char* field_name, const T (&values)[N], std::size_t preview = N)
{
    print_topic_array_field(sh, field_name, values, N, preview);
}

template <typename Owner, typename Member>
struct TopicEchoScalarFieldDescriptor {
    const char* name;
    Member Owner::* member;

    void print(const struct shell* sh, const Owner& value) const
    {
        print_topic_scalar_field(sh, name, value.*member);
    }
};

template <typename Owner, typename Element, std::size_t N>
struct TopicEchoArrayFieldDescriptor {
    const char* name;
    Element (Owner::*member)[N];
    std::size_t preview = N;

    void print(const struct shell* sh, const Owner& value) const
    {
        print_topic_array_field(sh, name, value.*member, preview);
    }
};

template <typename Owner, typename Element, std::size_t N, typename CountMember>
struct TopicEchoCountedArrayFieldDescriptor {
    const char* name;
    Element (Owner::*member)[N];
    CountMember Owner::* count_member;
    std::size_t preview = N;

    void print(const struct shell* sh, const Owner& value) const
    {
        print_topic_array_field(sh, name, value.*member, static_cast<std::size_t>(value.*count_member), preview);
    }
};

template <typename Owner, typename Member>
constexpr auto topic_echo_make_field(const char* name, Member Owner::* member)
{
    return TopicEchoScalarFieldDescriptor<Owner, Member> { name, member };
}

template <typename Owner, typename Element, std::size_t N>
constexpr auto topic_echo_make_array_field(const char* name, Element (Owner::*member)[N], std::size_t preview = N)
{
    return TopicEchoArrayFieldDescriptor<Owner, Element, N> { name, member, preview };
}

template <typename Owner, typename Element, std::size_t N, typename CountMember>
constexpr auto topic_echo_make_counted_array_field(const char* name, Element (Owner::*member)[N], CountMember Owner::* count_member, std::size_t preview)
{
    return TopicEchoCountedArrayFieldDescriptor<Owner, Element, N, CountMember> { name, member, count_member, preview };
}

template <typename T>
struct TopicEchoTraits;

template <typename T>
inline constexpr bool kHasTopicEchoTraits = requires {
    TopicEchoTraits<T>::type_name;
    TopicEchoTraits<T>::fields;
};

#define TOPIC_ECHO_FIELD(field) topic_echo_make_field<TopicEchoCurrentType>(#field, &TopicEchoCurrentType::field)
#define TOPIC_ECHO_ARRAY_FIELD(field) topic_echo_make_array_field<TopicEchoCurrentType>(#field, &TopicEchoCurrentType::field)
#define TOPIC_ECHO_ARRAY_FIELD_PREVIEW(field, preview) topic_echo_make_array_field<TopicEchoCurrentType>(#field, &TopicEchoCurrentType::field, preview)
#define TOPIC_ECHO_COUNTED_ARRAY_FIELD(field, count_field, preview) topic_echo_make_counted_array_field<TopicEchoCurrentType>(#field, &TopicEchoCurrentType::field, &TopicEchoCurrentType::count_field, preview)
#define REGISTER_TOPIC_ECHO(Type, ...)                                      \
    template <>                                                             \
    struct TopicEchoTraits<app::Type> {                                     \
        using TopicEchoCurrentType = app::Type;                             \
        static constexpr const char* type_name = #Type;                     \
        inline static constexpr auto fields = std::make_tuple(__VA_ARGS__); \
    };

#include "./topic_echo_manual.inc"

#undef REGISTER_TOPIC_ECHO
#undef TOPIC_ECHO_COUNTED_ARRAY_FIELD
#undef TOPIC_ECHO_ARRAY_FIELD_PREVIEW
#undef TOPIC_ECHO_ARRAY_FIELD
#undef TOPIC_ECHO_FIELD

template <typename T>
void print_topic_value(const struct shell* sh, const T& value)
{
    if constexpr (kHasTopicEchoTraits<T>) {
        shell_print(sh, "%s", TopicEchoTraits<T>::type_name);
        std::apply([&](const auto&... field) { (field.print(sh, value), ...); }, TopicEchoTraits<T>::fields);
    } else {
        ARG_UNUSED(value);
        shell_print(sh, "Unsupported type for echo");
    }
}

template <>
void print_topic_value<app::AppState>(const struct shell* sh, const app::AppState& value)
{
    shell_print(sh, "AppState: %d", static_cast<int>(value));
}

template <>
void print_topic_value<app::ChassisMode>(const struct shell* sh, const app::ChassisMode& value)
{
    shell_print(sh, "ChassisMode: %d", static_cast<int>(value));
}

template <>
void print_topic_value<module::board::SlaveToHost>(const struct shell* sh, const module::board::SlaveToHost& value)
{
    shell_print(sh, "SlaveToHost");
    print_topic_scalar_field(sh, "alive", value.imu_alive);
    print_topic_array_field(sh, "imu_acc", value.imu_acc);
    print_topic_array_field(sh, "imu_gyro", value.imu_gyro);
    print_topic_array_field(sh, "imu_euler", value.imu_euler);
}

template <>
void print_topic_value<module::board::HostToSlave>(const struct shell* sh, const module::board::HostToSlave& value)
{
    shell_print(sh, "HostToSlave");
    print_topic_scalar_field(sh, "referee_alive", value.referee_alive);
    print_topic_scalar_field(sh, "big_yaw_alive", value.big_yaw_alive);
    print_topic_scalar_field(sh, "yaw_alive", value.yaw_alive);
    print_topic_array_field(sh, "target_vel", value.target_vel);
    print_topic_scalar_field(sh, "mode", value.mode);
    print_topic_scalar_field(sh, "state", value.state);
    print_topic_scalar_field(sh, "game_progress", value.game_progress);
    print_topic_scalar_field(sh, "stage_remain_time", value.stage_remain_time);
    print_topic_scalar_field(sh, "current_hp", value.current_hp);
    print_topic_scalar_field(sh, "chassis_power_limit", value.chassis_power_limit);
    print_topic_scalar_field(sh, "buffer_energy", value.buffer_energy);
    print_topic_scalar_field(sh, "big_yaw_angle", value.big_yaw_angle);
    print_topic_scalar_field(sh, "yaw_angle", value.yaw_angle);
}

template <typename T>
int topic_echo_handler_impl(const struct shell* sh, const char* topic_name, const char* type_name)
{
    g_topic_echo_session.stop.store(false, std::memory_order_release);

    auto* slot = find_topic_echo_slot<T>(topic_name);
    if (slot == NULL && !ensure_topic_echo_slot<T>(topic_name)) {
        shell_warn(sh, "Failed to subscribe topic '%s' as type '%s'", topic_name, type_name);
        return -EINVAL;
    }

    slot = find_topic_echo_slot<T>(topic_name);
    if (slot == NULL) {
        shell_warn(sh, "No echo slot for topic '%s'", topic_name);
        return -ENOENT;
    }

    clear_topic_echo_slot(*slot);

    shell_set_bypass(sh, topic_echo_bypass_cb, nullptr);
    shell_print(sh, "Start echo topic '%s' as '%s'. Press Ctrl+C to stop.", topic_name, type_name);

    int64_t last_print_ms = k_uptime_get();

    while (!g_topic_echo_session.stop.load(std::memory_order_acquire)) {
        T msg { };
        T latest_msg { };
        bool has_msg = false;

        while (slot->sub.pop(msg)) {
            latest_msg = msg;
            has_msg = true;
        }

        int64_t now_ms = k_uptime_get();
        if (has_msg && (now_ms - last_print_ms >= kTopicEchoPrintPeriodMs)) {
            print_topic_value(sh, latest_msg);
            last_print_ms = now_ms;
        } else {
            k_msleep(10);
        }
    }

    shell_set_bypass(sh, NULL, NULL);
    g_topic_echo_session.stop.store(false, std::memory_order_release);
    return 0;
}

template <typename T>
int topic_echo_handler_adapter(const struct shell* sh, const char* topic_name, const char* type_name)
{
    return topic_echo_handler_impl<T>(sh, topic_name, type_name);
}

template <typename T>
bool topic_echo_ensure_slot_adapter(const char* topic_name)
{
    return ensure_topic_echo_slot<T>(topic_name);
}

struct TopicTypeRegistryItem {
    const char* type_name;
    module::topic::TypeId type_id;
    TopicEnsureSlot ensure_slot;
    TopicEchoHandler handler;
};

int topic_echo_handler_app_state(const struct shell* sh, const char* topic_name, const char* type_name) { return topic_echo_handler_impl<app::AppState>(sh, topic_name, type_name); }
int topic_echo_handler_chassis_mode(const struct shell* sh, const char* topic_name, const char* type_name) { return topic_echo_handler_impl<app::ChassisMode>(sh, topic_name, type_name); }
int topic_echo_handler_slave_to_host(const struct shell* sh, const char* topic_name, const char* type_name) { return topic_echo_handler_impl<module::board::SlaveToHost>(sh, topic_name, type_name); }
int topic_echo_handler_host_to_slave(const struct shell* sh, const char* topic_name, const char* type_name) { return topic_echo_handler_impl<module::board::HostToSlave>(sh, topic_name, type_name); }

bool topic_echo_ensure_slot_app_state(const char* topic_name) { return ensure_topic_echo_slot<app::AppState>(topic_name); }
bool topic_echo_ensure_slot_chassis_mode(const char* topic_name) { return ensure_topic_echo_slot<app::ChassisMode>(topic_name); }
bool topic_echo_ensure_slot_slave_to_host(const char* topic_name) { return ensure_topic_echo_slot<module::board::SlaveToHost>(topic_name); }
bool topic_echo_ensure_slot_host_to_slave(const char* topic_name) { return ensure_topic_echo_slot<module::board::HostToSlave>(topic_name); }

static const TopicTypeRegistryItem kManualTopicTypeRegistry[] = {
    { "AppState", module::topic::type_id_of<app::AppState>(), topic_echo_ensure_slot_app_state, topic_echo_handler_app_state },
    { "ChassisMode", module::topic::type_id_of<app::ChassisMode>(), topic_echo_ensure_slot_chassis_mode, topic_echo_handler_chassis_mode },
    { "SlaveToHost", module::topic::type_id_of<module::board::SlaveToHost>(), topic_echo_ensure_slot_slave_to_host, topic_echo_handler_slave_to_host },
    { "HostToSlave", module::topic::type_id_of<module::board::HostToSlave>(), topic_echo_ensure_slot_host_to_slave, topic_echo_handler_host_to_slave }
};

#define TOPIC_ECHO_FIELD(field)
#define TOPIC_ECHO_ARRAY_FIELD(field)
#define TOPIC_ECHO_ARRAY_FIELD_PREVIEW(field, preview)
#define TOPIC_ECHO_COUNTED_ARRAY_FIELD(field, count_field, preview)
#define REGISTER_TOPIC_ECHO(Type, ...) TopicTypeRegistryItem { #Type, module::topic::type_id_of<app::Type>(), topic_echo_ensure_slot_adapter<app::Type>, topic_echo_handler_adapter<app::Type> },

static const auto kRegisteredTopicTypeRegistry = std::to_array<TopicTypeRegistryItem>({
#include "debug/shell/topic_echo_generated.inc"
#include "debug/shell/topic_echo_manual.inc"
});

#undef REGISTER_TOPIC_ECHO
#undef TOPIC_ECHO_COUNTED_ARRAY_FIELD
#undef TOPIC_ECHO_ARRAY_FIELD_PREVIEW
#undef TOPIC_ECHO_ARRAY_FIELD
#undef TOPIC_ECHO_FIELD

const TopicTypeRegistryItem* find_topic_type_item(module::topic::TypeId type_id)
{
    for (const auto& item : kManualTopicTypeRegistry) {
        if (item.type_id == type_id) {
            return &item;
        }
    }

    for (const auto& item : kRegisteredTopicTypeRegistry) {
        if (item.type_id == type_id) {
            return &item;
        }
    }

    return NULL;
}

void topic_registered_hook(const char* topic_name, module::topic::TypeId type_id, void* user_data)
{
    ARG_UNUSED(user_data);

    const auto* item = find_topic_type_item(type_id);
    if (item != NULL && item->ensure_slot != NULL) {
        (void)item->ensure_slot(topic_name);
    }
}

void print_supported_topic_types(const struct shell* sh)
{
    shell_print(sh, "Supported types:");
    for (const auto& item : kManualTopicTypeRegistry) {
        shell_print(sh, "  - %s", item.type_name);
    }
    for (const auto& item : kRegisteredTopicTypeRegistry) {
        shell_print(sh, "  - %s", item.type_name);
    }
}

const char* param_value_type_name(param::meta::ValueType type)
{
    switch (type) {
    case param::meta::ValueType::kInt:
        return "int";
    case param::meta::ValueType::kFloat:
        return "float";
    case param::meta::ValueType::kBool:
        return "bool";
    case param::meta::ValueType::kString:
        return "string";
    default:
        return "unknown";
    }
}

void format_param_entry_value(const param::meta::Entry& entry, char* buffer, std::size_t buffer_size)
{
    if (buffer_size == 0) {
        return;
    }

    buffer[0] = '\0';
    if (entry.format != nullptr) {
        entry.format(entry.value_ptr, buffer, buffer_size);
    }
    buffer[buffer_size - 1] = '\0';
}
}

static int cmd_topic_list(const struct shell* sh, size_t argc, char** argv)
{
    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    auto topics = module::topic::MessageCenter::instance().list_topics();
    if (topics.empty()) {
        shell_print(sh, "No topics found");
    } else {
        for (auto topic : topics) {
            shell_print(sh, "%s", topic.c_str());
        }
        shell_print(sh, "Total: %zu topic(s)", topics.size());
    }
    return 0;
}

static int cmd_topic_echo(const struct shell* sh, size_t argc, char** argv)
{
    if (argc < 2) {
        shell_warn(sh, "Usage: topic echo <topic_name>");
        return -EINVAL;
    }

    const char* topic_name = argv[1];
    auto& mc = module::topic::MessageCenter::instance();
    auto actual_tid = mc.get_topic_type_id(topic_name);
    const auto* type_item = find_topic_type_item(actual_tid);

    if (actual_tid == nullptr) {
        shell_warn(sh, "Topic '%s' not found", topic_name);
        return -ENOENT;
    }

    if (type_item == NULL) {
        shell_warn(sh, "Topic '%s' type is not supported by echo", topic_name);
        print_supported_topic_types(sh);
        return -ENOTSUP;
    }

    if (type_item->ensure_slot == NULL || !type_item->ensure_slot(topic_name)) {
        shell_warn(sh, "Topic '%s' failed to prepare shell subscriber", topic_name);
        return -ENOMEM;
    }

    bool expected = false;
    if (!g_topic_echo_session.active.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
        shell_warn(sh, "Another topic echo session is running");
        return -EBUSY;
    }

    g_topic_echo_session.stop.store(false, std::memory_order_release);

    g_topic_echo_ctx.sh = sh;
    g_topic_echo_ctx.handler = type_item->handler;
    std::strncpy(g_topic_echo_ctx.topic_name, topic_name, sizeof(g_topic_echo_ctx.topic_name) - 1);
    g_topic_echo_ctx.topic_name[sizeof(g_topic_echo_ctx.topic_name) - 1] = '\0';
    std::strncpy(g_topic_echo_ctx.type_name, type_item->type_name, sizeof(g_topic_echo_ctx.type_name) - 1);
    g_topic_echo_ctx.type_name[sizeof(g_topic_echo_ctx.type_name) - 1] = '\0';

    k_tid_t tid = k_thread_create(&topic_echo_thread,
        topic_echo_stack,
        K_THREAD_STACK_SIZEOF(topic_echo_stack),
        topic_echo_thread_entry,
        &g_topic_echo_ctx,
        NULL,
        NULL,
        7,
        0,
        K_NO_WAIT);

    if (tid == NULL) {
        g_topic_echo_session.active.store(false, std::memory_order_release);
        g_topic_echo_session.stop.store(false, std::memory_order_release);
        shell_error(sh, "Failed to start topic echo thread");
        return -EFAULT;
    }

    return 0;
}

namespace debug::shell {
#if CONFIG_SHELL_PARAM_DEBUG_MODE
::k_sem gimbal_shell_param_change_sem;
::k_sem shoot_shell_param_change_sem;
::k_sem chassis_shell_param_change_sem;
#endif
void shell_init()
{
#if CONFIG_SHELL_PARAM_DEBUG_MODE
    k_sem_init(&gimbal_shell_param_change_sem, 0, 1);
    k_sem_init(&chassis_shell_param_change_sem, 0, 1);
    k_sem_init(&shoot_shell_param_change_sem, 0, 1);
#endif
    ensure_topic_echo_hook_registered();
}

void ensure_topic_echo_hook_registered()
{
    static std::atomic<bool> installed { false };
    bool expected = false;
    if (!installed.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
        return;
    }

    auto& mc = module::topic::MessageCenter::instance();
    mc.set_topic_registered_hook(topic_registered_hook, NULL);

    auto topics = mc.list_topics();
    for (const auto& topic : topics) {
        auto tid = mc.get_topic_type_id(topic.c_str());
        const auto* item = find_topic_type_item(tid);
        if (item != NULL && item->ensure_slot != NULL) {
            (void)item->ensure_slot(topic.c_str());
        }
    }
}
}

static int cmd_topic_stop(const struct shell* sh, size_t argc, char** argv)
{
    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    if (!g_topic_echo_session.active.load(std::memory_order_acquire)) {
        shell_warn(sh, "No active topic echo session");
        return -ENOENT;
    }

    g_topic_echo_session.stop.store(true, std::memory_order_release);
    shell_print(sh, "Stop signal sent");
    return 0;
}

static int cmd_param_list(const struct shell* sh, size_t argc, char** argv)
{
    ARG_UNUSED(argc);
    ARG_UNUSED(argv);

    if (param::meta::kEntryCount == 0) {
        shell_print(sh, "No params found");
        return 0;
    }

    for (const auto& entry : param::meta::kEntries) {
        char value[128] = { 0 };
        format_param_entry_value(entry, value, sizeof(value));
        shell_print(sh, "%s = %s [%s %s]",
            entry.path,
            value,
            param_value_type_name(entry.type),
            entry.writable() ? "rw" : "ro");
    }

    shell_print(sh, "Total: %zu param(s)", param::meta::kEntryCount);
    return 0;
}

static int cmd_param_show(const struct shell* sh, size_t argc, char** argv)
{
    if (argc < 2) {
        shell_warn(sh, "Usage: param show <param_path>");
        return -EINVAL;
    }

    const auto* entry = param::meta::find_entry(argv[1]);
    if (entry == nullptr) {
        shell_warn(sh, "Param '%s' not found", argv[1]);
        return -ENOENT;
    }

    char value[128] = { 0 };
    format_param_entry_value(*entry, value, sizeof(value));
    shell_print(sh, "path: %s", entry->path);
    shell_print(sh, "type: %s", param_value_type_name(entry->type));
    shell_print(sh, "access: %s", entry->writable() ? "rw" : "ro");
    shell_print(sh, "value: %s", value);
    return 0;
}

static int cmd_param_set(const struct shell* sh, size_t argc, char** argv)
{
    if (argc < 3) {
        shell_warn(sh, "Usage: param set <param_path> <value>");
        return -EINVAL;
    }

    const auto* entry = param::meta::find_entry(argv[1]);
    if (entry == nullptr) {
        shell_warn(sh, "Param '%s' not found", argv[1]);
        return -ENOENT;
    }

    if (!entry->writable()) {
        shell_warn(sh, "Param '%s' is read-only", entry->path);
        return -EPERM;
    }

    if (entry->set == nullptr || !entry->set(entry->value_ptr, argv[2])) {
        shell_warn(sh, "Failed to set param '%s' to '%s'", entry->path, argv[2]);
        return -EINVAL;
    }

    char value[128] = { 0 };
    format_param_entry_value(*entry, value, sizeof(value));
#if CONFIG_SHELL_PARAM_DEBUG_MODE
    k_sem_give(&debug::shell::gimbal_shell_param_change_sem);
    k_sem_give(&debug::shell::shoot_shell_param_change_sem);
    k_sem_give(&debug::shell::chassis_shell_param_change_sem);
#endif
    shell_print(sh, "%s = %s", entry->path, value);
    return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_topic,
    SHELL_CMD(list, NULL, "List all topics", cmd_topic_list),
    SHELL_CMD(echo, NULL, "Echo messages of a topic", cmd_topic_echo),
    SHELL_CMD(stop, NULL, "Stop current topic echo session", cmd_topic_stop),
    SHELL_SUBCMD_SET_END);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_param,
    SHELL_CMD(list, NULL, "List all generated params", cmd_param_list),
    SHELL_CMD(show, NULL, "Show a generated param value", cmd_param_show),
    SHELL_CMD(set, NULL, "Set a writable generated param", cmd_param_set),
    SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(topic, &sub_topic, "Topic management commands", NULL);
SHELL_CMD_REGISTER(param, &sub_param, "Generated parameter commands", NULL);

#endif
