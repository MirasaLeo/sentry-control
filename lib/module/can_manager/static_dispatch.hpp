#pragma once

#include "utility/user_assert.hpp"
#include <algorithm>
#include <array>
#include <cstdint>
#include <zephyr/drivers/can.h>

namespace module::static_dispatch {
using CanCallback = void (*)(const ::can_frame&);

struct CanEntry {
    uint32_t id;
    CanCallback handler;

    bool operator==(const CanEntry&) const = default;
};

template <std::size_t N>
struct CanDispatchTable {
    std::array<CanEntry, N> table;

    consteval CanDispatchTable(std::array<CanEntry, N> input)
        : table(input)
    {
        validate_and_sort();
    }

    template <typename... Args>
    consteval CanDispatchTable(Args... args)
        : table { args... }
    {
        validate_and_sort();
    }

    consteval void validate_and_sort()
    {
        std::ranges::sort(table, {}, &CanEntry::id);

        auto it = std::ranges::adjacent_find(table, {}, &CanEntry::id);
        if (it != table.end()) {
            assert_always(false && "Duplicate CAN ID detected in dispatch table!");
        }
    }

    [[nodiscard]] constexpr CanCallback find(uint32_t id) const
    {
        auto it = std::ranges::lower_bound(table, id, {}, &CanEntry::id);

        if (it != table.end() && it->id == id) {
            return it->handler;
        }
        return nullptr;
    }
};

template <typename... Args>
CanDispatchTable(Args...) -> CanDispatchTable<sizeof...(Args)>;

}