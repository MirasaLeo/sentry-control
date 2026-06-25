#pragma once

#include "utility/immovable.hpp"

namespace module::board {
class Host : public utility::Immovable {
public:
    Host() = default;
    ~Host() = default;
};
}