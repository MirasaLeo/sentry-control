#pragma once

#include <array>
#include <bit>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <span>
#include <tuple>
#include <type_traits>
#include <utility>

/**
 * @file serialization.hpp
 * @brief 面向 Zephyr RTOS 的 C++23 二进制序列化/反序列化库。
 *
 * 特点：
 * - 纯头文件，零堆分配。
 * - 通过 Status / Result 返回错误，不依赖异常。
 * - 支持编译期固定大小推导 `fixed_size_v<T>`。
 * - 支持通过 `serializable_fields<T>` 自动展开普通结构体字段。
 * - 支持通过 `codec<T>` 精确控制 bitfield、压缩协议和变长格式。
 *
 * 设计上明确避免“直接按对象内存布局 memcpy 整个结构体”作为默认行为，
 * 因为这会把 ABI 对齐、padding 和 bitfield 布局不确定性带入协议层。
 */
namespace module::serialization {

/// 用于表示“该类型的序列化大小不是编译期常量”。
inline constexpr std::size_t dynamic_size = static_cast<std::size_t>(-1);

/// 线上的目标字节序。
enum class Endian {
    Little,
    Big,
    Native = std::endian::native == std::endian::little ? Little : Big,
};

/// 统一的编解码错误码。
enum class Error {
    None = 0,
    BufferTooSmall,
    InvalidData,
    LengthOverflow,
};

/// 不返回值对象时使用的状态返回结构。
struct Status {
    Error error = Error::None;
    std::size_t bytes = 0;

    [[nodiscard]] constexpr explicit operator bool() const
    {
        return error == Error::None;
    }
};

/// 返回对象值时使用的结果结构。
template <typename T>
struct Result {
    T value {};
    Error error = Error::None;
    std::size_t bytes = 0;

    [[nodiscard]] constexpr explicit operator bool() const
    {
        return error == Error::None;
    }
};

namespace detail {
class Writer;
class Reader;
}

using Writer = detail::Writer;
using Reader = detail::Reader;

/**
 * @brief 自定义编解码扩展点。
 *
 * 适用场景：
 * - bitfield 协议体
 * - 变长消息
 * - 字段顺序、长度前缀、压缩规则与内存布局不同的格式
 *
 * 推荐接口：
 * @code
 * template <>
 * struct module::serialization::codec<MyType> {
 *     static constexpr std::size_t fixed_size = module::serialization::dynamic_size;
 *     static constexpr std::size_t size(const MyType& value);
 *     static constexpr module::serialization::Status encode(module::serialization::Writer& writer, const MyType& value);
 *     static constexpr module::serialization::Status decode(module::serialization::Reader& reader, MyType& value);
 * };
 * @endcode
 */
template <typename T>
struct codec { };

/**
 * @brief 普通结构体字段列表扩展点。
 *
 * 适用于按字段顺序直接编码的普通结构体。
 * 不建议用于 bitfield、依赖 packing 的协议结构或需要手工压缩的格式。
 */
template <typename T>
struct serializable_fields { };

/// 固定长度序列包装器，仅编码元素本体，不带长度前缀。
template <typename T>
struct fixed_length_span {
    using element_type = T;

    std::span<T> view {};

    constexpr fixed_length_span() = default;

    constexpr explicit fixed_length_span(std::span<T> span)
        : view(span)
    {
    }

    template <std::size_t N>
    constexpr explicit fixed_length_span(std::array<std::remove_const_t<T>, N>& array)
        : view(array)
    {
    }

    template <std::size_t N>
    constexpr explicit fixed_length_span(const std::array<std::remove_const_t<T>, N>& array)
        requires std::is_const_v<T>
        : view(array)
    {
    }
};

template <typename T>
fixed_length_span(std::span<T>) -> fixed_length_span<T>;

template <typename T, std::size_t N>
fixed_length_span(std::array<T, N>&) -> fixed_length_span<T>;

template <typename T, std::size_t N>
fixed_length_span(const std::array<T, N>&) -> fixed_length_span<const T>;

/// 变长序列包装器，先编码长度，再编码元素内容。
template <typename T, typename LengthT = std::uint32_t>
struct length_prefixed_span {
    using element_type = T;
    using length_type = LengthT;

    std::span<T> view {};

    constexpr length_prefixed_span() = default;

    constexpr explicit length_prefixed_span(std::span<T> span)
        : view(span)
    {
    }

    template <std::size_t N>
    constexpr explicit length_prefixed_span(std::array<std::remove_const_t<T>, N>& array)
        : view(array)
    {
    }

    template <std::size_t N>
    constexpr explicit length_prefixed_span(const std::array<std::remove_const_t<T>, N>& array)
        requires std::is_const_v<T>
        : view(array)
    {
    }
};

template <typename T, typename LengthT = std::uint32_t>
length_prefixed_span(std::span<T>) -> length_prefixed_span<T, LengthT>;

template <typename T, std::size_t N, typename LengthT = std::uint32_t>
length_prefixed_span(std::array<T, N>&) -> length_prefixed_span<T, LengthT>;

template <typename T, std::size_t N, typename LengthT = std::uint32_t>
length_prefixed_span(const std::array<T, N>&) -> length_prefixed_span<const T, LengthT>;

/// 辅助函数：将成员指针打包为字段列表，供 `serializable_fields<T>::members()` 返回。
template <auto... Members>
consteval auto fields()
{
    return std::tuple { Members... };
}

namespace detail {

template <typename T>
using remove_cvref_t = std::remove_cv_t<std::remove_reference_t<T>>;

template <typename T>
constexpr bool dependent_false_v = false;

template <typename T>
inline constexpr bool is_std_array_v = false;

template <typename T, std::size_t N>
inline constexpr bool is_std_array_v<std::array<T, N>> = true;

template <typename T>
inline constexpr bool is_std_optional_v = false;

template <typename T>
inline constexpr bool is_std_optional_v<std::optional<T>> = true;

template <typename T>
inline constexpr bool is_fixed_length_span_v = false;

template <typename T>
inline constexpr bool is_fixed_length_span_v<fixed_length_span<T>> = true;

template <typename T>
inline constexpr bool is_length_prefixed_span_v = false;

template <typename T, typename LengthT>
inline constexpr bool is_length_prefixed_span_v<length_prefixed_span<T, LengthT>> = true;

template <typename MemberPtr>
struct member_pointer_traits;

template <typename Class, typename Member>
struct member_pointer_traits<Member Class::*> {
    using class_type = Class;
    using member_type = Member;
};

template <typename T>
concept byte_like = std::same_as<remove_cvref_t<T>, std::byte>
    || std::same_as<remove_cvref_t<T>, std::uint8_t>
    || std::same_as<remove_cvref_t<T>, std::int8_t>
    || std::same_as<remove_cvref_t<T>, unsigned char>
    || std::same_as<remove_cvref_t<T>, char>;

template <typename T>
concept arithmetic_wire_type = (std::is_integral_v<T> || std::is_floating_point_v<T> || std::is_enum_v<T>)
    && !std::same_as<remove_cvref_t<T>, bool>;

template <typename T>
concept codec_has_fixed_size = requires {
    { codec<T>::fixed_size } -> std::convertible_to<std::size_t>;
};

template <typename T>
concept codec_has_size = requires(const T& value) {
    { codec<T>::size(value) } -> std::convertible_to<std::size_t>;
};

template <typename T>
concept codec_encodable = requires(Writer& writer, const T& value) {
    { codec<T>::encode(writer, value) } -> std::same_as<Status>;
};

template <typename T>
concept codec_decodable = requires(Reader& reader, T& value) {
    { codec<T>::decode(reader, value) } -> std::same_as<Status>;
};

template <typename T>
concept has_custom_codec = codec_encodable<T> && codec_decodable<T>;

template <typename T>
concept has_field_list = requires {
    { serializable_fields<T>::members() };
};

template <typename UInt>
constexpr UInt byteswap_unsigned(UInt value)
    requires std::is_unsigned_v<UInt>
{
    if constexpr (sizeof(UInt) == 1) {
        return value;
    } else if constexpr (sizeof(UInt) == 2) {
        return static_cast<UInt>((value >> 8) | (value << 8));
    } else if constexpr (sizeof(UInt) == 4) {
        return static_cast<UInt>(
            ((value & 0x000000FFu) << 24)
            | ((value & 0x0000FF00u) << 8)
            | ((value & 0x00FF0000u) >> 8)
            | ((value & 0xFF000000u) >> 24));
    } else if constexpr (sizeof(UInt) == 8) {
        return static_cast<UInt>(
            ((value & 0x00000000000000FFull) << 56)
            | ((value & 0x000000000000FF00ull) << 40)
            | ((value & 0x0000000000FF0000ull) << 24)
            | ((value & 0x00000000FF000000ull) << 8)
            | ((value & 0x000000FF00000000ull) >> 8)
            | ((value & 0x0000FF0000000000ull) >> 24)
            | ((value & 0x00FF000000000000ull) >> 40)
            | ((value & 0xFF00000000000000ull) >> 56));
    } else {
        UInt result = 0;
        for (std::size_t index = 0; index < sizeof(UInt); ++index) {
            result <<= 8;
            result |= static_cast<UInt>(value & static_cast<UInt>(0xFF));
            value >>= 8;
        }
        return result;
    }
}

template <typename T>
constexpr auto to_unsigned_like(T value)
{
    using raw_t = remove_cvref_t<T>;

    if constexpr (std::is_enum_v<raw_t>) {
        using underlying_t = std::underlying_type_t<raw_t>;
        return static_cast<std::make_unsigned_t<underlying_t>>(static_cast<underlying_t>(value));
    } else {
        return static_cast<std::make_unsigned_t<raw_t>>(value);
    }
}

template <typename T, typename U>
constexpr T from_unsigned_like(U value)
{
    using raw_t = remove_cvref_t<T>;

    if constexpr (std::is_enum_v<raw_t>) {
        using underlying_t = std::underlying_type_t<raw_t>;
        return static_cast<raw_t>(static_cast<underlying_t>(value));
    } else {
        return static_cast<raw_t>(value);
    }
}

template <typename T>
constexpr bool endian_swap_required(Endian order)
{
    if constexpr (sizeof(remove_cvref_t<T>) == 1) {
        return false;
    } else {
        return (std::endian::native == std::endian::little && order == Endian::Big)
            || (std::endian::native == std::endian::big && order == Endian::Little);
    }
}

template <typename T>
constexpr auto swap_endian_if_needed(T value, Endian order)
{
    using raw_t = remove_cvref_t<T>;

    if constexpr (sizeof(raw_t) == 1) {
        return value;
    } else if constexpr (std::is_integral_v<raw_t> || std::is_enum_v<raw_t>) {
        auto bits = to_unsigned_like(value);
        if (endian_swap_required<raw_t>(order)) {
            bits = byteswap_unsigned(bits);
        }
        return from_unsigned_like<T>(bits);
    } else if constexpr (std::is_floating_point_v<raw_t>) {
        using bits_t = std::conditional_t<sizeof(raw_t) == 4, std::uint32_t, std::uint64_t>;
        bits_t bits = std::bit_cast<bits_t>(value);
        if (endian_swap_required<raw_t>(order)) {
            bits = byteswap_unsigned(bits);
        }
        return std::bit_cast<raw_t>(bits);
    } else {
        static_assert(dependent_false_v<T>, "Endian swap only supports arithmetic and enum wire types.");
    }
}

template <typename T>
consteval std::size_t compute_fixed_size();

template <typename T>
inline constexpr std::size_t fixed_size_v = compute_fixed_size<remove_cvref_t<T>>();

template <typename T>
constexpr std::size_t serialized_size(const T& value);

template <typename T>
constexpr Status encode_into(Writer& writer, const T& value);

template <typename T>
constexpr Status decode_from(Reader& reader, T& value);

class Writer {
public:
    /// 使用调用者提供的输出缓冲区构造 writer，不持有所有权。
    constexpr explicit Writer(std::span<std::byte> buffer, Endian order = Endian::Native)
        : buffer_(buffer)
        , order_(order)
    {
    }

    [[nodiscard]] constexpr std::size_t remaining() const { return buffer_.size() - offset_; }
    [[nodiscard]] constexpr std::size_t bytes_written() const { return offset_; }
    [[nodiscard]] constexpr Endian order() const { return order_; }
    [[nodiscard]] constexpr Error error() const { return error_; }
    [[nodiscard]] constexpr bool ok() const { return error_ == Error::None; }

    [[nodiscard]] constexpr Status status() const
    {
        return { error_, offset_ };
    }

    constexpr void set_error(Error error)
    {
        if (error_ == Error::None) {
            error_ = error;
        }
    }

    constexpr bool advance(std::size_t count)
    {
        if (remaining() < count) {
            set_error(Error::BufferTooSmall);
            return false;
        }
        offset_ += count;
        return true;
    }

    /// 写入原始字节块，适合在自定义 `codec<T>` 中复用。
    constexpr bool write_bytes(const void* data, std::size_t size)
    {
        if (remaining() < size) {
            set_error(Error::BufferTooSmall);
            return false;
        }

        std::memcpy(buffer_.data() + offset_, data, size);
        offset_ += size;
        return true;
    }

    constexpr bool write_bytes(std::span<const std::byte> data)
    {
        return write_bytes(data.data(), data.size());
    }

    /// 写入单个标量值，并在必要时进行端序转换。
    template <typename T>
    constexpr bool write_scalar(const T& value)
        requires arithmetic_wire_type<T> || std::same_as<remove_cvref_t<T>, bool>
    {
        using raw_t = remove_cvref_t<T>;

        if constexpr (std::same_as<raw_t, bool>) {
            const std::uint8_t encoded = value ? 1U : 0U;
            return write_bytes(&encoded, sizeof(encoded));
        } else {
            const raw_t encoded = swap_endian_if_needed(value, order_);
            return write_bytes(&encoded, sizeof(encoded));
        }
    }

private:
    std::span<std::byte> buffer_;
    std::size_t offset_ = 0;
    Endian order_;
    Error error_ = Error::None;
};

class Reader {
public:
    /// 使用调用者提供的输入缓冲区构造 reader，不持有所有权。
    constexpr explicit Reader(std::span<const std::byte> buffer, Endian order = Endian::Native)
        : buffer_(buffer)
        , order_(order)
    {
    }

    [[nodiscard]] constexpr std::size_t remaining() const { return buffer_.size() - offset_; }
    [[nodiscard]] constexpr std::size_t bytes_read() const { return offset_; }
    [[nodiscard]] constexpr Endian order() const { return order_; }
    [[nodiscard]] constexpr Error error() const { return error_; }
    [[nodiscard]] constexpr bool ok() const { return error_ == Error::None; }

    [[nodiscard]] constexpr Status status() const
    {
        return { error_, offset_ };
    }

    constexpr void set_error(Error error)
    {
        if (error_ == Error::None) {
            error_ = error;
        }
    }

    constexpr bool advance(std::size_t count)
    {
        if (remaining() < count) {
            set_error(Error::BufferTooSmall);
            return false;
        }
        offset_ += count;
        return true;
    }

    /// 读取原始字节块，适合在自定义 `codec<T>` 中复用。
    constexpr bool read_bytes(void* data, std::size_t size)
    {
        if (remaining() < size) {
            set_error(Error::BufferTooSmall);
            return false;
        }

        std::memcpy(data, buffer_.data() + offset_, size);
        offset_ += size;
        return true;
    }

    /// 读取单个标量值，并在必要时进行端序转换。
    template <typename T>
    constexpr bool read_scalar(T& value)
        requires arithmetic_wire_type<T> || std::same_as<remove_cvref_t<T>, bool>
    {
        using raw_t = remove_cvref_t<T>;

        if constexpr (std::same_as<raw_t, bool>) {
            std::uint8_t encoded = 0;
            if (!read_bytes(&encoded, sizeof(encoded))) {
                return false;
            }
            if (encoded > 1U) {
                set_error(Error::InvalidData);
                return false;
            }
            value = encoded != 0U;
            return true;
        } else {
            raw_t encoded {};
            if (!read_bytes(&encoded, sizeof(encoded))) {
                return false;
            }
            value = swap_endian_if_needed(encoded, order_);
            return true;
        }
    }

private:
    std::span<const std::byte> buffer_;
    std::size_t offset_ = 0;
    Endian order_;
    Error error_ = Error::None;
};

template <typename Element>
constexpr std::size_t serialized_span_size(std::span<const Element> view)
{
    // 定长元素可直接做乘法推导，变长元素则逐个求和。
    if constexpr (fixed_size_v<Element> != dynamic_size) {
        return view.size() * fixed_size_v<Element>;
    } else {
        std::size_t total = 0;
        for (const auto& element : view) {
            total += serialized_size(element);
        }
        return total;
    }
}

template <typename Element>
constexpr Status encode_span(Writer& writer, std::span<const Element> view)
{
    if constexpr (byte_like<Element>) {
        if (!writer.write_bytes(view.data(), view.size_bytes())) {
            return writer.status();
        }
        return writer.status();
    } else {
        for (const auto& element : view) {
            if (const auto status = encode_into(writer, element); !status) {
                return status;
            }
        }
        return writer.status();
    }
}

template <typename Element>
constexpr Status decode_span(Reader& reader, std::span<Element> view)
{
    static_assert(!std::is_const_v<Element>, "Cannot deserialize into a const span.");

    if constexpr (byte_like<Element>) {
        if (!reader.read_bytes(view.data(), view.size_bytes())) {
            return reader.status();
        }
        return reader.status();
    } else {
        for (auto& element : view) {
            if (const auto status = decode_from(reader, element); !status) {
                return status;
            }
        }
        return reader.status();
    }
}

template <typename T>
consteval std::size_t compute_members_fixed_size()
{
    constexpr auto members = serializable_fields<T>::members();
    std::size_t total = 0;
    bool is_dynamic = false;

    // 只要任一成员是变长类型，整个对象就是变长类型。
    std::apply(
        [&]<typename... Members>(Members...) {
            (([&] {
                using member_t = typename member_pointer_traits<remove_cvref_t<Members>>::member_type;
                constexpr std::size_t member_size = fixed_size_v<member_t>;
                if constexpr (member_size == dynamic_size) {
                    is_dynamic = true;
                } else {
                    total += member_size;
                }
            }()),
                ...);
        },
        members);

    return is_dynamic ? dynamic_size : total;
}

template <typename T>
consteval std::size_t compute_fixed_size()
{
    using raw_t = remove_cvref_t<T>;

    if constexpr (codec_has_fixed_size<raw_t>) {
        return codec<raw_t>::fixed_size;
    } else if constexpr (std::same_as<raw_t, bool>) {
        return 1;
    } else if constexpr (arithmetic_wire_type<raw_t>) {
        return sizeof(raw_t);
    } else if constexpr (is_std_array_v<raw_t>) {
        using element_t = typename raw_t::value_type;
        constexpr std::size_t element_size = fixed_size_v<element_t>;
        if constexpr (element_size == dynamic_size) {
            return dynamic_size;
        } else {
            return std::tuple_size_v<raw_t> * element_size;
        }
    } else if constexpr (is_std_optional_v<raw_t>) {
        using value_t = typename raw_t::value_type;
        constexpr std::size_t value_size = fixed_size_v<value_t>;
        if constexpr (value_size == dynamic_size) {
            return dynamic_size;
        } else {
            return 1 + value_size;
        }
    } else if constexpr (is_fixed_length_span_v<raw_t> || is_length_prefixed_span_v<raw_t>) {
        return dynamic_size;
    } else if constexpr (has_field_list<raw_t>) {
        return compute_members_fixed_size<raw_t>();
    } else {
        return dynamic_size;
    }
}

template <typename T>
constexpr std::size_t size_of_members(const T& value)
{
    constexpr auto members = serializable_fields<T>::members();
    std::size_t total = 0;

    std::apply(
        [&]<typename... Members>(Members... member_ptrs) {
            ((total += serialized_size(value.*member_ptrs)), ...);
        },
        members);

    return total;
}

template <typename T>
constexpr Status encode_members(Writer& writer, const T& value)
{
    constexpr auto members = serializable_fields<T>::members();
    const bool ok = std::apply(
        [&]<typename... Members>(Members... member_ptrs) {
            return ((static_cast<bool>(encode_into(writer, value.*member_ptrs))) && ...);
        },
        members);

    if (!ok) {
        return writer.status();
    }
    return writer.status();
}

template <typename T>
constexpr Status decode_members(Reader& reader, T& value)
{
    constexpr auto members = serializable_fields<T>::members();
    const bool ok = std::apply(
        [&]<typename... Members>(Members... member_ptrs) {
            return ((static_cast<bool>(decode_from(reader, value.*member_ptrs))) && ...);
        },
        members);

    if (!ok) {
        return reader.status();
    }
    return reader.status();
}

template <typename T>
constexpr std::size_t serialized_size(const T& value)
{
    using raw_t = remove_cvref_t<T>;

    if constexpr (codec_has_size<raw_t>) {
        return codec<raw_t>::size(value);
    } else if constexpr (fixed_size_v<raw_t> != dynamic_size) {
        return fixed_size_v<raw_t>;
    } else if constexpr (is_std_array_v<raw_t>) {
        return serialized_span_size(std::span<const typename raw_t::value_type>(value));
    } else if constexpr (is_std_optional_v<raw_t>) {
        return value ? 1 + serialized_size(*value) : 1;
    } else if constexpr (is_fixed_length_span_v<raw_t>) {
        return serialized_span_size(std::span<const typename raw_t::element_type>(value.view));
    } else if constexpr (is_length_prefixed_span_v<raw_t>) {
        using length_t = typename raw_t::length_type;
        static_assert(std::unsigned_integral<length_t>, "Length prefix type must be an unsigned integer.");
        return fixed_size_v<length_t> + serialized_span_size(std::span<const typename raw_t::element_type>(value.view));
    } else if constexpr (has_field_list<raw_t>) {
        return size_of_members(value);
    } else {
        static_assert(dependent_false_v<T>, "Type is not serializable. Define codec<T> or serializable_fields<T>.");
    }
}

template <typename T>
constexpr Status encode_into(Writer& writer, const T& value)
{
    using raw_t = remove_cvref_t<T>;

    // 编码优先级：
    // 1. 自定义 codec<T>
    // 2. 内建标量/数组/optional/span 包装器
    // 3. 结构体字段列表展开
    if constexpr (codec_encodable<raw_t>) {
        return codec<raw_t>::encode(writer, value);
    } else if constexpr (std::same_as<raw_t, bool> || arithmetic_wire_type<raw_t>) {
        if (!writer.write_scalar(value)) {
            return writer.status();
        }
        return writer.status();
    } else if constexpr (is_std_array_v<raw_t>) {
        return encode_span(writer, std::span<const typename raw_t::value_type>(value));
    } else if constexpr (is_std_optional_v<raw_t>) {
        const bool has_value = value.has_value();
        if (const auto status = encode_into(writer, has_value); !status) {
            return status;
        }
        if (has_value) {
            return encode_into(writer, *value);
        }
        return writer.status();
    } else if constexpr (is_fixed_length_span_v<raw_t>) {
        return encode_span(writer, std::span<const typename raw_t::element_type>(value.view));
    } else if constexpr (is_length_prefixed_span_v<raw_t>) {
        using length_t = typename raw_t::length_type;
        static_assert(std::unsigned_integral<length_t>, "Length prefix type must be an unsigned integer.");

        if (value.view.size() > std::numeric_limits<length_t>::max()) {
            writer.set_error(Error::LengthOverflow);
            return writer.status();
        }

        const length_t count = static_cast<length_t>(value.view.size());
        if (const auto status = encode_into(writer, count); !status) {
            return status;
        }
        return encode_span(writer, std::span<const typename raw_t::element_type>(value.view));
    } else if constexpr (has_field_list<raw_t>) {
        return encode_members(writer, value);
    } else {
        static_assert(dependent_false_v<T>, "Type is not serializable. Define codec<T> or serializable_fields<T>.");
    }
}

template <typename T>
constexpr Status decode_from(Reader& reader, T& value)
{
    using raw_t = remove_cvref_t<T>;

    // 解码分派规则与 encode_into 对称，保证编码和解码路径一致。
    if constexpr (codec_decodable<raw_t>) {
        return codec<raw_t>::decode(reader, value);
    } else if constexpr (std::same_as<raw_t, bool> || arithmetic_wire_type<raw_t>) {
        if (!reader.read_scalar(value)) {
            return reader.status();
        }
        return reader.status();
    } else if constexpr (is_std_array_v<raw_t>) {
        return decode_span(reader, std::span<typename raw_t::value_type>(value));
    } else if constexpr (is_std_optional_v<raw_t>) {
        bool has_value = false;
        if (const auto status = decode_from(reader, has_value); !status) {
            return status;
        }
        if (!has_value) {
            value.reset();
            return reader.status();
        }
        typename raw_t::value_type inner {};
        if (const auto status = decode_from(reader, inner); !status) {
            return status;
        }
        value = std::move(inner);
        return reader.status();
    } else if constexpr (is_fixed_length_span_v<raw_t>) {
        return decode_span(reader, value.view);
    } else if constexpr (is_length_prefixed_span_v<raw_t>) {
        static_assert(!std::is_const_v<typename raw_t::element_type>, "Cannot deserialize into a const span.");

        using length_t = typename raw_t::length_type;
        static_assert(std::unsigned_integral<length_t>, "Length prefix type must be an unsigned integer.");

        length_t count = 0;
        if (const auto status = decode_from(reader, count); !status) {
            return status;
        }

        const std::size_t actual_count = static_cast<std::size_t>(count);
        if (actual_count > value.view.size()) {
            reader.set_error(Error::LengthOverflow);
            return reader.status();
        }

        if (const auto status = decode_span(reader, value.view.first(actual_count)); !status) {
            return status;
        }

        value.view = value.view.first(actual_count);
        return reader.status();
    } else if constexpr (has_field_list<raw_t>) {
        return decode_members(reader, value);
    } else {
        static_assert(dependent_false_v<T>, "Type is not serializable. Define codec<T> or serializable_fields<T>.");
    }
}

} // namespace detail

/// 若类型是定长可编码对象，则该值为其固定序列化字节数；否则为 `dynamic_size`。
template <typename T>
inline constexpr std::size_t fixed_size_v = detail::fixed_size_v<T>;

/// 满足本库编解码约束的类型概念。
template <typename T>
concept Serializable = requires(std::span<std::byte> output, std::span<const std::byte> input, T value) {
    { detail::serialized_size(value) } -> std::convertible_to<std::size_t>;
    { detail::encode_into(std::declval<Writer&>(), value) } -> std::same_as<Status>;
    { detail::decode_from(std::declval<Reader&>(), value) } -> std::same_as<Status>;
    { output };
    { input };
};

/// 返回对象编码后的总字节数。
template <typename T>
constexpr std::size_t serialized_size(const T& value)
{
    return detail::serialized_size(value);
}

/// 将对象编码到指定缓冲区。
template <typename T>
constexpr Status serialize_to(std::span<std::byte> output, const T& value, Endian order = Endian::Native)
{
    detail::Writer writer(output, order);
    return detail::encode_into(writer, value);
}

/// 向已有 writer 继续追加编码，便于自定义 codec<T> 递归复用。
template <typename T>
constexpr Status serialize_to(Writer& writer, const T& value)
{
    return detail::encode_into(writer, value);
}

/// `serialize_to(std::span<std::byte>, ...)` 的数组重载。
template <typename T, std::size_t N>
constexpr Status serialize_to(std::array<std::byte, N>& output, const T& value, Endian order = Endian::Native)
{
    return serialize_to(std::span<std::byte>(output), value, order);
}

/// 从输入缓冲区中解码出一个对象。
template <typename T>
constexpr Result<T> deserialize_from(std::span<const std::byte> input, Endian order = Endian::Native)
{
    T value {};
    detail::Reader reader(input, order);
    const Status status = detail::decode_from(reader, value);
    return { std::move(value), status.error, status.bytes };
}

/// `deserialize_from(std::span<const std::byte>, ...)` 的数组重载。
template <typename T, std::size_t N>
constexpr Result<T> deserialize_from(const std::array<std::byte, N>& input, Endian order = Endian::Native)
{
    return deserialize_from<T>(std::span<const std::byte>(input), order);
}

/// 将输入缓冲区解码到已有对象实例中。
template <typename T>
constexpr Status deserialize_into(std::span<const std::byte> input, T& value, Endian order = Endian::Native)
{
    detail::Reader reader(input, order);
    return detail::decode_from(reader, value);
}

/// 从已有 reader 继续读取，便于自定义 codec<T> 递归复用。
template <typename T>
constexpr Status deserialize_into(Reader& reader, T& value)
{
    return detail::decode_from(reader, value);
}

/// 对定长类型直接返回“恰好长度”的字节数组。
template <typename T>
    requires(fixed_size_v<T> != dynamic_size)
constexpr Result<std::array<std::byte, fixed_size_v<T>>> serialize(const T& value, Endian order = Endian::Native)
{
    std::array<std::byte, fixed_size_v<T>> buffer {};
    const Status status = serialize_to(buffer, value, order);
    return { buffer, status.error, status.bytes };
}

/// 构造固定长度序列包装器，不写长度前缀。
template <typename T>
constexpr auto as_fixed_span(std::span<T> view)
{
    return fixed_length_span<T> { view };
}

/// 固定长度数组包装器版本。
template <typename T, std::size_t N>
constexpr auto as_fixed_span(std::array<T, N>& array)
{
    return fixed_length_span<T> { std::span<T>(array) };
}

/// 固定长度 const 数组包装器版本。
template <typename T, std::size_t N>
constexpr auto as_fixed_span(const std::array<T, N>& array)
{
    return fixed_length_span<const T> { std::span<const T>(array) };
}

/// 构造变长序列包装器，会先写长度前缀再写元素。
template <typename LengthT = std::uint32_t, typename T>
constexpr auto as_length_prefixed(std::span<T> view)
{
    return length_prefixed_span<T, LengthT> { view };
}

/// 变长数组包装器版本。
template <typename LengthT = std::uint32_t, typename T, std::size_t N>
constexpr auto as_length_prefixed(std::array<T, N>& array)
{
    return length_prefixed_span<T, LengthT> { std::span<T>(array) };
}

/// 变长 const 数组包装器版本。
template <typename LengthT = std::uint32_t, typename T, std::size_t N>
constexpr auto as_length_prefixed(const std::array<T, N>& array)
{
    return length_prefixed_span<const T, LengthT> { std::span<const T>(array) };
}

} // namespace module::serialization
