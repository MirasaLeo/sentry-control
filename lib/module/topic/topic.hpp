/**
 * @file topic.hpp
 * @author Mirasa
 * @brief 单例消息中心,提供发布订阅功能.
 * 单发布单订阅模式,每个主题最多支持一个发布者和多个订阅者.
 * 建议在初始化的时候创建和关联发布者、订阅者, 运行时动态修改关联关系可能会有性能问题.
 * @version 0.1
 *
 * @copyright Copyright (c) 2026
 *
 */
#pragma once

#include <array>
#include <cstring>
#include <string>
#include <vector>
#include <zephyr/kernel.h>

#include "utility/ring_buffer.hpp"

namespace module::topic {
constexpr std::size_t MAX_TOPIC_NAME_LEN = 64;
constexpr std::size_t MAX_TOPICS = 128;
constexpr std::size_t MAX_SUB_PER_TOPIC = 10;

using TypeId = const void*;

template <typename T>
inline TypeId type_id_of()
{
    static const char tag = 0;
    return &tag;
}

class MessageCenter;

template <typename T>
class ISubscriber {
public:
    virtual ~ISubscriber() = default;
    virtual bool push_internal(const T& msg) = 0;
};

template <typename T, std::size_t Size = 16>
class Subscriber : public ISubscriber<T> {
public:
    Subscriber() = default;

    bool pop(T& msg);

    bool pop(T* msg, std::size_t count);

private:
    bool push_internal(const T& msg) override { return buffer_.emplace_back(msg); }

    utility::RingBuffer<T, Size> buffer_;
};

class PublisherBase {
public:
    virtual ~PublisherBase();

    virtual TypeId get_type_id() const = 0;

    const char* get_name() const { return name_; }

protected:
    void set_name(const char* name);

    char name_[MAX_TOPIC_NAME_LEN] = { 0 };

    friend class MessageCenter;
};

template <typename T>
class Publisher : public PublisherBase {
public:
    std::size_t publish(const T& msg);

    TypeId get_type_id() const override { return type_id_of<T>(); }

private:
    bool link_subscriber(ISubscriber<T>* sub_ptr);

    bool unlink_subscriber(ISubscriber<T>* sub_ptr);

    std::atomic<std::size_t> active_subs_hint_ = 0;
    std::array<std::atomic<ISubscriber<T>*>, MAX_SUB_PER_TOPIC> subscribers_ = {};

    friend class MessageCenter;
};

class MessageCenter {
private:
    struct TopicRecord {
        char name[MAX_TOPIC_NAME_LEN] = { 0 };
        TypeId type_id = nullptr;
        PublisherBase* pub = nullptr;
        void* subs[MAX_SUB_PER_TOPIC] = { nullptr };
        std::size_t sub_count = 0;
    };

public:
    using TopicRegisteredHook = void (*)(const char* topic_name, TypeId type_id, void* user_data);

    static MessageCenter& instance();

    template <typename T>
    bool register_topic(Publisher<T>& pub, const char* name);

    void unregister_publisher(PublisherBase* pub);

    template <typename T, std::size_t Size>
    bool subscribe(Subscriber<T, Size>& sub, const char* name);

    template <typename T, std::size_t Size>
    bool unsubscribe(Subscriber<T, Size>& sub, const char* name);

    TypeId get_topic_type_id(const char* name);

    void set_topic_registered_hook(TopicRegisteredHook hook, void* user_data);

    std::vector<std::string> list_topics() const;

private:
    TopicRecord* find_or_create_topic(const char* name, TypeId t_id);

    MessageCenter()
    {
        k_mutex_init(&mutex);
    }

    TopicRecord topics_[MAX_TOPICS];
    std::atomic<size_t> topic_count_ = 0;
    std::atomic<TopicRegisteredHook> topic_registered_hook_ { nullptr };
    std::atomic<void*> topic_registered_hook_user_data_ { nullptr };

    struct k_mutex mutex;

    class MutexGuard {
    public:
        MutexGuard() = delete;
        MutexGuard(k_mutex& m)
            : mutex_(m)
        {
            k_mutex_lock(&mutex_, K_FOREVER);
        }

        ~MutexGuard()
        {
            k_mutex_unlock(&mutex_);
        }

    private:
        k_mutex& mutex_;
    };
};
}

#include "topic.tpp"