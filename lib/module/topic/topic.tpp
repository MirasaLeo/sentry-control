/**
 * @file topic.tpp
 * @author Mirasa
 * @brief topic.hpp的模板实现部分
 * @version 0.1
 *
 * @copyright Copyright (c) 2026
 *
 */
#pragma once

#include "./topic.hpp"

namespace module::topic {

template <typename T, std::size_t Size>
bool Subscriber<T, Size>::pop(T& msg)
{
    return buffer_.pop_front([&msg](T&& m) { msg = std::move(m); });
}

template <typename T, std::size_t Size>
bool Subscriber<T, Size>::pop(T* msg, std::size_t count)
{
    std::size_t index = 0;
    return buffer_.pop_front_multi([&msg, &index](T&& m) { msg[index++] = std::move(m); }, count);
}

template <typename T>
std::size_t Publisher<T>::publish(const T& msg)
{
    auto hint = active_subs_hint_.load(std::memory_order_relaxed);
    if (hint == 0) {
        return 0;
    }

    std::size_t drop_count = 0;
    std::size_t count = 0;

    for (auto& sub_atomic : subscribers_) {
        auto* sub = sub_atomic.load(std::memory_order_acquire);
        if (sub) {
            if (!sub->push_internal(msg)) {
                ++drop_count;
            }
            if (++count >= hint) {
                break;
            }
        }
    }
    return drop_count;
}

template <typename T>
bool Publisher<T>::link_subscriber(ISubscriber<T>* sub_ptr)
{
    for (auto& sub_atomic : subscribers_) {
        if (sub_atomic.load(std::memory_order_acquire) == sub_ptr) {
            return true;
        }
    }

    active_subs_hint_.fetch_add(1, std::memory_order_relaxed);
    for (auto& sub_atomic : subscribers_) {
        ISubscriber<T>* expected = nullptr;
        if (sub_atomic.compare_exchange_strong(
                expected, sub_ptr,
                std::memory_order_release, std::memory_order_relaxed)) {
            return true;
        }
    }

    active_subs_hint_.fetch_sub(1, std::memory_order_relaxed);
    return false;
}

template <typename T>
bool Publisher<T>::unlink_subscriber(ISubscriber<T>* sub_ptr)
{
    for (auto& sub_atomic : subscribers_) {
        ISubscriber<T>* expected = sub_ptr;
        if (sub_atomic.compare_exchange_strong(
                expected, nullptr,
                std::memory_order_acq_rel, std::memory_order_relaxed)) {
            active_subs_hint_.fetch_sub(1, std::memory_order_relaxed);
            return true;
        }
    }
    return false;
}

template <typename T>
bool MessageCenter::register_topic(Publisher<T>& pub, const char* name)
{
    TopicRegisteredHook hook = nullptr;
    void* hook_user_data = nullptr;

    {
        MutexGuard guard(mutex);
        TopicRecord* record = find_or_create_topic(name, type_id_of<T>());

        if (!record) {
            return false;
        }

        if (record->pub != nullptr) {
            return false;
        }

        record->pub = &pub;
        pub.set_name(name);

        for (size_t i = 0; i < record->sub_count; i++) {
            auto* sub_ptr = static_cast<ISubscriber<T>*>(record->subs[i]);
            pub.link_subscriber(sub_ptr);
        }

        hook = topic_registered_hook_.load(std::memory_order_acquire);
        hook_user_data = topic_registered_hook_user_data_.load(std::memory_order_acquire);
    }

    if (hook != nullptr) {
        hook(name, type_id_of<T>(), hook_user_data);
    }

    return true;
}

template <typename T, std::size_t Size>
bool MessageCenter::subscribe(Subscriber<T, Size>& sub, const char* name)
{
    MutexGuard guard(mutex);
    TopicRecord* record = find_or_create_topic(name, type_id_of<T>());

    if (!record) {
        return false;
    }

    if (record->sub_count >= MAX_SUB_PER_TOPIC) {
        return false;
    }

    for (size_t i = 0; i < record->sub_count; i++) {
        if (record->subs[i] == &sub)
            return true;
    }

    record->subs[record->sub_count++] = &sub;

    if (record->pub) {
        auto* pub_ptr = static_cast<Publisher<T>*>(record->pub);
        pub_ptr->link_subscriber(&sub);
    }

    return true;
}

template <typename T, std::size_t Size>
bool MessageCenter::unsubscribe(Subscriber<T, Size>& sub, const char* name)
{
    MutexGuard guard(mutex);

    for (size_t i = 0; i < topic_count_; i++) {
        auto& record = topics_[i];
        if (std::strncmp(record.name, name, MAX_TOPIC_NAME_LEN) == 0) {
            if (record.type_id != type_id_of<T>())
                return false;

            bool found = false;
            for (size_t j = 0; j < record.sub_count; j++) {
                if (record.subs[j] == &sub) {
                    found = true;
                    for (size_t k = j; k < record.sub_count - 1; k++) {
                        record.subs[k] = record.subs[k + 1];
                    }
                    record.sub_count--;
                    break;
                }
            }

            if (found && record.pub) {
                auto* pub_ptr = static_cast<Publisher<T>*>(record.pub);
                pub_ptr->unlink_subscriber(&sub);
            }
            return found;
        }
    }
    return false;
}

inline PublisherBase::~PublisherBase()
{
    if (name_[0] != '\0') {
        MessageCenter::instance().unregister_publisher(this);
    }
}
}
