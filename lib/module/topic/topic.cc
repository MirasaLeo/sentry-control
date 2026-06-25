/**
 * @file topic.cc
 * @author Mirasa
 * @brief topic.hpp的非模板实现部分
 * @version 0.1
 *
 * @copyright Copyright (c) 2026
 *
 */
#include "topic.hpp"

namespace module::topic {
void PublisherBase::set_name(const char* name)
{
    std::strncpy(name_, name, MAX_TOPIC_NAME_LEN);
    name_[MAX_TOPIC_NAME_LEN - 1] = '\0';
}

MessageCenter& MessageCenter::instance()
{
    static MessageCenter* inst = new MessageCenter();
    return *inst;
}

void MessageCenter::unregister_publisher(PublisherBase* pub)
{
    MutexGuard guard(mutex);
    for (size_t i = 0; i < topic_count_; i++) {
        if (topics_[i].pub == pub) {
            topics_[i].pub = nullptr;

            break;
        }
    }
}

MessageCenter::TopicRecord* MessageCenter::find_or_create_topic(const char* name, TypeId t_id)
{
    for (size_t i = 0; i < topic_count_; i++) {
        if (std::strncmp(topics_[i].name, name, MAX_TOPIC_NAME_LEN) == 0) {
            if (topics_[i].type_id != nullptr && topics_[i].type_id != t_id) {
                return nullptr;
            }
            return &topics_[i];
        }
    }

    if (topic_count_ >= MAX_TOPICS) {
        return nullptr;
    }

    TopicRecord* new_record = &topics_[topic_count_++];
    std::strncpy(new_record->name, name, MAX_TOPIC_NAME_LEN - 1);
    new_record->name[MAX_TOPIC_NAME_LEN - 1] = '\0';
    new_record->type_id = t_id;

    return new_record;
}

TypeId MessageCenter::get_topic_type_id(const char* name)
{
    if (name == nullptr) {
        return nullptr;
    }

    MutexGuard guard(mutex);
    for (size_t i = 0; i < topic_count_; i++) {
        if (std::strncmp(topics_[i].name, name, MAX_TOPIC_NAME_LEN) == 0) {
            return topics_[i].type_id;
        }
    }
    return nullptr;
}

void MessageCenter::set_topic_registered_hook(TopicRegisteredHook hook, void* user_data)
{
    topic_registered_hook_user_data_.store(user_data, std::memory_order_release);
    topic_registered_hook_.store(hook, std::memory_order_release);
}

std::vector<std::string> MessageCenter::list_topics() const
{
    std::vector<std::string> topic_names;
    for (size_t i = 0; i < topic_count_; i++) {
        topic_names.emplace_back(topics_[i].name);
    }
    return topic_names;
}
}