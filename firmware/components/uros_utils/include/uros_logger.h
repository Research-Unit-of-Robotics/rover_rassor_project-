#ifndef UROS_LOGGER_H
#define UROS_LOGGER_H

#include "sdkconfig.h"

// Provide a default fallback just in case the Kconfig header isn't generated yet
#ifndef CONFIG_SAFE_LOG_LEVEL
    #define CONFIG_SAFE_LOG_LEVEL 3 // Default to INFO
#endif

#ifndef CONFIG_UROS_LOG_QUEUE_SIZE
    #define CONFIG_UROS_LOG_QUEUE_SIZE 5
#endif

#ifdef CONFIG_ENABLE_MICROROS_LOGGING
    #include <rcl_interfaces/msg/log.h>
    #include <rclc/rclc.h>
    #include <string.h>
    #include <stdio.h>
    #include <stdbool.h>
    #include "freertos/FreeRTOS.h"
    #include "freertos/queue.h"

    extern rcl_publisher_t log_publisher;
    extern rcl_interfaces__msg__Log log_msg;
    extern QueueHandle_t uros_log_queue;

    typedef enum {
        UROS_LOG_DEBUG = rcl_interfaces__msg__Log__DEBUG,
        UROS_LOG_INFO  = rcl_interfaces__msg__Log__INFO,
        UROS_LOG_WARN  = rcl_interfaces__msg__Log__WARN,
        UROS_LOG_ERROR = rcl_interfaces__msg__Log__ERROR,
        UROS_LOG_FATAL = rcl_interfaces__msg__Log__FATAL,
    } uros_log_level_t;

    #define UROS_LOG_MAX_TAG_LEN 32
    #define UROS_LOG_MAX_MSG_LEN 128

    typedef struct {
        uros_log_level_t level;
        char tag[UROS_LOG_MAX_TAG_LEN];
        char msg[UROS_LOG_MAX_MSG_LEN];
    } uros_log_entry_t;

    void init_microros_log_queue(void);
    void init_microros_logging(rcl_node_t * node);
    void microros_log(uros_log_level_t level, const char* tag, const char* fmt, ...);
    bool async_safe_log(uros_log_level_t level, const char* tag, const char* fmt, ...) __attribute__((format(printf, 3, 4)));

    // Initialize only if logging is enabled AND level is above NONE (0)
    #if CONFIG_SAFE_LOG_LEVEL > 0
        #define UROS_INIT_LOGGING(node)         init_microros_logging(node)
    #else
        #define UROS_INIT_LOGGING(node)         do {} while(0)
    #endif

    // Direct synchronous logging macros (use only from micro-ROS task context)
    // Level 1: ERROR
    #if CONFIG_SAFE_LOG_LEVEL >= 1
        #define UROS_LOGE(tag, fmt, ...)        microros_log(UROS_LOG_ERROR, tag, fmt, ##__VA_ARGS__)
    #else
        #define UROS_LOGE(tag, fmt, ...)        do {} while(0)
    #endif

    // Level 2: WARN
    #if CONFIG_SAFE_LOG_LEVEL >= 2
        #define UROS_LOGW(tag, fmt, ...)        microros_log(UROS_LOG_WARN,  tag, fmt, ##__VA_ARGS__)
    #else
        #define UROS_LOGW(tag, fmt, ...)        do {} while(0)
    #endif

    // Level 3: INFO
    #if CONFIG_SAFE_LOG_LEVEL >= 3
        #define UROS_LOGI(tag, fmt, ...)        microros_log(UROS_LOG_INFO,  tag, fmt, ##__VA_ARGS__)
    #else
        #define UROS_LOGI(tag, fmt, ...)        do {} while(0)
    #endif

    // Level 4 & 5: DEBUG & VERBOSE
    #if CONFIG_SAFE_LOG_LEVEL >= 4
        #define UROS_LOGD(tag, fmt, ...)        microros_log(UROS_LOG_DEBUG, tag, fmt, ##__VA_ARGS__)
    #else
        #define UROS_LOGD(tag, fmt, ...)        do {} while(0)
    #endif

    // Asynchronous thread-safe logging wrappers (safe for hardware tasks like joint_task)
    #define ASYNC_SAFE_LOG(level, tag, fmt, ...) async_safe_log(level, tag, fmt, ##__VA_ARGS__)

    #if CONFIG_SAFE_LOG_LEVEL >= 1
        #define ASYNC_SAFE_LOGE(tag, fmt, ...)   async_safe_log(UROS_LOG_ERROR, tag, fmt, ##__VA_ARGS__)
    #else
        #define ASYNC_SAFE_LOGE(tag, fmt, ...)   do {} while(0)
    #endif

    #if CONFIG_SAFE_LOG_LEVEL >= 2
        #define ASYNC_SAFE_LOGW(tag, fmt, ...)   async_safe_log(UROS_LOG_WARN,  tag, fmt, ##__VA_ARGS__)
    #else
        #define ASYNC_SAFE_LOGW(tag, fmt, ...)   do {} while(0)
    #endif

    #if CONFIG_SAFE_LOG_LEVEL >= 3
        #define ASYNC_SAFE_LOGI(tag, fmt, ...)   async_safe_log(UROS_LOG_INFO,  tag, fmt, ##__VA_ARGS__)
    #else
        #define ASYNC_SAFE_LOGI(tag, fmt, ...)   do {} while(0)
    #endif

    #if CONFIG_SAFE_LOG_LEVEL >= 4
        #define ASYNC_SAFE_LOGD(tag, fmt, ...)   async_safe_log(UROS_LOG_DEBUG, tag, fmt, ##__VA_ARGS__)
    #else
        #define ASYNC_SAFE_LOGD(tag, fmt, ...)   do {} while(0)
    #endif

#else
    // Master switch disabled: remove all logging overhead completely
    #define init_microros_log_queue()       do {} while(0)
    #define UROS_INIT_LOGGING(node)         do {} while(0)
    #define UROS_LOGE(tag, fmt, ...)        do {} while(0)
    #define UROS_LOGW(tag, fmt, ...)        do {} while(0)
    #define UROS_LOGI(tag, fmt, ...)        do {} while(0)
    #define UROS_LOGD(tag, fmt, ...)        do {} while(0)

    #define ASYNC_SAFE_LOG(level, tag, fmt, ...) do {} while(0)
    #define ASYNC_SAFE_LOGE(tag, fmt, ...)  do {} while(0)
    #define ASYNC_SAFE_LOGW(tag, fmt, ...)  do {} while(0)
    #define ASYNC_SAFE_LOGI(tag, fmt, ...)  do {} while(0)
    #define ASYNC_SAFE_LOGD(tag, fmt, ...)  do {} while(0)
#endif

#endif // UROS_LOGGER_H