#include "uros_logger.h"

#ifdef CONFIG_ENABLE_MICROROS_LOGGING
#include <stdarg.h>

rcl_publisher_t log_publisher;
rcl_interfaces__msg__Log log_msg;
QueueHandle_t uros_log_queue = NULL;

static char msg_buf[UROS_LOG_MAX_MSG_LEN];

void init_microros_log_queue(void) {
    if (uros_log_queue == NULL) {
        uros_log_queue = xQueueCreate(CONFIG_UROS_LOG_QUEUE_SIZE, sizeof(uros_log_entry_t));
    }
}

void init_microros_logging(rcl_node_t * node) {
    init_microros_log_queue();
    rclc_publisher_init_default(
        &log_publisher,
        node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(rcl_interfaces, msg, Log),
        "rosout"
    );
}

void microros_log(uros_log_level_t level, const char* tag, const char* fmt, ...) {
    va_list args;
    va_start(args, fmt);
    vsnprintf(msg_buf, sizeof(msg_buf), fmt, args);
    va_end(args);

    log_msg.level = level;

    log_msg.name.data = (char*)tag;
    log_msg.name.size = strlen(tag);

    log_msg.msg.data = msg_buf;
    log_msg.msg.size = strlen(msg_buf);

    rcl_ret_t ret = rcl_publish(&log_publisher, &log_msg, NULL);
    (void)ret;
}

bool async_safe_log(uros_log_level_t level, const char* tag, const char* fmt, ...) {
    if (uros_log_queue == NULL) {
        return false;
    }

    uros_log_entry_t entry;
    entry.level = level;

    if (tag != NULL) {
        strncpy(entry.tag, tag, sizeof(entry.tag) - 1);
        entry.tag[sizeof(entry.tag) - 1] = '\0';
    } else {
        entry.tag[0] = '\0';
    }

    va_list args;
    va_start(args, fmt);
    vsnprintf(entry.msg, sizeof(entry.msg), fmt, args);
    va_end(args);
    entry.msg[sizeof(entry.msg) - 1] = '\0';

    BaseType_t ret = xQueueSend(uros_log_queue, &entry, 0);
    return (ret == pdTRUE);
}
#endif