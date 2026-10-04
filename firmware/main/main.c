#include <string.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "driver/uart.h"

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <rmw_microxrcedds_c/config.h>
#include <rmw_microros/rmw_microros.h>
#include "esp32_serial_transport.h"

#include <sensor_msgs/msg/joint_state.h>
#include <rassor_interfaces/msg/joint_commands.h>
#include <rosidl_runtime_c/string.h>

#include "AS5600.h"
#include "TCA9548A.h"
#include "PCF8575.h"
#include "uros_logger.h"
#include "joint.h"
#include "stepper_motor_encoder.h"

#define TAG "main"
#define COMMAND_TIMEOUT_MS 1000
#define SUBSCRIBER_TASK_FREQ_MS 100

// FreeRTOS task notification bits for joint_task
#define NOTIFY_VELOCITY  (1 << 0)
#define NOTIFY_POSITION  (1 << 1)
#define NOTIFY_RAMP_DONE (1 << 2)

static TaskHandle_t joint_task_handle = NULL;
volatile bool agent_connected = false;
static size_t uart_port = UART_NUM_0;

// LOGGING STUFF
#define SAFE_LOGE(fmt, ...) \
    if (agent_connected) { UROS_LOGE(TAG, fmt, ##__VA_ARGS__); } \
    else { ESP_LOGE(TAG, fmt, ##__VA_ARGS__); }

#define SAFE_LOGI(fmt, ...) \
    if (agent_connected) { UROS_LOGI(TAG, fmt, ##__VA_ARGS__); } \
    else { ESP_LOGI(TAG, fmt, ##__VA_ARGS__); }

#define EXECUTE_EVERY_N_MS(MS, X) do { \
    static volatile int64_t init_sys_time = -1; \
    if (init_sys_time == -1) { init_sys_time = uxr_millis(); } \
    if (uxr_millis() - init_sys_time > (MS)) { \
        X; \
        init_sys_time = uxr_millis(); \
    } \
} while (0)

// I2C PIN DEFINITIONS
#define SDA GPIO_NUM_21
#define SCL GPIO_NUM_22

static volatile int64_t last_command_time_ms = 0;
static volatile bool watchdog_tripped = false;

// HARDWARE DEFINITIONS
#define WHEEL_MIN_SPEED 10
#define WHEEL_MAX_SPEED 1300
#define WHEEL_ACCEL 2000
#define WHEEL_JERK_RATIO 1.0f
robot_joint_t robot_joints[] = {
    {
        .name                  = "FR_WHEEL",
        .tca_mux_channel       = 0,
        .pcf_en_pin            = 8,
        .pcf_dir_pin           = 0,
        .step_pwm_channel      = GPIO_NUM_13,
        .motion_profile_config = {
            .min_frequency_hz      = WHEEL_MIN_SPEED,
            .max_frequency_hz      = WHEEL_MAX_SPEED,
            .max_acceleration_hz_s = WHEEL_ACCEL,
            .jerk_ratio            = WHEEL_JERK_RATIO,
            .max_curve_symbols     = STEPPER_MOTOR_CURVE_MAX_SYMBOLS 
        }
    },
    {
        .name                  = "FL_WHEEL",
        .tca_mux_channel      = 1,
        .pcf_en_pin           = 8,
        .pcf_dir_pin          = 1,
        .step_pwm_channel     = GPIO_NUM_12,
        .motion_profile_config = {
            .min_frequency_hz      = WHEEL_MIN_SPEED,
            .max_frequency_hz      = WHEEL_MAX_SPEED,
            .max_acceleration_hz_s = WHEEL_ACCEL,
            .jerk_ratio            = WHEEL_JERK_RATIO,
            .max_curve_symbols     = STEPPER_MOTOR_CURVE_MAX_SYMBOLS 
        }
    },
    {
        .name                  = "RR_WHEEL",
        .tca_mux_channel      = 2,
        .pcf_en_pin           = 8,
        .pcf_dir_pin          = 2,
        .step_pwm_channel     = GPIO_NUM_14,
        .motion_profile_config = {
            .min_frequency_hz      = WHEEL_MIN_SPEED,
            .max_frequency_hz      = WHEEL_MAX_SPEED,
            .max_acceleration_hz_s = WHEEL_ACCEL,
            .jerk_ratio            = WHEEL_JERK_RATIO,
            .max_curve_symbols     = STEPPER_MOTOR_CURVE_MAX_SYMBOLS 
        }
    },
    {
        .name                 = "RL_WHEEL",
        .tca_mux_channel      = 3,
        .pcf_en_pin           = 8,
        .pcf_dir_pin          = 3,
        .step_pwm_channel     = GPIO_NUM_27,
        .motion_profile_config = {
            .min_frequency_hz      = WHEEL_MIN_SPEED,
            .max_frequency_hz      = WHEEL_MAX_SPEED,
            .max_acceleration_hz_s = WHEEL_ACCEL,
            .jerk_ratio            = WHEEL_JERK_RATIO,
            .max_curve_symbols     = STEPPER_MOTOR_CURVE_MAX_SYMBOLS 
        }
    },
    
};
#define NUM_JOINTS (sizeof(robot_joints) / sizeof(robot_joints[0]))

// ROS ENTITIES
static rclc_support_t support;
static rcl_node_t node;
static rcl_timer_t timer;
static rclc_executor_t executor;
static rcl_allocator_t allocator;

rcl_publisher_t joint_state_publisher;
sensor_msgs__msg__JointState joint_states_msg;

rcl_subscription_t command_subscriber;
rassor_interfaces__msg__JointCommands command_msg;
rassor_interfaces__msg__JointCommand joint_command_buffer[8];

// STATIC MEMORY ARRAYS
// Publisher Memory
rosidl_runtime_c__String joint_name_array[NUM_JOINTS];
double joint_position_array[NUM_JOINTS];
double joint_velocity_array[NUM_JOINTS];
double joint_effort_array[NUM_JOINTS];

static QueueHandle_t command_queue = NULL;

// RECONNECT STATE MACHINE
typedef enum {
    WAITING_AGENT,
    AGENT_AVAILABLE,
    AGENT_CONNECTED,
    AGENT_DISCONNECTED
} agent_state_t;

static agent_state_t state = WAITING_AGENT;

// SAFETY
static void safety_stop(void) {
    if (command_queue != NULL) {
        for (uint8_t i = 0; i < NUM_JOINTS; i++) {
            rassor_interfaces__msg__JointCommand stop_cmd = {
                .joint_id = i,
                .step_frequency = 0,
                .steps = 0,
                .enable = false
            };
            xQueueSend(command_queue, &stop_cmd, 0);
        }
    }
    watchdog_tripped = true;
    if (joint_task_handle != NULL) {
        xTaskNotify(joint_task_handle, NOTIFY_VELOCITY, eSetBits);
    }
    UROS_LOGW(TAG, "Safety stop engaged");
}

static void check_command_watchdog(void) {
    int64_t now_ms = esp_timer_get_time() / 1000;
    if (!watchdog_tripped && (now_ms - last_command_time_ms) > COMMAND_TIMEOUT_MS) {
        SAFE_LOGE("Command watchdog timeout (%lld ms) - stopping", now_ms - last_command_time_ms);
        safety_stop();
    }
}

// CALLBACKS

// Publisher Callback
void joint_state_timer_callback(rcl_timer_t * timer, int64_t last_call_time, uintptr_t arg) {
    if (timer != NULL) {
        // Notify joint_task to read positions before publishing
        if (joint_task_handle != NULL) {
            xTaskNotify(joint_task_handle, NOTIFY_POSITION, eSetBits);
        }

        for (int i = 0; i < NUM_JOINTS; i++) {
            joint_states_msg.position.data[i] = (double)robot_joints[i].current_position_rad;
        }
        int64_t time_ns = rmw_uros_epoch_nanos();
        joint_states_msg.header.stamp.sec = (int32_t)(time_ns / 1000000000);
        joint_states_msg.header.stamp.nanosec = (uint32_t)(time_ns % 1000000000);

        rcl_publish(&joint_state_publisher, &joint_states_msg, NULL);
    }
}

// Subscriber Callback
void command_callback(const void * msgin) {
    const rassor_interfaces__msg__JointCommands * msg = (const rassor_interfaces__msg__JointCommands *)msgin;

    last_command_time_ms = esp_timer_get_time() / 1000;
    watchdog_tripped = false;

    if (msg != NULL && command_queue != NULL) {
        for (size_t i = 0; i < msg->commands.size; i++) {
            xQueueSend(command_queue, &msg->commands.data[i], 0);
        }
    }

    if (joint_task_handle != NULL) {
        xTaskNotify(joint_task_handle, NOTIFY_VELOCITY, eSetBits);
    }
}

static bool create_entities(void) {
    allocator = rcl_get_default_allocator();

    if (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK) {
        ESP_LOGE(TAG, "rclc_support_init failed");
        return false;
    }

    if (rclc_node_init_default(&node, "rassor_mcu_node", "", &support) != RCL_RET_OK) {
        ESP_LOGE(TAG, "node_init failed"); 
        return false;
    }

    UROS_INIT_LOGGING(&node);
    rmw_uros_sync_session(1000);

    if (rclc_publisher_init_best_effort(&joint_state_publisher, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState), "joint_states") != RCL_RET_OK) {
        ESP_LOGE(TAG, "publisher_init failed"); return false;
    }

    if (rclc_subscription_init_best_effort(&command_subscriber, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(rassor_interfaces, msg, JointCommands), "joint_commands") != RCL_RET_OK) {
        ESP_LOGE(TAG, "subscription_init failed"); return false;
    }

    const unsigned int timer_timeout = SUBSCRIBER_TASK_FREQ_MS;
    if (rclc_timer_init_default2(&timer, &support, RCL_MS_TO_NS(timer_timeout),
            joint_state_timer_callback, true) != RCL_RET_OK) return false;

    if (rclc_executor_init(&executor, &support.context, 2, &allocator) != RCL_RET_OK) return false;
    if (rclc_executor_add_timer(&executor, &timer) != RCL_RET_OK) return false;
    if (rclc_executor_add_subscription(&executor, &command_subscriber, &command_msg,
            &command_callback, ON_NEW_DATA) != RCL_RET_OK) return false;

    last_command_time_ms = esp_timer_get_time() / 1000;
    watchdog_tripped = false;
    agent_connected = true;
    return true;
}

static void destroy_entities(void) {
    rcl_publisher_fini(&joint_state_publisher, &node);
    rcl_subscription_fini(&command_subscriber, &node);
    
    #if CONFIG_SAFE_LOG_LEVEL > 0
        extern rcl_publisher_t log_publisher; 
        rcl_publisher_fini(&log_publisher, &node); 
        if (uros_log_queue != NULL) {
            xQueueReset(uros_log_queue);
        }
    #endif

    rcl_timer_fini(&timer);
    rclc_executor_fini(&executor);
    rcl_node_fini(&node);
    rclc_support_fini(&support);
    agent_connected = false;
}

static void bind_message_memory(void) {
    command_msg.commands.data = joint_command_buffer;
    command_msg.commands.capacity = 8;
    command_msg.commands.size = 0;

    joint_states_msg.header.frame_id.data = (char *)"";
    joint_states_msg.header.frame_id.size = 0;
    joint_states_msg.header.frame_id.capacity = 1;

    joint_states_msg.name.data = joint_name_array;
    joint_states_msg.name.capacity = NUM_JOINTS;
    joint_states_msg.name.size = NUM_JOINTS;

    joint_states_msg.position.data = joint_position_array;
    joint_states_msg.position.capacity = NUM_JOINTS;
    joint_states_msg.position.size = NUM_JOINTS;

    joint_states_msg.velocity.data = joint_velocity_array;
    joint_states_msg.velocity.capacity = NUM_JOINTS;
    joint_states_msg.velocity.size = NUM_JOINTS;

    joint_states_msg.effort.data = joint_effort_array;
    joint_states_msg.effort.capacity = NUM_JOINTS;
    joint_states_msg.effort.size = NUM_JOINTS;

    for (int i = 0; i < NUM_JOINTS; i++) {
        joint_states_msg.name.data[i].data = (char *)robot_joints[i].name;
        joint_states_msg.name.data[i].size = strlen(robot_joints[i].name);
        joint_states_msg.name.data[i].capacity = strlen(robot_joints[i].name) + 1;

        joint_states_msg.position.data[i] = 0.0;
        joint_states_msg.velocity.data[i] = 0.0;
        joint_states_msg.effort.data[i] = 0.0;
    }
}

// FREERTOS TASKS
void micro_ros_task(void * arg) {
    bind_message_memory();
    
    while (1) {
        switch (state) {
            case WAITING_AGENT:
                EXECUTE_EVERY_N_MS(500, {
                    state = (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) ? AGENT_AVAILABLE : WAITING_AGENT;
                });
                break;

            case AGENT_AVAILABLE:
                if (create_entities()) {
                    state = AGENT_CONNECTED;
                    SAFE_LOGI("Agent connected");
                } else {
                    destroy_entities();
                    vTaskDelay(pdMS_TO_TICKS(500)); // avoid spamming retries
                    state = WAITING_AGENT;
                }
                break;

            case AGENT_CONNECTED: {
                #if CONFIG_SAFE_LOG_LEVEL > 0
                    uros_log_entry_t log_entry;
                    while (uros_log_queue != NULL && xQueueReceive(uros_log_queue, &log_entry, 0) == pdTRUE) {
                        microros_log(log_entry.level, log_entry.tag, "%s", log_entry.msg);
                    }
                #endif
                EXECUTE_EVERY_N_MS(200, {
                    state = (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) ? AGENT_CONNECTED : AGENT_DISCONNECTED;
                });

                if (state == AGENT_CONNECTED) {
                    rcl_ret_t ret = rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
                    if (ret != RCL_RET_OK && ret != RCL_RET_TIMEOUT) {
                        state = AGENT_DISCONNECTED;
                    } else {
                        //check_command_watchdog();
                    }
                }
                break;
            }
            case AGENT_DISCONNECTED:
                safety_stop();
                destroy_entities();
                state = WAITING_AGENT;
                SAFE_LOGE("Agent disconnected");
                break;

            default:
                state = WAITING_AGENT;
                break;
        }
        usleep(10000);
    }

    vTaskDelete(NULL);
}

void joint_task(void * arg) {
    while(!agent_connected) {
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    i2c_master_bus_handle_t bus_handle;
    i2c_master_bus_config_t i2c_mst_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_NUM_0,
        .scl_io_num = SCL,
        .sda_io_num = SDA,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_new_master_bus(&i2c_mst_config, &bus_handle);
    AS5600_init(bus_handle);
    TCA9548A_init(bus_handle);
    PCF8575_init(bus_handle);

    for (int i = 0; i < NUM_JOINTS; i++) {
        joint_init(&robot_joints[i]);
    }
    joint_set_task_handle(xTaskGetCurrentTaskHandle());

    uint32_t notification_value = 0;

    while(1) {
        // Block until notified; collect all pending bits
        if (xTaskNotifyWait(0, UINT32_MAX, &notification_value, portMAX_DELAY) == pdTRUE) {

            if (notification_value & NOTIFY_POSITION) {
                for (int i = 0; i < NUM_JOINTS; i++) {
                    //joint_read_position(&robot_joints[i]);
                }
            }

            if (notification_value & NOTIFY_VELOCITY) {
                if (command_queue != NULL) {
                    rassor_interfaces__msg__JointCommand cmd;
                    
                    // Process ALL pending commands in the queue
                    while (xQueueReceive(command_queue, &cmd, 0) == pdTRUE) {
                        if (cmd.joint_id < NUM_JOINTS) {
                            robot_joint_t* joint = &robot_joints[cmd.joint_id];
                            
                            joint->target_frequency = cmd.step_frequency;
                            joint->target_steps = cmd.steps;
                            joint->target_enable = cmd.enable;
                            ASYNC_SAFE_LOGI(TAG, "Received command: joint ID %d, Target Steps: %lu, Target Frequency: %.1f Hz , Enabled: %d", cmd.joint_id, (unsigned long)joint->target_steps, (double)joint->target_frequency, cmd.enable);

                            bool plan_success = false;
                            if (cmd.enable && cmd.step_frequency != 0) {
                                plan_success = joint_plan_movement(joint, joint->target_steps, joint->target_frequency);
                            } else {
                                plan_success = joint_plan_movement(joint, 0, 0); 
                            }
                            if (plan_success) {
                                joint_execute_movement(joint);
                            } else {
                                ASYNC_SAFE_LOGE(TAG, "Failed to plan movement for Joint %d. Dropping command.", cmd.joint_id);
                            }
                        }
                    }
                }
            }

            if (notification_value & NOTIFY_RAMP_DONE) {
                for (int i = 0; i < NUM_JOINTS; i++) {
                    if (robot_joints[i].ramp_done) {
                        joint_execute_movement(&robot_joints[i]);
                    }
                }
            }
        }
    }
}

void app_main(void) {
    #if defined(RMW_UXRCE_TRANSPORT_CUSTOM)
        rmw_uros_set_custom_transport(
            true,
            (void *) &uart_port,
            esp32_serial_open,
            esp32_serial_close,
            esp32_serial_write,
            esp32_serial_read
        );
    #else
        #error micro-ROS transports misconfigured. Please enable UART transport in menuconfig.
    #endif

    #if CONFIG_SAFE_LOG_LEVEL > 0
        init_microros_log_queue();
    #endif

    command_queue = xQueueCreate(16, sizeof(rassor_interfaces__msg__JointCommand));
    if (command_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create command_queue");
    }

    xTaskCreate(joint_task, "joint_task", 4096, NULL, 6, &joint_task_handle);
    xTaskCreate(micro_ros_task, "uros_task", 20000, NULL, 5, NULL);
}