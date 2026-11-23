#include <string.h>
#include <stdlib.h>
#include <stdint.h>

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
#include <sensor_msgs/msg/imu.h>
#include <rassor_interfaces/msg/joint_commands.h>
#include <rosidl_runtime_c/string.h>
#include <std_srvs/srv/trigger.h>

#include "AS5600.h"
#include "TCA9548A.h"
#include "PCF8575.h"
#include "ADXL345.h"
#include "uros_logger.h"
#include "joint.h"
#include "stepper_motor_encoder.h"

#define TAG                     "main"
#define MAX_JOINTS              8
#define COMMAND_TIMEOUT_MS      1000000
#define SUBSCRIBER_TASK_FREQ_MS 100
#define IMU_PUBLISH_FREQ_MS     10     /* 100 Hz IMU publish rate */

/* Compile-time sensor toggles (set to 1 when hardware is connected) */
#define ENABLE_ENCODER_READS    0
#define ENABLE_IMU_PUBLISH      0

/* Scale factor: ADXL345 full-resolution ±2g → m/s² (3.9 mg/LSB × 9.80665) */
#define ADXL345_MPS2_PER_LSB    0.0383f

// FreeRTOS task notification bits for joint_task (NOTIFY_RAMP_DONE is in joint.h)
#define NOTIFY_VELOCITY         (1 << 0)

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

// PER-JOINT WATCHDOG & MAILBOX STATE
static volatile int64_t last_command_time_ms[MAX_JOINTS] = {0};
static volatile bool joint_velocity_mode[MAX_JOINTS] = {false};
static QueueHandle_t joint_mailbox[MAX_JOINTS] = {NULL};

// HARDWARE DEFINITIONS
#define WHEEL_MIN_SPEED  10
#define WHEEL_MAX_SPEED  30000
#define WHEEL_ACCEL      40000
#define WHEEL_JERK_RATIO 1.0f

robot_joint_t robot_joints[] = {
    { // MOTOR 0 DRIVER 1
        .name                  = "FR_WHEEL",
        .tca_mux_channel       = 0,
        .pcf_en_pin            = 5,
        .pcf_dir_pin           = 10,
        .step_pwm_channel      = GPIO_NUM_12,
        .motion_profile_config = {
            .min_frequency_hz      = WHEEL_MIN_SPEED,
            .max_frequency_hz      = WHEEL_MAX_SPEED,
            .max_acceleration_hz_s = WHEEL_ACCEL,
            .jerk_ratio            = WHEEL_JERK_RATIO,
            .max_curve_symbols     = STEPPER_MOTOR_CURVE_MAX_SYMBOLS
        }
    },
    { // MOTOR 1 DRIVER 0
        .name                  = "FL_WHEEL",
        .tca_mux_channel       = 0,
        .pcf_en_pin            = 4,
        .pcf_dir_pin           = 8,
        .step_pwm_channel      = GPIO_NUM_13,
        .motion_profile_config = {
            .min_frequency_hz      = WHEEL_MIN_SPEED,
            .max_frequency_hz      = WHEEL_MAX_SPEED,
            .max_acceleration_hz_s = WHEEL_ACCEL,
            .jerk_ratio            = WHEEL_JERK_RATIO,
            .max_curve_symbols     = STEPPER_MOTOR_CURVE_MAX_SYMBOLS
        }
    },
    { // MOTOR 2 DRIVER 3
        .name                  = "RR_WHEEL",
        .tca_mux_channel       = 0,
        .pcf_en_pin            = 7,
        .pcf_dir_pin           = 11,
        .step_pwm_channel      = GPIO_NUM_27,
        .motion_profile_config = {
            .min_frequency_hz      = WHEEL_MIN_SPEED,
            .max_frequency_hz      = WHEEL_MAX_SPEED,
            .max_acceleration_hz_s = WHEEL_ACCEL,
            .jerk_ratio            = WHEEL_JERK_RATIO,
            .max_curve_symbols     = STEPPER_MOTOR_CURVE_MAX_SYMBOLS
        }
    },
    { // MOTOR 3 DRIVER 2
        .name                  = "RL_WHEEL",
        .tca_mux_channel       = 0,
        .pcf_en_pin            = 6,
        .pcf_dir_pin           = 9,
        .step_pwm_channel      = GPIO_NUM_14,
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

rcl_publisher_t imu_publisher;
sensor_msgs__msg__Imu imu_msg;
static rcl_timer_t imu_timer;

rcl_subscription_t command_subscriber;
rassor_interfaces__msg__JointCommands command_msg;
rassor_interfaces__msg__JointCommand joint_command_buffer[MAX_JOINTS];

// Reset odometry service
rcl_service_t reset_odometry_service;
std_srvs__srv__Trigger_Request  reset_odometry_req;
std_srvs__srv__Trigger_Response reset_odometry_res;

// STATIC MEMORY ARRAYS
rosidl_runtime_c__String joint_name_array[NUM_JOINTS];
double joint_position_array[NUM_JOINTS];
double joint_velocity_array[NUM_JOINTS];
double joint_effort_array[NUM_JOINTS];

// RECONNECT STATE MACHINE
typedef enum {
    WAITING_AGENT,
    AGENT_AVAILABLE,
    AGENT_CONNECTED,
    AGENT_DISCONNECTED
} agent_state_t;

static agent_state_t state = WAITING_AGENT;

// -----------------------------------------------------------------------------
// SAFETY & WATCHDOG
// -----------------------------------------------------------------------------
static void safety_stop(void) {
    for (uint8_t i = 0; i < NUM_JOINTS; i++) {
        if (joint_mailbox[i] != NULL) {
            rassor_interfaces__msg__JointCommand stop_cmd = {
                .joint_id = i,
                .step_frequency = 0,
                .steps = 0,
                .enable = false
            };
            xQueueOverwrite(joint_mailbox[i], &stop_cmd);
        }
    }
    if (joint_task_handle != NULL) {
        xTaskNotify(joint_task_handle, NOTIFY_VELOCITY, eSetBits);
    }
    UROS_LOGW(TAG, "Safety stop engaged for all joints");
}

static void check_command_watchdog(void) {
    int64_t now_ms = esp_timer_get_time() / 1000;
    bool stop_needed = false;

    for (uint8_t i = 0; i < NUM_JOINTS; i++) {
        if (joint_velocity_mode[i] && (now_ms - last_command_time_ms[i]) > COMMAND_TIMEOUT_MS) {
            SAFE_LOGE("Command watchdog timeout for Joint %d - stopping", i);
            
            rassor_interfaces__msg__JointCommand stop_cmd = {
                .joint_id = i,
                .step_frequency = 0,
                .steps = 0,
                .enable = false
            };
            
            if (joint_mailbox[i] != NULL) {
                xQueueOverwrite(joint_mailbox[i], &stop_cmd);
            }
            
            joint_velocity_mode[i] = false; 
            stop_needed = true;
        }
    }

    if (stop_needed && joint_task_handle != NULL) {
        xTaskNotify(joint_task_handle, NOTIFY_VELOCITY, eSetBits);
    }
}

// -----------------------------------------------------------------------------
// CALLBACKS
// -----------------------------------------------------------------------------
void joint_state_timer_callback(rcl_timer_t * timer, int64_t last_call_time, uintptr_t arg) {
    (void)last_call_time;
    (void)arg;
    if (timer == NULL) return;

#if ENABLE_ENCODER_READS
    for (int i = 0; i < NUM_JOINTS; i++) {
        joint_read_position(&robot_joints[i]);
    }
#endif

    // Publish the latest total angle (accumulated radians) for each wheel
    for (int i = 0; i < NUM_JOINTS; i++) {
        joint_states_msg.position.data[i] = robot_joints[i].total_rad;
    }
    int64_t time_ns = rmw_uros_epoch_nanos();
    joint_states_msg.header.stamp.sec = (int32_t)(time_ns / 1000000000LL);
    joint_states_msg.header.stamp.nanosec = (uint32_t)(time_ns % 1000000000LL);

    rcl_ret_t ret = rcl_publish(&joint_state_publisher, &joint_states_msg, NULL);
    (void)ret;
}

void command_callback(const void * msgin) {
    const rassor_interfaces__msg__JointCommands * msg = (const rassor_interfaces__msg__JointCommands *)msgin;
    int64_t now_ms = esp_timer_get_time() / 1000;

    if (msg != NULL) {
        for (size_t i = 0; i < msg->commands.size; i++) {
            uint8_t j_id = msg->commands.data[i].joint_id;
            
            if (j_id < NUM_JOINTS && joint_mailbox[j_id] != NULL) {
                last_command_time_ms[j_id] = now_ms;
                joint_velocity_mode[j_id] = (msg->commands.data[i].steps == 0 && msg->commands.data[i].step_frequency != 0);
                
                // Write directly to mailbox (overwriting any unread command)
                xQueueOverwrite(joint_mailbox[j_id], &msg->commands.data[i]);
            }
        }
    }

    if (joint_task_handle != NULL) {
        xTaskNotify(joint_task_handle, NOTIFY_VELOCITY, eSetBits);
    }
}

void reset_odometry_callback(const void * req, void * res) {
    (void)req;
    std_srvs__srv__Trigger_Response * response = (std_srvs__srv__Trigger_Response *)res;

    for (uint8_t i = 0; i < NUM_JOINTS; i++) {
        joint_reset_position(&robot_joints[i]);
    }

    response->success = true;
    /* Static string — no heap allocation needed. */
    response->message.data     = (char *)"Wheel odometry reset for all joints";
    response->message.size     = sizeof("Wheel odometry reset for all joints") - 1;
    response->message.capacity = sizeof("Wheel odometry reset for all joints");

    SAFE_LOGI("reset_odometry: all joints zeroed");
}

void imu_timer_callback(rcl_timer_t *timer, int64_t last_call_time, uintptr_t arg) {
    (void)last_call_time;
    (void)arg;
    if (timer == NULL) return;

#if ENABLE_IMU_PUBLISH
    accel_t raw;
    if (ADXL345_read(&raw) != ESP_OK) return;

    int64_t time_ns = rmw_uros_epoch_nanos();
    imu_msg.header.stamp.sec     = (int32_t)(time_ns / 1000000000LL);
    imu_msg.header.stamp.nanosec = (uint32_t)(time_ns % 1000000000LL);

    /* Linear acceleration in m/s² — no orientation data from ADXL345 */
    imu_msg.linear_acceleration.x = (double)raw.x * ADXL345_MPS2_PER_LSB;
    imu_msg.linear_acceleration.y = (double)raw.y * ADXL345_MPS2_PER_LSB;
    imu_msg.linear_acceleration.z = (double)raw.z * ADXL345_MPS2_PER_LSB;

    rcl_ret_t ret = rcl_publish(&imu_publisher, &imu_msg, NULL);
    (void)ret;
#endif
}

// -----------------------------------------------------------------------------
// UROS ENTITY LIFECYCLE
// -----------------------------------------------------------------------------
static bool create_entities(void) {
    allocator = rcl_get_default_allocator();

    if (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK) return false;
    if (rclc_node_init_default(&node, "rassor_mcu_node", "", &support) != RCL_RET_OK) return false;

    UROS_INIT_LOGGING(&node);
    rmw_uros_sync_session(1000);

    if (rclc_publisher_init_best_effort(&joint_state_publisher, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState), "joint_states") != RCL_RET_OK) return false;

    if (rclc_publisher_init_best_effort(&imu_publisher, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "imu/data_raw") != RCL_RET_OK) return false;

    if (rclc_subscription_init_best_effort(&command_subscriber, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(rassor_interfaces, msg, JointCommands), "joint_commands") != RCL_RET_OK) return false;

    if (rclc_service_init_default(&reset_odometry_service, &node,
            ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs, srv, Trigger), "reset_wheel_odometry") != RCL_RET_OK) return false;

    if (rclc_timer_init_default2(&timer, &support, RCL_MS_TO_NS(SUBSCRIBER_TASK_FREQ_MS),
            joint_state_timer_callback, true) != RCL_RET_OK) return false;

    if (rclc_timer_init_default2(&imu_timer, &support, RCL_MS_TO_NS(IMU_PUBLISH_FREQ_MS),
            imu_timer_callback, true) != RCL_RET_OK) return false;

    if (rclc_executor_init(&executor, &support.context, 4, &allocator) != RCL_RET_OK) return false;
    if (rclc_executor_add_timer(&executor, &timer) != RCL_RET_OK) return false;
    if (rclc_executor_add_timer(&executor, &imu_timer) != RCL_RET_OK) return false;
    if (rclc_executor_add_subscription(&executor, &command_subscriber, &command_msg,
            &command_callback, ON_NEW_DATA) != RCL_RET_OK) return false;
    if (rclc_executor_add_service(&executor, &reset_odometry_service,
            &reset_odometry_req, &reset_odometry_res,
            &reset_odometry_callback) != RCL_RET_OK) return false;

    agent_connected = true;
    return true;
}

static void destroy_entities(void) {
    rcl_ret_t ret;
    ret = rcl_publisher_fini(&joint_state_publisher, &node);    (void)ret;
    ret = rcl_publisher_fini(&imu_publisher, &node);            (void)ret;
    ret = rcl_subscription_fini(&command_subscriber, &node);    (void)ret;
    ret = rcl_service_fini(&reset_odometry_service, &node);     (void)ret;

    #if CONFIG_SAFE_LOG_LEVEL > 0
        extern rcl_publisher_t log_publisher;
        ret = rcl_publisher_fini(&log_publisher, &node);        (void)ret;
        if (uros_log_queue != NULL) {
            xQueueReset(uros_log_queue);
        }
    #endif

    ret = rcl_timer_fini(&timer);                               (void)ret;
    ret = rcl_timer_fini(&imu_timer);                           (void)ret;
    rclc_executor_fini(&executor);
    ret = rcl_node_fini(&node);                                 (void)ret;
    rclc_support_fini(&support);
    agent_connected = false;
}

static void bind_message_memory(void) {
    command_msg.commands.data = joint_command_buffer;
    command_msg.commands.capacity = MAX_JOINTS;
    command_msg.commands.size = 0;

    /* IMU message — static frame_id, covariances left at zero (unknown) */
    static char imu_frame_id[] = "imu_link";
    imu_msg.header.frame_id.data     = imu_frame_id;
    imu_msg.header.frame_id.size     = sizeof(imu_frame_id) - 1;
    imu_msg.header.frame_id.capacity = sizeof(imu_frame_id);

    /* -1 in [0] signals "covariance unknown" per REP-145 */
    imu_msg.orientation_covariance[0]         = -1.0;
    imu_msg.angular_velocity_covariance[0]    = -1.0;
    imu_msg.linear_acceleration_covariance[0] = -1.0;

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

// -----------------------------------------------------------------------------
// HELPER: COMMAND DEDUPLICATION
// -----------------------------------------------------------------------------
static bool command_is_redundant(robot_joint_t* joint, rassor_interfaces__msg__JointCommand* cmd) {
    if (joint->phase == PHASE_IDLE || cmd->step_frequency == 0) return false;
    
    if (cmd->enable == joint->target_enable) {
        int32_t diff = abs(joint->target_frequency - cmd->step_frequency);
        // Hysteresis threshold: Ignore changes under 15 Hz to prevent analog joystick jitter
        if (diff < 15) { 
            return true; 
        }
    }
    return false;
}

// -----------------------------------------------------------------------------
// FREERTOS TASKS
// -----------------------------------------------------------------------------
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
                    vTaskDelay(pdMS_TO_TICKS(500)); 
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
                        check_command_watchdog();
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
        vTaskDelay(pdMS_TO_TICKS(10));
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
        .flags.enable_internal_pullup = false,
    };

    esp_err_t err = i2c_new_master_bus(&i2c_mst_config, &bus_handle);
    if (err != ESP_OK) {
        ASYNC_SAFE_LOGE(TAG, "I2C Bus Init Failed: %s. Is the bus stuck or already in use?", esp_err_to_name(err));
        vTaskDelete(NULL); 
    }

    AS5600_init(bus_handle);
    TCA9548A_init(bus_handle);
    PCF8575_init(bus_handle);
    ADXL345_init(bus_handle);

    for (int i = 0; i < NUM_JOINTS; i++) {
        joint_init(&robot_joints[i]);
    }
    joint_set_task_handle(xTaskGetCurrentTaskHandle());

    uint32_t notification_value = 0;

    while(1) {
        // Block until notified; collect all pending bits
        if (xTaskNotifyWait(0, UINT32_MAX, &notification_value, portMAX_DELAY) == pdTRUE) {

            if (notification_value & NOTIFY_VELOCITY) {

                rassor_interfaces__msg__JointCommand cmds[NUM_JOINTS];
                bool needs_update[NUM_JOINTS];
                uint32_t planned_steps[NUM_JOINTS];
                int32_t  planned_freq[NUM_JOINTS];

                // PASS 0: Setup & Deduplication
                for (int i = 0; i < NUM_JOINTS; i++) {
                    needs_update[i] = false;

                    if (joint_mailbox[i] == NULL) continue;
                    if (xQueueReceive(joint_mailbox[i], &cmds[i], 0) != pdTRUE) continue;

                    robot_joint_t *joint = &robot_joints[i];
                    rassor_interfaces__msg__JointCommand *cmd = &cmds[i];

                    uint32_t steps_to_plan = cmd->steps;
                    bool is_velocity_cmd = false;

                    if (cmd->steps == 0 && cmd->step_frequency != 0) {
                        steps_to_plan = INT32_MAX;
                        is_velocity_cmd = true;
                    } else if (cmd->step_frequency == 0) {
                        steps_to_plan = 0;
                        is_velocity_cmd = true;
                    }

                    if (is_velocity_cmd && command_is_redundant(joint, cmd)) continue;

                    joint->target_frequency = cmd->step_frequency;
                    joint->target_steps = steps_to_plan;
                    joint->target_enable = cmd->enable;

                    planned_steps[i] = steps_to_plan;
                    planned_freq[i]  = cmd->enable ? cmd->step_frequency : 0;
                    needs_update[i]  = true;
                }

                // PASS 1: Math pre-calculation
                for (int i = 0; i < NUM_JOINTS; i++) {
                    if (!needs_update[i]) continue;
                    robot_joint_t *joint = &robot_joints[i];

                    bool ok = cmds[i].enable
                        ? joint_plan_movement(joint, planned_steps[i], planned_freq[i])
                        : joint_plan_movement(joint, 0, 0);

                    if (!ok) {
                        ASYNC_SAFE_LOGE(TAG, "Failed to plan movement for Joint %d.", i);
                        needs_update[i] = false;
                    }   
                }

                // PASS 2: Pre-calculate double buffers
                for (int i = 0; i < NUM_JOINTS; i++) {
                    if (needs_update[i]) joint_precalculate_curve(&robot_joints[i]);
                }

                // PASS 3: Abort
                for (int i = 0; i < NUM_JOINTS; i++) {
                    if (needs_update[i]) joint_abort_nonblocking(&robot_joints[i]);
                }

                // PASS 4: Wait
                for (int i = 0; i < NUM_JOINTS; i++) {
                    if (needs_update[i]) joint_wait_idle(&robot_joints[i]);
                }

                // PASS 5: Execute
                for (int i = 0; i < NUM_JOINTS; i++) {
                    if (needs_update[i]) joint_execute_movement(&robot_joints[i]);
                }
            }

            // RAMP DONE ISR NOTIFICATION
            if (notification_value & NOTIFY_RAMP_DONE) {
                for (int i = 0; i < NUM_JOINTS; i++) {
                    if (robot_joints[i].ramp_done) {
                        ASYNC_SAFE_LOGD(TAG, "[%s] NOTIFY_RAMP_DONE caught in task. Executing next phase...", robot_joints[i].name);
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

    // Create per-joint size-1 mailboxes (latest-command-wins)
    for (int i = 0; i < NUM_JOINTS; i++) {
        joint_mailbox[i] = xQueueCreate(1, sizeof(rassor_interfaces__msg__JointCommand));
        if (joint_mailbox[i] == NULL) {
            ESP_LOGE(TAG, "Failed to create joint_mailbox for joint %d", i);
        }
    }

    xTaskCreate(joint_task, "joint_task", 4096, NULL, 6, &joint_task_handle);
    xTaskCreate(micro_ros_task, "uros_task", 20000, NULL, 5, NULL);
}
