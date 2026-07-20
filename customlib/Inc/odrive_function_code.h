/**
  ******************************************************************************
  * @file    odrive_function_code.h
  * @author  Your Name
  * @brief   ODrive CAN Protocol Function Library Header
  *          This file contains all function prototypes, structures and enums
  *          for ODrive CAN communication based on CANSimple protocol
  ******************************************************************************
  */

#ifndef __ODRIVE_FUNCTION_CODE_H
#define __ODRIVE_FUNCTION_CODE_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/* ODrive CAN Protocol Definitions -------------------------------------------*/

/* CAN Message ID Structure */
#define ODRIVE_NODE_ID_BITS      6    // 6 bits for node ID (0-63)
#define ODRIVE_CMD_ID_BITS       5    // 5 bits for command ID (0-31)
#define ODRIVE_NODE_ID_MASK      0x3F // 0b111111
#define ODRIVE_CMD_ID_MASK       0x1F // 0b11111
#define ODRIVE_BROADCAST_NODE_ID 0x3F // Broadcast address

/* Macro to create 11-bit CAN ID from node ID and command ID */
#define ODRIVE_CREATE_CAN_ID(node_id, cmd_id) \
    (((node_id & ODRIVE_NODE_ID_MASK) << ODRIVE_CMD_ID_BITS) | (cmd_id & ODRIVE_CMD_ID_MASK))

/* Extract node ID and command ID from CAN message ID */
#define ODRIVE_GET_NODE_ID(can_id)  ((can_id >> ODRIVE_CMD_ID_BITS) & ODRIVE_NODE_ID_MASK)
#define ODRIVE_GET_CMD_ID(can_id)   (can_id & ODRIVE_CMD_ID_MASK)

/* ODrive CAN Command IDs (from ODrive documentation) */
typedef enum {
    ODRIVE_CMD_GET_VERSION             = 0x000,  // ODrive → Host
    ODRIVE_CMD_HEARTBEAT               = 0x001,  // ODrive → Host  
    ODRIVE_CMD_ESTOP                   = 0x002,  // Host → ODrive
    ODRIVE_CMD_GET_ERROR               = 0x003,  // ODrive → Host
    ODRIVE_CMD_RX_SDO                  = 0x004,  // Host → ODrive
    ODRIVE_CMD_TX_SDO                  = 0x005,  // ODrive → Host
    ODRIVE_CMD_ADDRESS                 = 0x006,  // Bidirectional
    ODRIVE_CMD_SET_AXIS_STATE          = 0x007,  // Host → ODrive
    ODRIVE_CMD_GET_ENCODER_ESTIMATES   = 0x009,  // ODrive → Host
    ODRIVE_CMD_SET_CONTROLLER_MODE     = 0x00B,  // Host → ODrive
    ODRIVE_CMD_SET_INPUT_POS           = 0x00C,  // Host → ODrive
    ODRIVE_CMD_SET_INPUT_VEL           = 0x00D,  // Host → ODrive
    ODRIVE_CMD_SET_INPUT_TORQUE        = 0x00E,  // Host → ODrive
    ODRIVE_CMD_SET_LIMITS              = 0x00F,  // Host → ODrive
    ODRIVE_CMD_SET_TRAJ_VEL_LIMIT      = 0x011,  // Host → ODrive
    ODRIVE_CMD_SET_TRAJ_ACCEL_LIMITS   = 0x012,  // Host → ODrive
    ODRIVE_CMD_SET_TRAJ_INERTIA        = 0x013,  // Host → ODrive
    ODRIVE_CMD_GET_IQ                  = 0x014,  // ODrive → Host
    ODRIVE_CMD_GET_TEMPERATURE         = 0x015,  // ODrive → Host
    ODRIVE_CMD_REBOOT                  = 0x016,  // Host → ODrive
    ODRIVE_CMD_GET_BUS_VOLTAGE_CURRENT = 0x017,  // ODrive → Host
    ODRIVE_CMD_CLEAR_ERRORS            = 0x018,  // Host → ODrive
    ODRIVE_CMD_SET_ABSOLUTE_POSITION   = 0x019,  // Host → ODrive
    ODRIVE_CMD_SET_POS_GAIN            = 0x01A,  // Host → ODrive
    ODRIVE_CMD_SET_VEL_GAINS           = 0x01B,  // Host → ODrive
    ODRIVE_CMD_GET_TORQUES             = 0x01C,  // ODrive → Host
    ODRIVE_CMD_GET_POWERS              = 0x01D,  // ODrive → Host
    ODRIVE_CMD_ENTER_DFU_MODE          = 0x01F   // Host → ODrive
} ODrive_CAN_CommandID_t;

/* ODrive Axis States */
typedef enum {
    ODRIVE_AXIS_STATE_UNDEFINED             = 0,
    ODRIVE_AXIS_STATE_IDLE                  = 1,
    ODRIVE_AXIS_STATE_STARTUP_SEQUENCE      = 2,
    ODRIVE_AXIS_STATE_FULL_CALIBRATION      = 3,
    ODRIVE_AXIS_STATE_MOTOR_CALIBRATION     = 4,
    ODRIVE_AXIS_STATE_ENCODER_INDEX_SEARCH  = 6,
    ODRIVE_AXIS_STATE_ENCODER_OFFSET_CALIBRATION = 7,
    ODRIVE_AXIS_STATE_CLOSED_LOOP_CONTROL   = 8,
    ODRIVE_AXIS_STATE_LOCKIN_SPIN           = 9,
    ODRIVE_AXIS_STATE_ENCODER_DIR_FIND      = 10,
    ODRIVE_AXIS_STATE_HOMING                = 11,
    ODRIVE_AXIS_STATE_ENCODER_HALL_POLARITY_CALIBRATION = 12,
    ODRIVE_AXIS_STATE_ENCODER_HALL_PHASE_CALIBRATION = 13
} ODrive_AxisState_t;

/* ODrive Control Modes */
typedef enum {
    ODRIVE_CONTROL_MODE_VOLTAGE_CONTROL    = 0,
    ODRIVE_CONTROL_MODE_TORQUE_CONTROL     = 1,
    ODRIVE_CONTROL_MODE_VELOCITY_CONTROL   = 2,
    ODRIVE_CONTROL_MODE_POSITION_CONTROL   = 3
} ODrive_ControlMode_t;

/* ODrive Input Modes */
typedef enum {
    ODRIVE_INPUT_MODE_INACTIVE         = 0,
    ODRIVE_INPUT_MODE_PASSTHROUGH      = 1,
    ODRIVE_INPUT_MODE_VEL_RAMP         = 2,
    ODRIVE_INPUT_MODE_POS_FILTER       = 3,
    ODRIVE_INPUT_MODE_MIX_CHANNELS     = 4,
    ODRIVE_INPUT_MODE_TRAP_TRAJ        = 5,
    ODRIVE_INPUT_MODE_TORQUE_RAMP      = 6,
    ODRIVE_INPUT_MODE_MIRROR           = 7,
    ODRIVE_INPUT_MODE_TUNING           = 8
} ODrive_InputMode_t;

/* ODrive Reboot Actions */
typedef enum {
    ODRIVE_REBOOT_ACTION_REBOOT           = 0,
    ODRIVE_REBOOT_ACTION_SAVE_CONFIG      = 1,
    ODRIVE_REBOOT_ACTION_ERASE_CONFIG     = 2,
    ODRIVE_REBOOT_ACTION_ENTER_DFU_MODE   = 3
} ODrive_RebootAction_t;

/* ODrive Message Structures */
typedef struct {
    uint8_t protocol_version;
    uint8_t hw_version_major;
    uint8_t hw_version_minor;
    uint8_t hw_version_variant;
    uint8_t fw_version_major;
    uint8_t fw_version_minor;
    uint8_t fw_version_revision;
    uint8_t fw_version_unreleased;
} ODrive_Version_t;

typedef struct {
    uint32_t axis_error;
    uint8_t axis_state;
    uint8_t procedure_result;
    uint8_t trajectory_done_flag;
    uint8_t reserved;
} ODrive_Heartbeat_t;

typedef struct {
    uint32_t active_errors;
    uint32_t disarm_reason;
} ODrive_Error_t;

typedef struct {
    float pos_estimate;
    float vel_estimate;
} ODrive_EncoderEstimates_t;

typedef struct {
    float iq_setpoint;
    float iq_measured;
} ODrive_Iq_t;

typedef struct {
    float fet_temperature;
    float motor_temperature;
} ODrive_Temperature_t;

typedef struct {
    float bus_voltage;
    float bus_current;
} ODrive_BusVoltageCurrent_t;

typedef struct {
    float torque_target;
    float torque_estimate;
} ODrive_Torques_t;

typedef struct {
    float electrical_power;
    float mechanical_power;
} ODrive_Powers_t;

/* ODrive CAN Handle Structure */
typedef struct {
    CAN_HandleTypeDef *hcan;
    uint8_t node_id;
    CAN_TxHeaderTypeDef tx_header;
    CAN_RxHeaderTypeDef rx_header;
    uint32_t tx_mailbox;
    uint8_t tx_data[8];
    uint8_t rx_data[8];
    bool is_initialized;
} ODrive_CAN_Handle_t;

/* Function Prototypes -------------------------------------------------------*/

/* Initialization Functions */
HAL_StatusTypeDef ODrive_CAN_Init(ODrive_CAN_Handle_t *odrive_can, CAN_HandleTypeDef *hcan, uint8_t node_id);
HAL_StatusTypeDef ODrive_CAN_ConfigFilter(ODrive_CAN_Handle_t *odrive_can);
HAL_StatusTypeDef ODrive_CAN_Start(ODrive_CAN_Handle_t *odrive_can);

/* Low-level Communication Functions */
HAL_StatusTypeDef ODrive_CAN_CheckBusStatus(ODrive_CAN_Handle_t *odrive_can);
HAL_StatusTypeDef ODrive_CAN_SendMessage(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id, 
                                        ODrive_CAN_CommandID_t cmd_id, uint8_t *data, uint8_t length);
HAL_StatusTypeDef ODrive_CAN_SendRTR(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id, 
                                    ODrive_CAN_CommandID_t cmd_id);

/* Host → ODrive Command Functions */
HAL_StatusTypeDef ODrive_SendEstop(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id);
HAL_StatusTypeDef ODrive_SetAxisState(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id, 
                                     ODrive_AxisState_t axis_state);
HAL_StatusTypeDef ODrive_SetControllerMode(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                          ODrive_ControlMode_t control_mode, ODrive_InputMode_t input_mode);
HAL_StatusTypeDef ODrive_SetInputPos(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                    float input_pos, int16_t vel_ff, int16_t torque_ff);
HAL_StatusTypeDef ODrive_SetInputVel(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                    float input_vel, float input_torque_ff);
HAL_StatusTypeDef ODrive_SetInputTorque(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                       float input_torque);
HAL_StatusTypeDef ODrive_SetLimits(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                  float velocity_limit, float current_limit);
HAL_StatusTypeDef ODrive_SetTrajVelLimit(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                        float traj_vel_limit);
HAL_StatusTypeDef ODrive_SetTrajAccelLimits(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                           float traj_accel_limit, float traj_decel_limit);
HAL_StatusTypeDef ODrive_SetTrajInertia(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                       float traj_inertia);
HAL_StatusTypeDef ODrive_Reboot(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                               ODrive_RebootAction_t action);
HAL_StatusTypeDef ODrive_ClearErrors(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                    uint8_t identify);
HAL_StatusTypeDef ODrive_SetAbsolutePosition(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                            float position);
HAL_StatusTypeDef ODrive_SetPosGain(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                   float pos_gain);
HAL_StatusTypeDef ODrive_SetVelGains(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                    float vel_gain, float vel_integrator_gain);
HAL_StatusTypeDef ODrive_EnterDFUMode(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id);

/* Request Functions (RTR) */
HAL_StatusTypeDef ODrive_RequestVersion(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id);
HAL_StatusTypeDef ODrive_RequestHeartbeat(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id);
HAL_StatusTypeDef ODrive_RequestError(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id);
HAL_StatusTypeDef ODrive_RequestEncoderEstimates(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id);
HAL_StatusTypeDef ODrive_RequestIq(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id);
HAL_StatusTypeDef ODrive_RequestTemperature(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id);
HAL_StatusTypeDef ODrive_RequestBusVoltageCurrent(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id);
HAL_StatusTypeDef ODrive_RequestTorques(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id);
HAL_StatusTypeDef ODrive_RequestPowers(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id);

/* Response Parsing Functions */
HAL_StatusTypeDef ODrive_ParseVersion(uint8_t *data, ODrive_Version_t *version);
HAL_StatusTypeDef ODrive_ParseHeartbeat(uint8_t *data, ODrive_Heartbeat_t *heartbeat);
HAL_StatusTypeDef ODrive_ParseError(uint8_t *data, ODrive_Error_t *error);
HAL_StatusTypeDef ODrive_ParseEncoderEstimates(uint8_t *data, ODrive_EncoderEstimates_t *encoder);
HAL_StatusTypeDef ODrive_ParseIq(uint8_t *data, ODrive_Iq_t *iq);
HAL_StatusTypeDef ODrive_ParseTemperature(uint8_t *data, ODrive_Temperature_t *temperature);
HAL_StatusTypeDef ODrive_ParseBusVoltageCurrent(uint8_t *data, ODrive_BusVoltageCurrent_t *bus_data);
HAL_StatusTypeDef ODrive_ParseTorques(uint8_t *data, ODrive_Torques_t *torques);
HAL_StatusTypeDef ODrive_ParsePowers(uint8_t *data, ODrive_Powers_t *powers);

/* Utility Functions */
uint32_t ODrive_CreateCANID(uint8_t node_id, ODrive_CAN_CommandID_t cmd_id);
uint8_t ODrive_GetNodeIDFromCANID(uint32_t can_id);
ODrive_CAN_CommandID_t ODrive_GetCmdIDFromCANID(uint32_t can_id);
const char* ODrive_GetCommandName(ODrive_CAN_CommandID_t cmd_id);
const char* ODrive_GetAxisStateName(ODrive_AxisState_t state);

/* Discovery and Addressing Functions */
HAL_StatusTypeDef ODrive_DiscoverDevices(ODrive_CAN_Handle_t *odrive_can);
HAL_StatusTypeDef ODrive_SetNodeID(ODrive_CAN_Handle_t *odrive_can, uint8_t old_node_id, 
                                  uint8_t new_node_id, uint64_t serial_number);

#ifdef __cplusplus
}
#endif

#endif /* __ODRIVE_FUNCTION_CODE_H */
