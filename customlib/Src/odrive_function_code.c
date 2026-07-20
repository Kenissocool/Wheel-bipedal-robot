/**
  ******************************************************************************
  * @file    odrive_function_code.c
  * @author  Your Name
  * @brief   ODrive CAN Protocol Function Library Implementation
  *          This file contains the implementation of all ODrive CAN communication
  *          functions based on the CANSimple protocol
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "odrive_function_code.h"
#include <string.h>

/* Private defines -----------------------------------------------------------*/
#define ODRIVE_CAN_TIMEOUT_MS    100
#define ODRIVE_MAX_DATA_LENGTH   8

/* Private variables ---------------------------------------------------------*/
static const char* odrive_command_names[] = {
    "GET_VERSION",              // 0x00
    "HEARTBEAT",               // 0x01
    "ESTOP",                   // 0x02
    "GET_ERROR",               // 0x03
    "RX_SDO",                  // 0x04
    "TX_SDO",                  // 0x05
    "ADDRESS",                 // 0x06
    "SET_AXIS_STATE",          // 0x07
    "UNKNOWN_0x08",            // 0x08
    "GET_ENCODER_ESTIMATES",   // 0x09
    "UNKNOWN_0x0A",            // 0x0A
    "SET_CONTROLLER_MODE",     // 0x0B
    "SET_INPUT_POS",           // 0x0C
    "SET_INPUT_VEL",           // 0x0D
    "SET_INPUT_TORQUE",        // 0x0E
    "SET_LIMITS",              // 0x0F
    "UNKNOWN_0x10",            // 0x10
    "SET_TRAJ_VEL_LIMIT",      // 0x11
    "SET_TRAJ_ACCEL_LIMITS",   // 0x12
    "SET_TRAJ_INERTIA",        // 0x13
    "GET_IQ",                  // 0x14
    "GET_TEMPERATURE",         // 0x15
    "REBOOT",                  // 0x16
    "GET_BUS_VOLTAGE_CURRENT", // 0x17
    "CLEAR_ERRORS",            // 0x18
    "SET_ABSOLUTE_POSITION",   // 0x19
    "SET_POS_GAIN",            // 0x1A
    "SET_VEL_GAINS",           // 0x1B
    "GET_TORQUES",             // 0x1C
    "GET_POWERS",              // 0x1D
    "UNKNOWN_0x1E",            // 0x1E
    "ENTER_DFU_MODE"           // 0x1F
};

static const char* odrive_axis_state_names[] = {
    "UNDEFINED",
    "IDLE",
    "STARTUP_SEQUENCE",
    "FULL_CALIBRATION",
    "MOTOR_CALIBRATION",
    "UNKNOWN_5",
    "ENCODER_INDEX_SEARCH",
    "ENCODER_OFFSET_CALIBRATION",
    "CLOSED_LOOP_CONTROL",
    "LOCKIN_SPIN",
    "ENCODER_DIR_FIND",
    "HOMING",
    "ENCODER_HALL_POLARITY_CALIBRATION",
    "ENCODER_HALL_PHASE_CALIBRATION"
};

/* Private function prototypes -----------------------------------------------*/
static void ODrive_FloatToBytes(float value, uint8_t *bytes);
static float ODrive_BytesToFloat(uint8_t *bytes);
static void ODrive_Uint32ToBytes(uint32_t value, uint8_t *bytes);
static uint32_t ODrive_BytesToUint32(uint8_t *bytes);
static void ODrive_Int16ToBytes(int16_t value, uint8_t *bytes);
static int16_t ODrive_BytesToInt16(uint8_t *bytes);

/* Initialization Functions --------------------------------------------------*/

/**
  * @brief  Initialize ODrive CAN handle
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  hcan: Pointer to CAN handle
  * @param  node_id: Node ID for this device
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_CAN_Init(ODrive_CAN_Handle_t *odrive_can, CAN_HandleTypeDef *hcan, uint8_t node_id)
{
    if (odrive_can == NULL || hcan == NULL || node_id > ODRIVE_NODE_ID_MASK)
    {
        return HAL_ERROR;
    }

    // Initialize structure
    odrive_can->hcan = hcan;
    odrive_can->node_id = node_id;
    odrive_can->is_initialized = false;

    // Clear data buffers
    memset(odrive_can->tx_data, 0, sizeof(odrive_can->tx_data));
    memset(odrive_can->rx_data, 0, sizeof(odrive_can->rx_data));

    // Setup TX header defaults
    odrive_can->tx_header.StdId = 0;
    odrive_can->tx_header.ExtId = 0;
    odrive_can->tx_header.RTR = CAN_RTR_DATA;
    odrive_can->tx_header.IDE = CAN_ID_STD;
    odrive_can->tx_header.DLC = 8;
    odrive_can->tx_header.TransmitGlobalTime = DISABLE;

    odrive_can->is_initialized = true;

    return HAL_OK;
}

/**
  * @brief  Configure CAN filter for ODrive communication
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_CAN_ConfigFilter(ODrive_CAN_Handle_t *odrive_can)
{
    if (odrive_can == NULL || !odrive_can->is_initialized)
    {
        return HAL_ERROR;
    }

    CAN_FilterTypeDef can_filter_config;

    // Configure filter to accept all messages
    can_filter_config.FilterActivation = ENABLE;
    can_filter_config.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter_config.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter_config.FilterIdHigh = 0x0000;
    can_filter_config.FilterIdLow = 0x0000;
    can_filter_config.FilterMaskIdHigh = 0x0000;
    can_filter_config.FilterMaskIdLow = 0x0000;
    can_filter_config.FilterBank = 0;
    can_filter_config.FilterFIFOAssignment = CAN_RX_FIFO0;

    return HAL_CAN_ConfigFilter(odrive_can->hcan, &can_filter_config);
}

/**
  * @brief  Start CAN communication
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_CAN_Start(ODrive_CAN_Handle_t *odrive_can)
{
    if (odrive_can == NULL || !odrive_can->is_initialized)
    {
        return HAL_ERROR;
    }

    return HAL_CAN_Start(odrive_can->hcan);
}

/* Low-level Communication Functions -----------------------------------------*/

/**
  * @brief  Check CAN bus status before sending
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @retval HAL status (HAL_OK if ready to send, HAL_ERROR if not ready, HAL_BUSY if mailboxes full)
  */
HAL_StatusTypeDef ODrive_CAN_CheckBusStatus(ODrive_CAN_Handle_t *odrive_can)
{
    if (odrive_can == NULL || !odrive_can->is_initialized)
    {
        return HAL_ERROR;
    }

    // Check CAN state
    HAL_CAN_StateTypeDef can_state = HAL_CAN_GetState(odrive_can->hcan);
    if (can_state != HAL_CAN_STATE_LISTENING && can_state != HAL_CAN_STATE_READY)
    {
      return HAL_ERROR;
    }

    // Check if TX mailboxes are available
    if (HAL_CAN_GetTxMailboxesFreeLevel(odrive_can->hcan) == 0)
    {
        return HAL_BUSY;
    }

    return HAL_OK;
}

/**
  * @brief  Send CAN message to ODrive
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @param  cmd_id: Command ID
  * @param  data: Pointer to data buffer
  * @param  length: Data length (0-8 bytes)
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_CAN_SendMessage(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                        ODrive_CAN_CommandID_t cmd_id, uint8_t *data, uint8_t length)
{
    if (odrive_can == NULL || !odrive_can->is_initialized || length > ODRIVE_MAX_DATA_LENGTH)
    {
        return HAL_ERROR;
    }

    // Check CAN state before sending
    HAL_CAN_StateTypeDef can_state = HAL_CAN_GetState(odrive_can->hcan);
    if (can_state != HAL_CAN_STATE_LISTENING && can_state != HAL_CAN_STATE_READY)
    {
      return HAL_ERROR;
    }

    // Check if TX mailboxes are available
    if (HAL_CAN_GetTxMailboxesFreeLevel(odrive_can->hcan) == 0)
    {
      return HAL_BUSY;
    }

    // Create CAN ID
    odrive_can->tx_header.StdId = ODrive_CreateCANID(target_node_id, cmd_id);
    odrive_can->tx_header.DLC = length;
    odrive_can->tx_header.RTR = CAN_RTR_DATA;

    // Clear and copy data
    memset(odrive_can->tx_data, 0, sizeof(odrive_can->tx_data));
    if (data != NULL && length > 0)
    {
        memcpy(odrive_can->tx_data, data, length);
    }

    return HAL_CAN_AddTxMessage(odrive_can->hcan, &odrive_can->tx_header,
                               odrive_can->tx_data, &odrive_can->tx_mailbox);
}

/**
  * @brief  Send RTR (Remote Transmission Request) message
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @param  cmd_id: Command ID
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_CAN_SendRTR(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                    ODrive_CAN_CommandID_t cmd_id)
{
    if (odrive_can == NULL || !odrive_can->is_initialized)
    {
        return HAL_ERROR;
    }

    // Check CAN state before sending
    HAL_CAN_StateTypeDef can_state = HAL_CAN_GetState(odrive_can->hcan);
    if (can_state != HAL_CAN_STATE_LISTENING && can_state != HAL_CAN_STATE_READY)
    {
      return HAL_ERROR;
    }

    // Check if TX mailboxes are available
    if (HAL_CAN_GetTxMailboxesFreeLevel(odrive_can->hcan) == 0)
    {
      return HAL_BUSY;
    }

    // Create CAN ID
    odrive_can->tx_header.StdId = ODrive_CreateCANID(target_node_id, cmd_id);
      // ODrive CANSimple requests are sent as RTR frames.
      // Some HAL versions/targets misbehave if pData is NULL even for DLC=0.
      // Also, setting DLC=8 improves compatibility (expected response length).
      odrive_can->tx_header.DLC = 8;
    odrive_can->tx_header.RTR = CAN_RTR_REMOTE;

      // Provide a valid buffer pointer for HAL_CAN_AddTxMessage().
      // Data bytes are ignored for RTR frames, but the pointer must be valid.
      memset(odrive_can->tx_data, 0, sizeof(odrive_can->tx_data));
    return HAL_CAN_AddTxMessage(odrive_can->hcan, &odrive_can->tx_header,
                                 odrive_can->tx_data, &odrive_can->tx_mailbox);
}

/* Host → ODrive Command Functions -------------------------------------------*/

/**
  * @brief  Send Emergency Stop command
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_SendEstop(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id)
{
    return ODrive_CAN_SendMessage(odrive_can, target_node_id, ODRIVE_CMD_ESTOP, NULL, 0);
}

/**
  * @brief  Set axis state
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @param  axis_state: Desired axis state
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_SetAxisState(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                     ODrive_AxisState_t axis_state)
{
    uint8_t data[4];
    ODrive_Uint32ToBytes((uint32_t)axis_state, data);
    return ODrive_CAN_SendMessage(odrive_can, target_node_id, ODRIVE_CMD_SET_AXIS_STATE, data, 4);
}

/**
  * @brief  Set controller mode
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @param  control_mode: Control mode
  * @param  input_mode: Input mode
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_SetControllerMode(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                          ODrive_ControlMode_t control_mode, ODrive_InputMode_t input_mode)
{
    uint8_t data[8];
    ODrive_Uint32ToBytes((uint32_t)control_mode, &data[0]);
    ODrive_Uint32ToBytes((uint32_t)input_mode, &data[4]);
    return ODrive_CAN_SendMessage(odrive_can, target_node_id, ODRIVE_CMD_SET_CONTROLLER_MODE, data, 8);
}

/**
  * @brief  Set input position with feedforward
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @param  input_pos: Input position (rev)
  * @param  vel_ff: Velocity feedforward (0.001 rev/s scale)
  * @param  torque_ff: Torque feedforward (0.001 Nm scale)
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_SetInputPos(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                    float input_pos, int16_t vel_ff, int16_t torque_ff)
{
    uint8_t data[8];
    ODrive_FloatToBytes(input_pos, &data[0]);
    ODrive_Int16ToBytes(vel_ff, &data[4]);
    ODrive_Int16ToBytes(torque_ff, &data[6]);
    return ODrive_CAN_SendMessage(odrive_can, target_node_id, ODRIVE_CMD_SET_INPUT_POS, data, 8);
}

/**
  * @brief  Set input velocity
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @param  input_vel: Input velocity (rev/s)
  * @param  input_torque_ff: Input torque feedforward (Nm)
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_SetInputVel(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                    float input_vel, float input_torque_ff)
{
    uint8_t data[8];
    ODrive_FloatToBytes(input_vel, &data[0]);
    ODrive_FloatToBytes(input_torque_ff, &data[4]);
    return ODrive_CAN_SendMessage(odrive_can, target_node_id, ODRIVE_CMD_SET_INPUT_VEL, data, 8);
}

/**
  * @brief  Set input torque
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @param  input_torque: Input torque (Nm)
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_SetInputTorque(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                       float input_torque)
{
    uint8_t data[4];
    ODrive_FloatToBytes(input_torque, data);
    return ODrive_CAN_SendMessage(odrive_can, target_node_id, ODRIVE_CMD_SET_INPUT_TORQUE, data, 4);
}

/**
  * @brief  Set velocity and current limits
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @param  velocity_limit: Velocity limit (rev/s)
  * @param  current_limit: Current limit (A)
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_SetLimits(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                  float velocity_limit, float current_limit)
{
    uint8_t data[8];
    ODrive_FloatToBytes(velocity_limit, &data[0]);
    ODrive_FloatToBytes(current_limit, &data[4]);
    return ODrive_CAN_SendMessage(odrive_can, target_node_id, ODRIVE_CMD_SET_LIMITS, data, 8);
}

/**
  * @brief  Set trajectory velocity limit
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @param  traj_vel_limit: Trajectory velocity limit (rev/s)
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_SetTrajVelLimit(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                        float traj_vel_limit)
{
    uint8_t data[4];
    ODrive_FloatToBytes(traj_vel_limit, data);
    return ODrive_CAN_SendMessage(odrive_can, target_node_id, ODRIVE_CMD_SET_TRAJ_VEL_LIMIT, data, 4);
}

/**
  * @brief  Set trajectory acceleration limits
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @param  traj_accel_limit: Trajectory acceleration limit (rev/s²)
  * @param  traj_decel_limit: Trajectory deceleration limit (rev/s²)
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_SetTrajAccelLimits(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                           float traj_accel_limit, float traj_decel_limit)
{
    uint8_t data[8];
    ODrive_FloatToBytes(traj_accel_limit, &data[0]);
    ODrive_FloatToBytes(traj_decel_limit, &data[4]);
    return ODrive_CAN_SendMessage(odrive_can, target_node_id, ODRIVE_CMD_SET_TRAJ_ACCEL_LIMITS, data, 8);
}

/**
  * @brief  Set trajectory inertia
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @param  traj_inertia: Trajectory inertia (Nm/(rev/s²))
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_SetTrajInertia(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                       float traj_inertia)
{
    uint8_t data[4];
    ODrive_FloatToBytes(traj_inertia, data);
    return ODrive_CAN_SendMessage(odrive_can, target_node_id, ODRIVE_CMD_SET_TRAJ_INERTIA, data, 4);
}

/**
  * @brief  Reboot ODrive
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @param  action: Reboot action
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_Reboot(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                               ODrive_RebootAction_t action)
{
    uint8_t data[1] = {(uint8_t)action};
    return ODrive_CAN_SendMessage(odrive_can, target_node_id, ODRIVE_CMD_REBOOT, data, 1);
}

/**
  * @brief  Clear errors
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @param  identify: Identify flag (for LED blinking)
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_ClearErrors(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                    uint8_t identify)
{
    uint8_t data[1] = {identify};
    return ODrive_CAN_SendMessage(odrive_can, target_node_id, ODRIVE_CMD_CLEAR_ERRORS, data, 1);
}

/**
  * @brief  Set absolute position
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @param  position: Position (rev)
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_SetAbsolutePosition(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                            float position)
{
    uint8_t data[4];
    ODrive_FloatToBytes(position, data);
    return ODrive_CAN_SendMessage(odrive_can, target_node_id, ODRIVE_CMD_SET_ABSOLUTE_POSITION, data, 4);
}

/**
  * @brief  Set position gain
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @param  pos_gain: Position gain ((rev/s) / rev)
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_SetPosGain(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                   float pos_gain)
{
    uint8_t data[4];
    ODrive_FloatToBytes(pos_gain, data);
    return ODrive_CAN_SendMessage(odrive_can, target_node_id, ODRIVE_CMD_SET_POS_GAIN, data, 4);
}

/**
  * @brief  Set velocity gains
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @param  vel_gain: Velocity gain (Nm / (rev/s))
  * @param  vel_integrator_gain: Velocity integrator gain (Nm / rev)
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_SetVelGains(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id,
                                    float vel_gain, float vel_integrator_gain)
{
    uint8_t data[8];
    ODrive_FloatToBytes(vel_gain, &data[0]);
    ODrive_FloatToBytes(vel_integrator_gain, &data[4]);
    return ODrive_CAN_SendMessage(odrive_can, target_node_id, ODRIVE_CMD_SET_VEL_GAINS, data, 8);
}

/**
  * @brief  Enter DFU mode
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_EnterDFUMode(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id)
{
    return ODrive_CAN_SendMessage(odrive_can, target_node_id, ODRIVE_CMD_ENTER_DFU_MODE, NULL, 0);
}

/* Request Functions (RTR) ---------------------------------------------------*/

/**
  * @brief  Request version information
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_RequestVersion(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id)
{
    return ODrive_CAN_SendRTR(odrive_can, target_node_id, ODRIVE_CMD_GET_VERSION);
}

/**
  * @brief  Request heartbeat
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_RequestHeartbeat(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id)
{
    return ODrive_CAN_SendRTR(odrive_can, target_node_id, ODRIVE_CMD_HEARTBEAT);
}

/**
  * @brief  Request error information
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_RequestError(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id)
{
    return ODrive_CAN_SendRTR(odrive_can, target_node_id, ODRIVE_CMD_GET_ERROR);
}

/**
  * @brief  Request encoder estimates
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_RequestEncoderEstimates(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id)
{
    return ODrive_CAN_SendRTR(odrive_can, target_node_id, ODRIVE_CMD_GET_ENCODER_ESTIMATES);
}

/**
  * @brief  Request Iq values
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_RequestIq(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id)
{
    return ODrive_CAN_SendRTR(odrive_can, target_node_id, ODRIVE_CMD_GET_IQ);
}

/**
  * @brief  Request temperature
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_RequestTemperature(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id)
{
    return ODrive_CAN_SendRTR(odrive_can, target_node_id, ODRIVE_CMD_GET_TEMPERATURE);
}

/**
  * @brief  Request bus voltage and current
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_RequestBusVoltageCurrent(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id)
{
    return ODrive_CAN_SendRTR(odrive_can, target_node_id, ODRIVE_CMD_GET_BUS_VOLTAGE_CURRENT);
}

/**
  * @brief  Request torque values
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_RequestTorques(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id)
{
    return ODrive_CAN_SendRTR(odrive_can, target_node_id, ODRIVE_CMD_GET_TORQUES);
}

/**
  * @brief  Request power values
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  target_node_id: Target node ID
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_RequestPowers(ODrive_CAN_Handle_t *odrive_can, uint8_t target_node_id)
{
    return ODrive_CAN_SendRTR(odrive_can, target_node_id, ODRIVE_CMD_GET_POWERS);
}

/* Response Parsing Functions ------------------------------------------------*/

/**
  * @brief  Parse version message
  * @param  data: Pointer to received data
  * @param  version: Pointer to version structure
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_ParseVersion(uint8_t *data, ODrive_Version_t *version)
{
    if (data == NULL || version == NULL)
    {
        return HAL_ERROR;
    }

    version->protocol_version = data[0];
    version->hw_version_major = data[1];
    version->hw_version_minor = data[2];
    version->hw_version_variant = data[3];
    version->fw_version_major = data[4];
    version->fw_version_minor = data[5];
    version->fw_version_revision = data[6];
    version->fw_version_unreleased = data[7];

    return HAL_OK;
}

/**
  * @brief  Parse heartbeat message
  * @param  data: Pointer to received data
  * @param  heartbeat: Pointer to heartbeat structure
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_ParseHeartbeat(uint8_t *data, ODrive_Heartbeat_t *heartbeat)
{
    if (data == NULL || heartbeat == NULL)
    {
        return HAL_ERROR;
    }

    heartbeat->axis_error = ODrive_BytesToUint32(&data[0]);
    heartbeat->axis_state = data[4];
    heartbeat->procedure_result = data[5];
    heartbeat->trajectory_done_flag = data[6];
    heartbeat->reserved = data[7];

    return HAL_OK;
}

/**
  * @brief  Parse error message
  * @param  data: Pointer to received data
  * @param  error: Pointer to error structure
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_ParseError(uint8_t *data, ODrive_Error_t *error)
{
    if (data == NULL || error == NULL)
    {
        return HAL_ERROR;
    }

    error->active_errors = ODrive_BytesToUint32(&data[0]);
    error->disarm_reason = ODrive_BytesToUint32(&data[4]);

    return HAL_OK;
}

/**
  * @brief  Parse encoder estimates message
  * @param  data: Pointer to received data
  * @param  encoder: Pointer to encoder structure
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_ParseEncoderEstimates(uint8_t *data, ODrive_EncoderEstimates_t *encoder)
{
    if (data == NULL || encoder == NULL)
    {
        return HAL_ERROR;
    }

    encoder->pos_estimate = ODrive_BytesToFloat(&data[0]);
    encoder->vel_estimate = ODrive_BytesToFloat(&data[4]);

    return HAL_OK;
}

/**
  * @brief  Parse Iq message
  * @param  data: Pointer to received data
  * @param  iq: Pointer to Iq structure
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_ParseIq(uint8_t *data, ODrive_Iq_t *iq)
{
    if (data == NULL || iq == NULL)
    {
        return HAL_ERROR;
    }

    iq->iq_setpoint = ODrive_BytesToFloat(&data[0]);
    iq->iq_measured = ODrive_BytesToFloat(&data[4]);

    return HAL_OK;
}

/**
  * @brief  Parse temperature message
  * @param  data: Pointer to received data
  * @param  temperature: Pointer to temperature structure
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_ParseTemperature(uint8_t *data, ODrive_Temperature_t *temperature)
{
    if (data == NULL || temperature == NULL)
    {
        return HAL_ERROR;
    }

    temperature->fet_temperature = ODrive_BytesToFloat(&data[0]);
    temperature->motor_temperature = ODrive_BytesToFloat(&data[4]);

    return HAL_OK;
}

/**
  * @brief  Parse bus voltage and current message
  * @param  data: Pointer to received data
  * @param  bus_data: Pointer to bus data structure
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_ParseBusVoltageCurrent(uint8_t *data, ODrive_BusVoltageCurrent_t *bus_data)
{
    if (data == NULL || bus_data == NULL)
    {
        return HAL_ERROR;
    }

    bus_data->bus_voltage = ODrive_BytesToFloat(&data[0]);
    bus_data->bus_current = ODrive_BytesToFloat(&data[4]);

    return HAL_OK;
}

/**
  * @brief  Parse torques message
  * @param  data: Pointer to received data
  * @param  torques: Pointer to torques structure
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_ParseTorques(uint8_t *data, ODrive_Torques_t *torques)
{
    if (data == NULL || torques == NULL)
    {
        return HAL_ERROR;
    }

    torques->torque_target = ODrive_BytesToFloat(&data[0]);
    torques->torque_estimate = ODrive_BytesToFloat(&data[4]);

    return HAL_OK;
}

/**
  * @brief  Parse powers message
  * @param  data: Pointer to received data
  * @param  powers: Pointer to powers structure
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_ParsePowers(uint8_t *data, ODrive_Powers_t *powers)
{
    if (data == NULL || powers == NULL)
    {
        return HAL_ERROR;
    }

    powers->electrical_power = ODrive_BytesToFloat(&data[0]);
    powers->mechanical_power = ODrive_BytesToFloat(&data[4]);

    return HAL_OK;
}

/* Utility Functions ---------------------------------------------------------*/

/**
  * @brief  Create CAN ID from node ID and command ID
  * @param  node_id: Node ID
  * @param  cmd_id: Command ID
  * @retval 11-bit CAN ID
  */
uint32_t ODrive_CreateCANID(uint8_t node_id, ODrive_CAN_CommandID_t cmd_id)
{
    return ODRIVE_CREATE_CAN_ID(node_id, cmd_id);
}

/**
  * @brief  Extract node ID from CAN message ID
  * @param  can_id: CAN message ID
  * @retval Node ID
  */
uint8_t ODrive_GetNodeIDFromCANID(uint32_t can_id)
{
    return ODRIVE_GET_NODE_ID(can_id);
}

/**
  * @brief  Extract command ID from CAN message ID
  * @param  can_id: CAN message ID
  * @retval Command ID
  */
ODrive_CAN_CommandID_t ODrive_GetCmdIDFromCANID(uint32_t can_id)
{
    return (ODrive_CAN_CommandID_t)ODRIVE_GET_CMD_ID(can_id);
}

/**
  * @brief  Get command name string
  * @param  cmd_id: Command ID
  * @retval Pointer to command name string
  */
const char* ODrive_GetCommandName(ODrive_CAN_CommandID_t cmd_id)
{
    if (cmd_id <= ODRIVE_CMD_ENTER_DFU_MODE)
    {
        return odrive_command_names[cmd_id];
    }
    return "UNKNOWN";
}

/**
  * @brief  Get axis state name string
  * @param  state: Axis state
  * @retval Pointer to axis state name string
  */
const char* ODrive_GetAxisStateName(ODrive_AxisState_t state)
{
    if (state < (sizeof(odrive_axis_state_names) / sizeof(odrive_axis_state_names[0])))
    {
        return odrive_axis_state_names[state];
    }
    return "UNKNOWN";
}

/* Discovery and Addressing Functions ----------------------------------------*/

/**
  * @brief  Discover ODrive devices on CAN bus
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_DiscoverDevices(ODrive_CAN_Handle_t *odrive_can)
{
    return ODrive_CAN_SendRTR(odrive_can, ODRIVE_BROADCAST_NODE_ID, ODRIVE_CMD_ADDRESS);
}

/**
  * @brief  Set node ID for ODrive device
  * @param  odrive_can: Pointer to ODrive CAN handle
  * @param  old_node_id: Current node ID (or broadcast ID)
  * @param  new_node_id: New node ID to assign
  * @param  serial_number: Serial number (0 for wildcard)
  * @retval HAL status
  */
HAL_StatusTypeDef ODrive_SetNodeID(ODrive_CAN_Handle_t *odrive_can, uint8_t old_node_id, 
                                  uint8_t new_node_id, uint64_t serial_number)
{
    uint8_t data[8];
    data[0] = new_node_id;

    // Pack 48-bit serial number (6 bytes)
    for (int i = 0; i < 6; i++)
    {
        data[1 + i] = (serial_number >> (8 * i)) & 0xFF;
    }

    data[7] = 0; // Connection ID

    return ODrive_CAN_SendMessage(odrive_can, old_node_id, ODRIVE_CMD_ADDRESS, data, 8);
}

/* Private Functions ---------------------------------------------------------*/

/**
  * @brief  Convert float to byte array (little endian)
  * @param  value: Float value to convert
  * @param  bytes: Pointer to byte array (4 bytes)
  * @retval None
  */
static void ODrive_FloatToBytes(float value, uint8_t *bytes)
{
    union {
        float f;
        uint8_t b[4];
    } data;

    data.f = value;
    memcpy(bytes, data.b, 4);
}

/**
  * @brief  Convert byte array to float (little endian)
  * @param  bytes: Pointer to byte array (4 bytes)
  * @retval Float value
  */
static float ODrive_BytesToFloat(uint8_t *bytes)
{
    union {
        float f;
        uint8_t b[4];
    } data;

    memcpy(data.b, bytes, 4);
    return data.f;
}

/**
  * @brief  Convert uint32_t to byte array (little endian)
  * @param  value: uint32_t value to convert
  * @param  bytes: Pointer to byte array (4 bytes)
  * @retval None
  */
static void ODrive_Uint32ToBytes(uint32_t value, uint8_t *bytes)
{
    bytes[0] = (value >> 0) & 0xFF;
    bytes[1] = (value >> 8) & 0xFF;
    bytes[2] = (value >> 16) & 0xFF;
    bytes[3] = (value >> 24) & 0xFF;
}

/**
  * @brief  Convert byte array to uint32_t (little endian)
  * @param  bytes: Pointer to byte array (4 bytes)
  * @retval uint32_t value
  */
static uint32_t ODrive_BytesToUint32(uint8_t *bytes)
{
    return ((uint32_t)bytes[0] << 0) |
           ((uint32_t)bytes[1] << 8) |
           ((uint32_t)bytes[2] << 16) |
           ((uint32_t)bytes[3] << 24);
}

/**
  * @brief  Convert int16_t to byte array (little endian)
  * @param  value: int16_t value to convert
  * @param  bytes: Pointer to byte array (2 bytes)
  * @retval None
  */
static void ODrive_Int16ToBytes(int16_t value, uint8_t *bytes)
{
    bytes[0] = (value >> 0) & 0xFF;
    bytes[1] = (value >> 8) & 0xFF;
}

/**
  * @brief  Convert byte array to int16_t (little endian)
  * @param  bytes: Pointer to byte array (2 bytes)
  * @retval int16_t value
  */
static int16_t ODrive_BytesToInt16(uint8_t *bytes)
{
    return ((int16_t)bytes[0] << 0) |
           ((int16_t)bytes[1] << 8);
}
