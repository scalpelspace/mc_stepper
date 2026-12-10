/*******************************************************************************
 * @file can_handlers.h
 * @brief Custom CAN handlers.
 *******************************************************************************
 */

#ifndef MC_STEPPER__CAN_HANDLERS_H
#define MC_STEPPER__CAN_HANDLERS_H

/** Public functions. *********************************************************/

/**
 * @brief Apply pending stepper reconfiguration requests from the main context.
 *
 * The command_stepper_current and command_stepper_motion CAN handlers run in
 * interrupt context and only capture the request. This function performs the
 * blocking TMC2209 register updates and controls recalibration, and must be
 * polled from a scheduler task. No-op when nothing is pending or the driver is
 * not disabled.
 */
void can_stepper_reconfig_run(void);

#endif
