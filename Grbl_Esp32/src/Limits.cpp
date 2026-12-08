/*
  Limits.cpp - code pertaining to limit-switches and performing the homing cycle
  Part of Grbl

  Copyright (c) 2012-2016 Sungeun K. Jeon for Gnea Research LLC
  Copyright (c) 2009-2011 Simen Svale Skogsrud

	2018 -	Bart Dring This file was modifed for use on the ESP32
					CPU. Do not use this with Grbl for atMega328P
  2018-12-29 - Wolfgang Lienbacher renamed file from limits.h to grbl_limits.h
          fixing ambiguation issues with limit.h in the esp32 Arduino Framework
          when compiling with VS-Code/PlatformIO.

  Grbl is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  Grbl is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with Grbl.  If not, see <http://www.gnu.org/licenses/>.
*/

#include "Grbl.h"

uint8_t n_homing_locate_cycle = NHomingLocateCycle;

xQueueHandle limit_sw_queue;  // used by limit switch debouncing

TaskHandle_t saveLimitsTaskHandle;  // Task handle for the saveLimits task

// Homing axis search distance multiplier. Computed by this value times the cycle travel.
#ifndef HOMING_AXIS_SEARCH_SCALAR
#    define HOMING_AXIS_SEARCH_SCALAR 1.1  // Must be > 1 to ensure limit switch will be engaged.
#endif
#ifndef HOMING_AXIS_LOCATE_SCALAR
#    define HOMING_AXIS_LOCATE_SCALAR 5.0  // Must be > 1 to ensure limit switch is cleared.
#endif

void IRAM_ATTR isr_limit_switches(void* arg) {
    // Ignore limit switches if already in an alarm state or in-process of executing an alarm.
    // When in the alarm state, Grbl should have been reset or will force a reset, so any pending
    // moves in the planner and serial buffers are all cleared and newly sent blocks will be
    // locked out until a homing cycle or a kill lock command. Allows the user to disable the hard
    // limit setting if their limits are constantly triggering after a reset and move their axes.
    int axis = (int)(intptr_t)arg;
    if ((sys.state != State::Alarm || axis == REMOVABLE_AXIS_LIMIT) && sys.state != State::Homing) {
        if (sys_rt_exec_alarm == ExecAlarm::None) {
#ifdef ENABLE_SOFTWARE_DEBOUNCE
            // we will start a task that will recheck the switches after a small delay
            xQueueSendFromISR(limit_sw_queue, &axis, NULL);
#else
#    ifdef HARD_LIMIT_FORCE_STATE_CHECK
            // Check limit pin state.
            AxisMask pinMask = limits_get_state();
            if (pinMask) {
                sys_rt_exec_alarm = ExecAlarm::HardLimit;  // Indicate hard limit critical event
                mc_reset();                                // Initiate system kill.
                sys_rt_exec_alarm = ExecAlarm::HardLimit;  // Indicate hard limit critical event
            }
#    else
            grbl_msg_sendf(CLIENT_ALL, MsgLevel::Debug, "Hard limits");
            sys_rt_exec_alarm = ExecAlarm::HardLimit;  // Indicate hard limit critical event
            mc_reset();                                // Initiate system kill.
            sys_rt_exec_alarm = ExecAlarm::HardLimit;  // Indicate hard limit critical event
#    endif
            if (saveLimitsTaskHandle != NULL) {
                // Trigger the saveLimits task here
                BaseType_t xHigherPriorityTaskWoken = pdFALSE;
                vTaskNotifyGiveFromISR(saveLimitsTaskHandle, &xHigherPriorityTaskWoken);
                // If a higher priority task was woken, yield control
                if (xHigherPriorityTaskWoken == pdTRUE) {
                    portYIELD_FROM_ISR();  // Correct usage without parameters
                }
            }
#endif
        }
    }
}

static constexpr uint32_t LIMIT_DIR_SNAPSHOT_VALID = (1UL << 31);

// Pack active moving-axis and direction bits from a planner block into a task-notification word.
static uint32_t packBlockDirectionSnapshot(const plan_block_t* block) {
    uint8_t movingAxes = 0;
    uint8_t dirBits    = 0;
    if (block != NULL) {
        auto n_axis = number_axis->get();
        for (int axis = 0; axis < n_axis; axis++) {
            if (block->steps[axis] != 0) {
                movingAxes |= bit(axis);
            }
        }
        dirBits = block->direction_bits;
    }
    return LIMIT_DIR_SNAPSHOT_VALID | (static_cast<uint32_t>(dirBits) << 8) | static_cast<uint32_t>(movingAxes);
}

// Define the saveLimits task function
void saveLimitsTaskFunction(void* pvParameters) {
    while (true) {
        uint32_t notifyVal = 0;
        xTaskNotifyWait(0, 0xFFFFFFFFUL, &notifyVal, portMAX_DELAY);  // Wait for notification

        delay(10);

        if ((notifyVal & LIMIT_DIR_SNAPSHOT_VALID) == 0) {
            notifyVal = packBlockDirectionSnapshot(plan_get_current_block());
        }
        uint8_t movingAxes = static_cast<uint8_t>(notifyVal & 0xFF);
        uint8_t dirBits    = static_cast<uint8_t>((notifyVal >> 8) & 0xFF);

        // Check limit pin state.
        AxisMask pinMask = limits_get_state();
        if (pinMask) {
            AxisMask is_test      = 0;
            AxisMask is_limit     = 0;
            char     msg_temp[10] = "";
            auto     n_axis       = number_axis->get();
            for (int axis = 0; axis < n_axis; axis++) {
                if (bitnum_istrue(pinMask, axis) && isAxisValid(axis)) {
                    if (bitnum_istrue(movingAxes, axis)) {
                        if (bitnum_istrue(dirBits, axis)) {
                            if (bit_isfalse(limit_axis_move_positive->get(), bit(axis)) && bit_isfalse(limit_axis_move_negative->get(), bit(axis))) {
                                limit_axis_move_negative->setAxis(axis, true);
                                limit_axis_move_positive->setAxis(axis, false);
                                bit_true(is_limit, bit(axis));
                            }
                        } else {
                            if (bit_isfalse(limit_axis_move_negative->get(), bit(axis)) && bit_isfalse(limit_axis_move_positive->get(), bit(axis))) {
                                limit_axis_move_negative->setAxis(axis, false);
                                limit_axis_move_positive->setAxis(axis, true);
                                bit_true(is_limit, bit(axis));
                            }
                        }
                    } else {
                        // limit_axis_move_negative->setAxis(axis, true);
                        // limit_axis_move_positive->setAxis(axis, true);
                        bit_true(is_test, bit(axis));
                    }
                } else {
                    limit_axis_move_negative->setAxis(axis, false);
                    limit_axis_move_positive->setAxis(axis, false);
                }
            }
            if (is_test) {
                maskToString(is_test, msg_temp);
                grbl_msg_sendf(CLIENT_ALL, MsgLevel::Info, "Switch test on axis: %s", msg_temp);
                is_test = 0;
            }
            if (is_limit) {
                report_limit_state();
                is_limit = 0;
            }
        } else {
            limit_axis_move_negative->setDefault();
            limit_axis_move_positive->setDefault();
        }

        Error err1 = limit_axis_move_negative->saveValue();
        Error err2 = limit_axis_move_positive->saveValue();
        if (rownd_verbose_enable->get()) {
            grbl_msg_sendf(CLIENT_ALL, MsgLevel::Info, "LAMN: %s, LAMP %s", errorString(err1), errorString(err2));
        }
    }
}

// Homes the specified cycle axes, sets the machine position, and performs a pull-off motion after
// completing. Homing is a special motion case, which involves rapid uncontrolled stops to locate
// the trigger point of the limit switches. The rapid stops are handled by a system level axis lock
// mask, which prevents the stepper algorithm from executing step pulses. Homing motions typically
// circumvent the processes for executing motions in normal operation.
// NOTE: Only the abort realtime command can interrupt this process.
// TODO: Move limit pin-specific calls to a general function for portability.
void limits_go_home(uint8_t cycle_mask) {
    if (sys.abort) {
        return;  // Block if system reset has been issued.
    }

    uint8_t cycle_count = (2 * (n_homing_locate_cycle + 1));

    if (bit_istrue(cycle_mask, bit(REMOVABLE_AXIS_LIMIT))) {
        if (!atc_connected->get()) {
            grbl_msg_sendf(CLIENT_ALL, MsgLevel::Warning, "ATC homing blocked: ATC connection is required.");
            return;
        } else if (!bit_is_match(cycle_mask, bit(REMOVABLE_AXIS_LIMIT))) {
            grbl_msg_sendf(CLIENT_ALL, MsgLevel::Warning, "ATC homing blocked: must be performed independently");
            if (rownd_verbose_enable->get()) {
                char msg[10] = "";
                grbl_msg_sendf(CLIENT_ALL, MsgLevel::Warning, "cycle_mask: %s, (%i)", maskToString(cycle_mask, msg), cycle_mask);
            }
            return;
        } else {
            if (rownd_param_ATC_home_direction_v2->get()) {
                cycle_count = 3;
            }
        }
    }

    if (rownd_verbose_enable->get()) {
        grbl_msg_sendf(CLIENT_SERIAL, MsgLevel::Info, "Homing cycle count: %i", cycle_count);
    }

    bool is_ErrorDebugSent = false;

    // Initialize plan data struct for homing motion. Spindle and coolant are disabled.

    // Put motors on axes listed in cycle_mask in homing mode and
    // replace cycle_mask with the list of motors that are ready for homing.
    // Motors with non standard homing can home during motors_set_homing_mode(...)
    cycle_mask = motors_set_homing_mode(cycle_mask, true);  // tell motors homing is about to start

    // see if any motors are left
    if (cycle_mask == 0) {
        return;
    }

    plan_line_data_t  plan_data;
    plan_line_data_t* pl_data = &plan_data;
    memset(pl_data, 0, sizeof(plan_line_data_t));
    pl_data->motion                = {};
    pl_data->motion.systemMotion   = 1;
    pl_data->motion.noFeedOverride = 1;
#ifdef USE_LINE_NUMBERS
    pl_data->line_number = HOMING_CYCLE_LINE_NUMBER;
#endif
    // Changed from do/while to for loop to count forward with 1-based cycle numbering
    // Initialize variables used for homing computations.
    // uint8_t n_cycle = (2 * n_homing_locate_cycle + 1);
    uint8_t step_pin[MAX_N_AXIS];
    float   max_travel = 0.0;

    auto n_axis = number_axis->get();
    for (uint8_t idx = 0; idx < n_axis; idx++) {
        // Initialize step pin masks
        step_pin[idx] = bit(idx);
        if (bit_istrue(cycle_mask, bit(idx))) {
            // Set target based on max_travel setting. Ensure homing switches engaged with search scalar.
            max_travel = MAX(max_travel, (HOMING_AXIS_SEARCH_SCALAR)*axis_settings[idx]->max_travel->get());
            if (rownd_verbose_enable->get()) {
                grbl_msg_sendf(CLIENT_SERIAL, MsgLevel::Info, "h %c: %f", "XYZABC"[idx], max_travel);
            }
        }
    }
    // Set search mode with approach at seek rate to quickly engage the specified cycle_mask limit switches.
    bool     approach    = true;
    float    homing_rate = homing_seek_rate->get();
    uint8_t  n_active_axis;
    AxisMask limit_state, axislock;
    for (uint8_t n_cycle = 1; n_cycle <= cycle_count; ++n_cycle) {
        float* target = system_get_mpos();
        // Initialize and declare variables needed for homing routine.
        axislock      = 0;
        n_active_axis = 0;
        for (uint8_t idx = 0; idx < n_axis; idx++) {
            // Set target location for active axes and setup computation for homing rate.
            if (bit_istrue(cycle_mask, bit(idx))) {
                n_active_axis++;
                sys_position[idx] = 0;
                // Set target direction based on cycle mask and homing cycle approach state.
                // NOTE: This happens to compile smaller than any other implementation tried.
                auto mask   = homing_dir_mask->get();
                limit_state = limits_get_state();
                if (bit_istrue(mask, bit(idx))) {
                    if (approach) {
                        if (bitnum_istrue(limit_state, idx)) {
                            // TODO detect if the limit switch is already pressed. if so act accordingly
                        }
                        target[idx] = -max_travel;
                    } else {
                        target[idx] = max_travel;
                    }
                } else {
                    if (approach) {
                        target[idx] = max_travel;
                    } else {
                        target[idx] = -max_travel;
                    }
                }
                if (rownd_verbose_enable->get()) {
                    grbl_msg_sendf(CLIENT_ALL, MsgLevel::Info, "cycle: %i, axis: %c, target: %f", n_cycle, "XYZABC"[idx], target[idx]);
                }

                // Apply axislock to the step port pins active in this cycle.
                axislock |= step_pin[idx];
            }
        }

        homing_rate *= sqrt(n_active_axis);  // [sqrt(number of active axis)] Adjust so individual axes all move at homing rate.
        sys.homing_axis_lock = axislock;
        // Perform homing cycle. Planner buffer should be empty, as required to initiate the homing cycle.
        pl_data->feed_rate = homing_rate;   // Set current homing rate.
        plan_buffer_line(target, pl_data);  // Bypass mc_line(). Directly plan homing motion.
        sys.step_control                  = {};
        sys.step_control.executeSysMotion = true;  // Set to execute homing motion and clear existing flags.
        st_prep_buffer();                          // Prep and fill segment buffer from newly planned block.
        st_wake_up();                              // Initiate motion
        do {
            if (approach) {
                // Check limit state. Lock out cycle axes when they change.
                limit_state = limits_get_state();
                for (uint8_t idx = 0; idx < n_axis; idx++) {
                    if (axislock & step_pin[idx]) {
                        if (bit_istrue(limit_state, bit(idx))) {
                            if (idx == REMOVABLE_AXIS_LIMIT && n_cycle > 1 && rownd_param_ATC_home_direction_v2->get()) {
                                if (rownd_verbose_enable->get() && !is_ErrorDebugSent) {
                                    grbl_msg_sendf(CLIENT_ALL, MsgLevel::Info, "Unexpected switch trigger after first stage while homing ATC (V2)!");
                                    is_ErrorDebugSent = true;
                                }
                            } else {
                                axislock &= ~(step_pin[idx]);
                            }
                        }
                    }
                }
                sys.homing_axis_lock = axislock;
            }
            st_prep_buffer();  // Check and prep segment buffer. NOTE: Should take no longer than 200us.
            // Exit routines: No time to run protocol_execute_realtime() in this loop.
            if (sys_rt_exec_state.bit.safetyDoor || sys_rt_exec_state.bit.reset || sys_rt_exec_state.bit.emergencyStop || cycle_stop) {
                ExecState rt_exec_state;
                rt_exec_state.value = sys_rt_exec_state.value;
                // Homing failure condition: Reset issued during cycle.
                if (rt_exec_state.bit.reset) {
                    sys_rt_exec_alarm = ExecAlarm::HomingFailReset;
                }
                // Homing failure condition: Safety door was opened.
                if (rt_exec_state.bit.safetyDoor) {
                    sys_rt_exec_alarm = ExecAlarm::HomingFailDoor;
                }
                // Homing failure condition: Emergency stop was pressed.
                if (rt_exec_state.bit.emergencyStop) {
                    sys_rt_exec_alarm = ExecAlarm::EmergencyStop;
                }
                // Homing failure condition: Limit switch still engaged after pull-off motion
                if (!approach && (limits_get_state() & cycle_mask)) {
                    sys_rt_exec_alarm = ExecAlarm::HomingFailPulloff;
                }
                // Homing failure condition: Limit switch not found during approach.
                if (approach && cycle_stop) {
                    if (rownd_param_ATC_home_direction_v2->get() && n_cycle == cycle_count) {
                        if (rownd_verbose_enable->get()) {
                            grbl_msg_sendf(CLIENT_ALL, MsgLevel::Info, "ATC homing completed using V2 algorithm");
                        }
                    } else {
                        sys_rt_exec_alarm = ExecAlarm::HomingFailApproach;
                    }
                }

                if (sys_rt_exec_alarm != ExecAlarm::None || sys.state == State::EmergencyStop) {
                    motors_set_homing_mode(cycle_mask, false);  // tell motors homing is done...failed
                    grbl_msg_sendf(CLIENT_ALL, MsgLevel::Debug, "Homing fail");
                    mc_reset();  // Stop motors, if they are running.
                    protocol_execute_realtime();
                    return;
                } else {
                    // Pull-off motion complete. Disable CYCLE_STOP from executing.
                    cycle_stop = false;
                    break;
                }
            }
        } while (STEP_MASK & axislock);
#ifdef USE_I2S_STEPS
        if (current_stepper == ST_I2S_STREAM) {
            if (!approach) {
                delay_ms(I2S_OUT_DELAY_MS);
            }
        }
#endif

        st_reset();                        // Immediately force kill steppers and reset step segment buffer.
        delay_ms(homing_debounce->get());  // Delay to allow transient dynamics to dissipate.
        // Reverse direction and reset homing rate for locate cycle(s).
        approach = !approach;
        // After first cycle, homing enters locating phase. Shorten search to pull-off distance.
        max_travel = homing_pulloff->get();
        if (bit_istrue(cycle_mask, bit(REMOVABLE_AXIS_LIMIT))) {
            if (rownd_param_ATC_home_direction_v2->get()) {
                switch (n_cycle) {
                    case 1:
                        max_travel = -atc_offset->get();
                        break;
                    case 2:
                        max_travel = -(atc_distance->get() + atc_offset->get());
                        max_travel /= HOMING_AXIS_LOCATE_SCALAR;
                        break;
                    case 3:
                        max_travel = atc_distance->get() + atc_offset->get();
                        continue;
                        break;
                    default:
                        if (rownd_verbose_enable->get()) {
                            grbl_msg_sendf(CLIENT_SERIAL, MsgLevel::Info, "ATC homing should never reach this stage! cycle: %i, max_tr: %f", n_cycle, max_travel);
                        }
                        break;
                }
            } else {
                max_travel = atc_distance->get() + atc_offset->get();
            }
        }
        if (approach) {
            max_travel *= HOMING_AXIS_LOCATE_SCALAR;
            homing_rate = homing_feed_rate->get();
        } else {
            homing_rate = homing_seek_rate->get();
        }
    }
    // The active cycle axes should now be homed and machine limits have been located. By
    // default, Grbl defines machine space as all negative, as do most CNCs. Since limit switches
    // can be on either side of an axes, check and set axes machine zero appropriately. Also,
    // set up pull-off maneuver from axes limit switches that have been homed. This provides
    // some initial clearance off the switches and should also help prevent them from falsely
    // triggering when hard limits are enabled or when more than one axes shares a limit pin.
    int32_t set_axis_position;
    // Set machine positions for homed limit switches. Don't update non-homed axes.
    auto mask    = homing_dir_mask->get();
    auto pulloff = homing_pulloff->get();
    for (uint8_t idx = 0; idx < n_axis; idx++) {
        auto steps = axis_settings[idx]->steps_per_mm->get();
        if (idx == REMOVABLE_AXIS_LIMIT) {
            pulloff = atc_distance->get() + atc_offset->get();
        } else {
            pulloff = homing_pulloff->get();
        }
        if (bit_istrue(cycle_mask, bit(idx))) {
            float travel = axis_settings[idx]->max_travel->get();
            float mpos   = axis_settings[idx]->home_mpos->get();

            if (bit_istrue(homing_dir_mask->get(), bit(idx))) {
                sys_position[idx] = (mpos + pulloff) * steps;
            } else {
                sys_position[idx] = (mpos - pulloff) * steps;
            }
            if (idx == REMOVABLE_AXIS_LIMIT) {
                gc_state.Rownd_special = true;
                Error err1             = tool_selected->setValue(1);
                Error err2             = tool_active->setValue(1);
                gc_state.Rownd_special = false;
                if (rownd_verbose_enable->get()) {
                    grbl_msg_sendf(CLIENT_SERIAL, MsgLevel::Info, "tool set to sel: %i (%s), act: %i (%s)", tool_selected->get(), errorString(err1), tool_active->get(), errorString(err2));
                }
            }

            if (bit_istrue(limit_axis_move_negative->get(), bit(idx))) {
                limit_axis_move_negative->setAxis(idx, false);
                limit_axis_move_negative->saveValue();
            }
            if (bit_istrue(limit_axis_move_positive->get(), bit(idx))) {
                limit_axis_move_positive->setAxis(idx, false);
                limit_axis_move_positive->saveValue();
            }
        }
    }
    sys.step_control = {};                      // Return step control to normal operation.
    motors_set_homing_mode(cycle_mask, false);  // tell motors homing is done
}

uint8_t limit_pins[MAX_N_AXIS][2] = { { X_LIMIT_PIN, X2_LIMIT_PIN }, { Y_LIMIT_PIN, Y2_LIMIT_PIN }, { Z_LIMIT_PIN, Z2_LIMIT_PIN }, { A_LIMIT_PIN, A2_LIMIT_PIN }, { B_LIMIT_PIN, B2_LIMIT_PIN }, { C_LIMIT_PIN, C2_LIMIT_PIN } };

uint8_t limit_mask = 0;

void limits_init() {
    limit_mask = 0;
    int mode   = INPUT_PULLUP;
#ifdef DISABLE_LIMIT_PIN_PULL_UP
    mode = INPUT;
#endif
    auto n_axis = number_axis->get();
    for (int axis = 0; axis < n_axis; axis++) {
        for (int gang_index = 0; gang_index < 2; gang_index++) {
            uint8_t pin;
            // if ((pin = limit_pins[axis][gang_index]) != UNDEFINED_PIN && isAxisValid(axis)) {
            if ((pin = limit_pins[axis][gang_index]) != UNDEFINED_PIN) {
                pinMode(pin, mode);
                if (rownd_verbose_enable->get()) {
                    grbl_sendf(CLIENT_SERIAL, "[test: limit: %c | pin:  %i]\r\n", "XYZABC"[axis], pin);
                }
                limit_mask |= bit(axis);
                if (hard_limits->get()) {
                    attachInterruptArg(pin, isr_limit_switches, (void*)axis, RISING);
                    if (rownd_verbose_enable->get()) {
                        grbl_sendf(CLIENT_SERIAL, "[test: attach: %c | pin:  %i]\r\n", "XYZABC"[axis], pin);
                    }
                } else {
                    detachInterrupt(pin);
                    if (rownd_verbose_enable->get()) {
                        grbl_sendf(CLIENT_SERIAL, "[test: deattach: %c | pin:  %i]\r\n", "XYZABC"[axis], pin);
                    }
                }

                if (limit_sw_queue == NULL) {
                    grbl_msg_sendf(CLIENT_SERIAL, MsgLevel::Info, "%s limit switch on pin %s", reportAxisNameMsg(axis, gang_index), pinName(pin).c_str());
                }
            }
        }
    }

    // Setup the saveLimits task here
    if (saveLimitsTaskHandle == NULL)
        xTaskCreate(saveLimitsTaskFunction,  // Task function
                    "saveLimitsTask",        // Task name
                    2048,                    // Stack size
                    NULL,                    // Parameters
                    2,                       // Task priority
                    &saveLimitsTaskHandle);  // Task handle

    // setup task used for debouncing
    if (limit_sw_queue == NULL) {
        limit_sw_queue = xQueueCreate(10, sizeof(int));
        xTaskCreate(limitCheckTask,
                    "limitCheckTask",
                    2048,
                    NULL,
                    5,  // priority
                    NULL);
        grbl_sendf(CLIENT_SERIAL, "limitCheckTask created");
    }
}

// Disables hard limits.
void limits_disable() {
    auto n_axis = number_axis->get();
    for (int axis = 0; axis < n_axis; axis++) {
        for (int gang_index = 0; gang_index < 2; gang_index++) {
            uint8_t pin = limit_pins[axis][gang_index];
            if (pin != UNDEFINED_PIN) {
                detachInterrupt(pin);
                if (rownd_verbose_enable->get()) {
                    grbl_sendf(CLIENT_SERIAL, "[disable: deattach: %c | pin:  %i]\r\n", "XYZABC"[axis], pin);
                }
            }
        }
    }
    if (saveLimitsTaskHandle != NULL) {
        vTaskDelete(saveLimitsTaskHandle);
        saveLimitsTaskHandle = NULL;  // Clear handle before re-creating
    }
}

// Returns limit state as a bit-wise uint8 variable. Each bit indicates an axis limit, where
// triggered is 1 and not triggered is 0. Invert mask is applied. Axes are defined by their
// number in bit position, i.e. Z_AXIS is bit(2), and Y_AXIS is bit(1).
AxisMask limits_get_state() {
    AxisMask pinMask  = 0;
    AxisMask pinNvert = limit_invert->get();
    auto     n_axis   = number_axis->get();
    for (int axis = 0; axis < n_axis; axis++) {
        for (int gang_index = 0; gang_index < 2; gang_index++) {
            uint8_t pin = limit_pins[axis][gang_index];
            // if (pin != UNDEFINED_PIN && isAxisValid(axis)) {
            if (pin != UNDEFINED_PIN) {
                if (bit_istrue(pinNvert, bit(axis)))
                    pinMask |= (!digitalRead(pin) << axis);
                else
                    pinMask |= (digitalRead(pin) << axis);
            }
        }
    }

#ifdef INVERT_LIMIT_PIN_MASK  // not normally used..unless you have both normal and inverted switches
    pinMask ^= INVERT_LIMIT_PIN_MASK;
#endif
    return pinMask;
}

// Performs a soft limit check. Called from mcline() only. Assumes the machine has been homed,
// the workspace volume is in all negative space, and the system is in normal operation.
// NOTE: Used by jogging to limit travel within soft-limit volume.
void limits_soft_check(float* target) {
    if (limitsCheckTravel(target)) {
        sys.soft_limit = true;
        // Force feed hold if cycle is active. All buffered blocks are guaranteed to be within
        // workspace volume so just come to a controlled stop so position is not lost. When complete
        // enter alarm mode.
        if (sys.state == State::Cycle) {
            sys_rt_exec_state.bit.feedHold = true;
            do {
                protocol_execute_realtime();
                if (sys.abort) {
                    return;
                }
            } while (sys.state != State::Idle);
        }
        grbl_msg_sendf(CLIENT_ALL, MsgLevel::Debug, "Soft limits");
        sys_rt_exec_alarm = ExecAlarm::SoftLimit;  // Indicate soft limit critical event
        mc_reset();                                // Issue system reset and ensure spindle and coolant are shutdown.
        sys_rt_exec_alarm = ExecAlarm::SoftLimit;  // Indicate soft limit critical event
        protocol_execute_realtime();               // Execute to enter critical event loop and system abort
        return;
    }
}

// Performs a soft limit check. Called from mcline() only. Assumes the machine has been homed,
// the workspace volume is in all negative space, and the system is in normal operation.
// NOTE: Used by jogging to limit travel within soft-limit volume.
void limits_direction_check(float* target) {
    ExecAlarm temp = limitsCheckDirection(target);
    if (temp != ExecAlarm::None && sys.state != State::Homing) {
        sys.soft_limit = true;
        // Force feed hold if cycle is active. All buffered blocks are guaranteed to be within
        // workspace volume so just come to a controlled stop so position is not lost. When complete
        // enter alarm mode.
        if (sys.state == State::Cycle) {
            sys_rt_exec_state.bit.feedHold = true;
            do {
                protocol_execute_realtime();
                if (sys.abort) {
                    return;
                }
            } while (sys.state != State::Idle);
        }
        grbl_msg_sendf(CLIENT_ALL, MsgLevel::Info, AlarmNames[temp]);
        sys_rt_exec_alarm = temp;     // Indicate soft limit critical event
        mc_reset();                   // Issue system reset and ensure spindle and coolant are shutdown.
        sys_rt_exec_alarm = temp;     // Indicate soft limit critical event
        protocol_execute_realtime();  // Execute to enter critical event loop and system abort
        return;
    }
}

// this is the task
void limitCheckTask(void* pvParameters) {
    while (true) {
        int  axis;
        char msg[10] = "";

        xQueueReceive(limit_sw_queue, &axis, portMAX_DELAY);  // block until receive queue
        if (sys_rt_exec_alarm != ExecAlarm::None || (sys.state == State::Alarm && axis != REMOVABLE_AXIS_LIMIT) || sys.state == State::Homing) {
            continue;
        }
        plan_block_t* currentBlock = plan_get_current_block();
        uint32_t      dirSnapshot  = packBlockDirectionSnapshot(currentBlock);

        AxisMask switch_state       = 0;
        int      debounce_counter   = 0;
        bool     debounce_confirmed = false;

        for (int debounce_idx = 0; debounce_idx < DEBOUNCE_PERIOD; debounce_idx++) {
            vTaskDelay(MAX(1, 1 / portTICK_PERIOD_MS));  // delay a while

            switch_state = limits_get_state();

            if (bit_istrue(switch_state, bit(axis))) {
                debounce_counter++;
            } else {
                debounce_counter--;
                if (debounce_counter < 0) {
                    debounce_counter = 0;  // Prevent negative counter
                }
            }

            if (debounce_counter >= DEBOUNCE_COUNT_TRIGGER) {
                debounce_confirmed = true;
                break;  // Exit loop if debounce threshold is reached
            }
        }
        if (!debounce_confirmed) {
            continue;  // Debounce period ended without reaching threshold
        }

        maskToString(switch_state, msg);
        if (rownd_verbose_enable->get()) {
            grbl_msg_sendf(CLIENT_SERIAL, MsgLevel::Info, "Switches: %s, axis: %c", msg, "XYZABC"[axis]);
        }
        if (bit_istrue(switch_state, bit(axis))) {
            xQueueReset(limit_sw_queue);  // discard bounce events queued during debounce
            if (bit_is_match(switch_state, bit(REMOVABLE_AXIS_LIMIT))) {
                if (rownd_param_experimental_atc_detection->get()) {
                    if (!atc_connected->get()) {
                        gc_state.Rownd_special = true;

                        // Note: Automatically switching to lathe mode would be ideal, but with the current setup,
                        // this causes display issues on the RPi side. To avoid that, we're removing the auto-switch.
                        // However, this may lead to user confusion, so we must warn users to switch to lathe mode
                        // manually before connecting the ATC.

                        // spindle_type->setEnumValue((int8_t)SpindleType::ASDA_CN1);
                        atc_connected->setBoolValue(true);  // auto detect?
                        gc_state.Rownd_special = false;
                        if (rownd_verbose_enable->get()) {
                            grbl_msg_sendf(CLIENT_SERIAL, MsgLevel::Info, "ATC connection detected: %s, %i", msg, atc_connected->get());
                        }
                        atc_connected->setBoolValue(true);  // auto detect?
                    } else {
                        if (currentBlock == NULL) {
                            gc_state.Rownd_special = true;
                            atc_connected->setBoolValue(false);  // auto detect?
                            gc_state.Rownd_special = false;
                            if (rownd_verbose_enable->get()) {
                                grbl_msg_sendf(CLIENT_SERIAL, MsgLevel::Info, "ATC connection removed: %s", msg);
                            }
                        } else {
                            if (rownd_verbose_enable->get()) {
                                grbl_msg_sendf(CLIENT_SERIAL, MsgLevel::Info, "ATC switch triggered during revolution (ignored as expected): %s", msg);
                            }
                        }
                        // ignore
                    }
                } else {
                    grbl_msg_sendf(CLIENT_ALL, MsgLevel::Info, "Switch test on ATC");
                }
            } else {
                grbl_msg_sendf(CLIENT_SERIAL, MsgLevel::Info, "Limit Switch State %s", msg);
                sys_rt_exec_alarm = ExecAlarm::HardLimit;  // Indicate hard limit critical event
                mc_reset();                                // Initiate system kill.
                sys_rt_exec_alarm = ExecAlarm::HardLimit;  // Indicate hard limit critical event
                if (saveLimitsTaskHandle != NULL) {
                    vTaskDelay(DEBOUNCE_COUNT_TRIGGER / portTICK_PERIOD_MS);  // delay a while
                    xTaskNotify(saveLimitsTaskHandle, dirSnapshot, eSetValueWithOverwrite);
                }
            }
        }
        static UBaseType_t uxHighWaterMark = 0;
#ifdef DEBUG_TASK_STACK
        reportTaskStackSize(uxHighWaterMark);
#endif
    }
}

float limitsMaxPosition(uint8_t axis) {
    float mpos = axis_settings[axis]->home_mpos->get() - homing_pulloff->get();

    return bitnum_istrue(homing_dir_mask->get(), axis) ? mpos + axis_settings[axis]->max_travel->get() : mpos;
}

float limitsMinPosition(uint8_t axis) {
    float mpos = axis_settings[axis]->home_mpos->get() - homing_pulloff->get();

    return bitnum_istrue(homing_dir_mask->get(), axis) ? mpos : mpos - axis_settings[axis]->max_travel->get();
}

// Checks and reports if target array exceeds machine travel limits.
// Return true if exceeding limits
// Set $<axis>/MaxTravel=0 to selectively remove an axis from soft limit checks
bool __attribute__((weak)) limitsCheckTravel(float* target) {
    uint8_t idx;
    auto    n_axis = number_axis->get();
    for (idx = 0; idx < n_axis; idx++) {
        float max_mpos, min_mpos;

        if ((target[idx] < limitsMinPosition(idx) || target[idx] > limitsMaxPosition(idx)) && axis_settings[idx]->max_travel->get() > 0) {
            return true;
        }
    }
    return false;
}

ExecAlarm __attribute__((weak)) limitsCheckDirection(float* target) {
    uint8_t  idx;
    auto     n_axis = number_axis->get();
    float*   mpos   = system_get_mpos();
    float    temp;
    float    move_limit    = homing_pulloff->get();
    uint32_t mask_negative = limit_axis_move_negative->get();
    uint32_t mask_positive = limit_axis_move_positive->get();
    for (idx = 0; idx < n_axis; idx++) {
        if (bitnum_istrue(mask_negative, idx) && bitnum_istrue(mask_positive, idx)) {
            if (!sys.abort && (sys.state == State::Idle)) {
                limit_axis_move_negative->setAxis(idx, false);
                limit_axis_move_positive->setAxis(idx, false);
                limit_axis_move_negative->saveValue();
                limit_axis_move_positive->saveValue();
            }
        }

        temp = target[idx] - mpos[idx];  // Check if movement in the negative direction is locked
        if (bitnum_istrue(mask_negative, idx)) {
            // If there is no movement, silently continue
            if (temp == 0) {
                // No movement, no alarm
            }
            // If the movement is in the negative direction, return alarm 11
            else if (temp < 0) {
                if (rownd_verbose_enable->get()) {
                    grbl_msg_sendf(CLIENT_ALL, MsgLevel::Info, "Negative Direction Block: axis %c, temp: %f", "XYZABC"[idx], temp);
                }
                report_limit_state();
                return ExecAlarm::DirectionBlock;
            }
            // If the movement is in the positive direction and exceeds the limit, remove the lock
            else if (temp > move_limit) {
                if (!sys.abort && (sys.state == State::Idle)) {
                    limit_axis_move_negative->setAxis(idx, false);
                    limit_axis_move_negative->saveValue();
                }
            }
            // If the movement is in the positive direction but does not exceed the limit, return alarm 12
            else {
                report_limit_state();
                return ExecAlarm::EscapeTooShort;
            }
        }

        // Check if movement in the positive direction is locked
        if (bitnum_istrue(mask_positive, idx)) {
            // If there is no movement, silently continue
            if (temp == 0) {
                // No movement, no alarm
            }
            // If the movement is in the positive direction, return alarm 11
            else if (temp > 0) {
                if (rownd_verbose_enable->get()) {
                    grbl_msg_sendf(CLIENT_ALL, MsgLevel::Info, "Positive Direction Block: axis %c, temp: %f", "XYZABC"[idx], temp);
                }
                report_limit_state();
                return ExecAlarm::DirectionBlock;
            }
            // If the movement is in the negative direction and exceeds the limit, remove the lock
            else if (temp < -move_limit) {
                if (!sys.abort && (sys.state == State::Idle)) {
                    limit_axis_move_positive->setAxis(idx, false);
                    limit_axis_move_positive->saveValue();
                }
            }
            // If the movement is in the negative direction but does not exceed the limit, return alarm 12
            else {
                report_limit_state();
                return ExecAlarm::EscapeTooShort;
            }
        }
    }
    return ExecAlarm::None;
}

bool limitsSwitchDefined(uint8_t axis, uint8_t gang_index) {
    return (limit_pins[axis][gang_index] != UNDEFINED_PIN);
}

bool __attribute__((weak)) user_defined_homing(uint8_t cycle_mask) {
    return false;
}

void limitsCheckSoft(float* target) {
    if (soft_limits->get()) {
        // NOTE: Block jog state. Jogging is a special case and soft limits are handled independently.
        if (sys.state != State::Jog && sys.state != State::Homing) {
            limits_soft_check(target);
        }
    }
}
