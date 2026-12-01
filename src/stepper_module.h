/**
 * @file
 * @brief The header-only file for the StepperModule class. This class moves the lick spout in front of the animal and
 * away from it with a stepper motor driven through a STEP/DIR driver (A4988, DRV8825, TMC2208/2209 in standalone mode,
 * or similar), using a limit switch to find the home (zero) position.
 *
 * @section stp_mod_dependencies Dependencies:
 * - Arduino.h for Arduino platform functions and macros and cross-compatibility with Arduino IDE (to an extent).
 * - digitalWriteFast.h for fast digital pin manipulation methods.
 * - module.h for the shared Module class API access (integrates the custom module into runtime flow).
 */

#ifndef AXMC_STEPPER_MODULE_H
#define AXMC_STEPPER_MODULE_H

#include <Arduino.h>
#include <digitalWriteFast.h>
#include <module.h>

/**
 * @brief Moves the lick spout between the 'in' (in reach of the animal) and 'out' (retracted) positions with a stepper
 * motor, and homes the motor against a limit switch.
 *
 * Positions are counted in motor steps (microsteps, if the driver is set to microstepping) from the home position. The
 * home switch sits at the retracted end of the travel, so positions grow as the spout moves toward the animal. The
 * module does not know where the motor is after power-up: it rejects 'in' and 'out' moves until the PC homes it.
 *
 * The module reports the start of each movement and, after the configured settle time, the arrival. The PC timestamps
 * both messages with the same clock as all other logged data. Movements do not block other modules, such as the lick
 * sensor.
 *
 * Wiring:
 * - The STEP, DIR, and EN driver inputs connect to kStepPin, kDirectionPin, and kEnablePin. EN is active-low, as on the
 *   A4988, DRV8825, and TMC2208/2209 boards.
 * - The limit switch connects between kHomePin and GND (the pin uses the internal pull-up). Wire the switch's
 *   normally-closed contact and set kNormallyClosedSwitch to true when possible: a broken switch wire then reads as
 *   'pressed', which stops the motor instead of driving it into the end of its travel.
 * - The motor is powered through the driver's VMOT input from a separate supply (usually 12-24 V) that shares ground
 *   with the Teensy. Never connect or disconnect the motor while the driver is powered.
 *
 * @tparam kStepPin the digital pin connected to the driver's STEP input.
 * @tparam kDirectionPin the digital pin connected to the driver's DIR input.
 * @tparam kEnablePin the digital pin connected to the driver's EN input (active-low).
 * @tparam kHomePin the digital pin connected to the home limit switch.
 * @tparam kNormallyClosedSwitch determines whether the switch is wired through its normally-closed contact (the pin
 * reads HIGH when the switch is pressed) or its normally-open contact (the pin reads LOW when the switch is pressed).
 */
template <
    const uint8_t kStepPin,
    const uint8_t kDirectionPin,
    const uint8_t kEnablePin,
    const uint8_t kHomePin,
    const bool kNormallyClosedSwitch = false>
class StepperModule final : public Module
{
        // Ensures that the pins do not interfere with the LED pin or with each other.
        static_assert(
            kStepPin != LED_BUILTIN && kDirectionPin != LED_BUILTIN && kEnablePin != LED_BUILTIN &&
                kHomePin != LED_BUILTIN,
            "The LED-connected pin is reserved for LED manipulation. Select different pins for the StepperModule "
            "instance."
        );
        static_assert(
            kStepPin != kDirectionPin && kStepPin != kEnablePin && kStepPin != kHomePin &&
                kDirectionPin != kEnablePin && kDirectionPin != kHomePin && kEnablePin != kHomePin,
            "The StepperModule STEP, DIR, EN, and home switch pins must all be different."
        );

    public:

        /// Assigns meaningful names to byte status-codes used to communicate module events to the PC. Note,
        /// this enumeration has to use codes 51 through 255 to avoid interfering with shared kCoreStatusCodes
        /// enumeration inherited from base Module class.
        enum class kCustomStatusCodes : uint8_t
        {
            kMovingIn   = 51,  ///< The motor started moving the spout in front of the animal.
            kMovingOut  = 52,  ///< The motor started retracting the spout.
            kIn         = 53,  ///< The spout reached the 'in' position (after the settle time).
            kOut        = 54,  ///< The spout reached the 'out' position (after the settle time).
            kHoming     = 55,  ///< The motor started looking for the home switch.
            kHomed      = 56,  ///< The motor found the home switch and set the home (zero) position.
            kHomeFailed = 57,  ///< The motor did not find the home switch within max_home_steps.
            kNotHomed   = 58,  ///< A move was requested before the motor was homed, so it was rejected.
            kSwitchHit  = 59,  ///< The home switch was pressed during a move, so the motor lost steps. Re-home.
        };

        /// Assigns meaningful names to module command byte-codes.
        enum class kModuleCommands : uint8_t
        {
            kMoveIn  = 1,  ///< Moves the spout in front of the animal.
            kMoveOut = 2,  ///< Retracts the spout.
            kHome    = 3,  ///< Finds the home switch, sets the home position, then retracts the spout.
        };

        /// Initializes the class by subclassing the base Module class.
        StepperModule(
            const uint8_t module_type,
            const uint8_t module_id,
            Communication& communication
        ) :
            Module(module_type, module_id, communication)
        {}

        /// Overwrites the custom_parameters structure memory with the data extracted from the Communication
        /// reception buffer.
        bool SetCustomParameters() override
        {
            return ExtractParameters(_custom_parameters);
        }

        /// Resolves and executes the currently active command.
        bool RunActiveCommand() override
        {
            switch (static_cast<kModuleCommands>(get_active_command()))
            {
                case kModuleCommands::kMoveIn: Move(_custom_parameters.in_position, true); return true;
                case kModuleCommands::kMoveOut: Move(_custom_parameters.out_position, false); return true;
                case kModuleCommands::kHome: Home(); return true;
                default: return false;
            }
        }

        /// Sets up module hardware parameters. If the motor is homed, retracts the spout to the 'out' position.
        bool SetupModule() override
        {
            // Unlike other modules, keeps the parameters received from the PC instead of resetting them to defaults,
            // and keeps the home position. The kernel re-runs this method at the end of each session, so this
            // retracts the spout even if the session ended mid-trial or crashed. This is the one blocking movement of
            // the module; it ends early if the home switch is pressed.
            pinModeFast(kStepPin, OUTPUT);
            pinModeFast(kDirectionPin, OUTPUT);
            pinModeFast(kEnablePin, OUTPUT);
            pinMode(kHomePin, INPUT_PULLUP);
            digitalWriteFast(kStepPin, LOW);

            if (_homed && _position != static_cast<int32_t>(_custom_parameters.out_position))
            {
                EnableDriver(true);
                StartMove(static_cast<int32_t>(_custom_parameters.out_position));
                while (!StepTowardTarget());
                if (_homed) SendData(static_cast<uint8_t>(kCustomStatusCodes::kOut));
            }

            // Keeps the motor energized to hold the spout in place, unless the PC asked to release it when idle.
            EnableDriver(_homed && _custom_parameters.release_when_idle == 0);

            return true;
        }

        ~StepperModule() override = default;

    private:
        /// Stores the instance's addressable runtime parameters.
        struct CustomRuntimeParameters
        {
                uint32_t in_position       = 0;       ///< The steps from home that put the spout in reach.
                uint32_t out_position      = 0;       ///< The steps from home that retract the spout.
                uint32_t max_speed         = 1000;    ///< The top speed of 'in' and 'out' moves, in steps per second.
                uint32_t acceleration      = 4000;    ///< The acceleration of 'in' and 'out' moves, in steps/s^2.
                uint32_t home_speed        = 400;     ///< The constant speed used for homing, in steps per second.
                uint32_t home_backoff      = 50;      ///< The steps to back off the switch to set the home position.
                uint32_t max_home_steps    = 20000;   ///< The steps toward the switch after which homing fails.
                uint32_t settle_time       = 100000;  ///< The time, in microseconds, to wait after the last step.
                uint8_t invert_direction   = 0;       ///< Non-zero swaps the DIR level (if the motor moves backward).
                uint8_t release_when_idle  = 0;       ///< Non-zero de-energizes the motor between moves.
        } PACKED_STRUCT _custom_parameters;

        /// The duration, in microseconds, of the STEP pulse. The A4988 needs 1 us and the DRV8825 1.9 us.
        static constexpr uint32_t kPulseWidth = 3;

        /// The time, in microseconds, to wait after changing DIR or enabling the driver before the first step.
        static constexpr uint32_t kDirectionSetupTime = 5;

        /// Determines whether the motor has been homed since power-up.
        bool _homed = false;

        /// The current position, in steps from home. Only meaningful while _homed is true.
        int32_t _position = 0;

        /// The target position of the current move, in steps from home.
        int32_t _target = 0;

        /// The total number of steps in the current move.
        uint32_t _move_length = 0;

        /// The number of steps already taken in the current move.
        uint32_t _steps_taken = 0;

        /// Determines whether the current move goes toward the home switch.
        bool _toward_home = false;

        /// The time, in microseconds, to wait before the next step.
        uint32_t _step_interval = 0;

        /// Measures the time since the last step.
        elapsedMicros _step_timer;

        /// Returns true if the home switch is pressed.
        [[nodiscard]]
        static bool SwitchPressed()
        {
            return digitalReadFast(kHomePin) == (kNormallyClosedSwitch ? HIGH : LOW);
        }

        /// Energizes (true) or releases (false) the motor. The EN input is active-low.
        static void EnableDriver(const bool enabled)
        {
            digitalWriteFast(kEnablePin, enabled ? LOW : HIGH);
        }

        /// Sets the DIR pin for a move toward (true) or away from (false) the home switch.
        void SetDirection(const bool toward_home)
        {
            _toward_home       = toward_home;
            const bool level   = toward_home != (_custom_parameters.invert_direction != 0);
            digitalWriteFast(kDirectionPin, level ? HIGH : LOW);
            delayMicroseconds(kDirectionSetupTime);
        }

        /// Sends one STEP pulse and updates the position.
        void Pulse()
        {
            digitalWriteFast(kStepPin, HIGH);
            delayMicroseconds(kPulseWidth);
            digitalWriteFast(kStepPin, LOW);
            _position += _toward_home ? -1 : 1;
            _steps_taken++;
            _step_timer = 0;
        }

        /// Returns the step interval, in microseconds, for the given speed in steps per second.
        static uint32_t IntervalForSpeed(const float speed)
        {
            return static_cast<uint32_t>(1000000.0F / max(speed, 1.0F));
        }

        /// Computes the interval before the next step of an accelerated move. The speed ramps up over the first part of
        /// the move and down over the last part, so the motor does not stall or skip steps at the start and end.
        uint32_t RampInterval() const
        {
            const uint32_t steps_left   = _move_length - _steps_taken;
            const uint32_t ramp_steps   = min(_steps_taken, steps_left - 1) + 1;
            const float ramp_speed      = sqrtf(2.0F * static_cast<float>(_custom_parameters.acceleration) * ramp_steps);
            const float speed           = min(ramp_speed, static_cast<float>(_custom_parameters.max_speed));
            return IntervalForSpeed(speed);
        }

        /// Prepares an accelerated move to the target position.
        void StartMove(const int32_t target)
        {
            _target      = target;
            _move_length = static_cast<uint32_t>(abs(target - _position));
            _steps_taken = 0;
            SetDirection(target < _position);
            _step_interval = _move_length > 0 ? RampInterval() : 0;
            _step_timer    = 0;
        }

        /// Takes the next step of the current move if it is due. Returns true once the move has ended. A move toward
        /// home ends early if the home switch is pressed, which means the motor lost steps; the module then reports
        /// kSwitchHit and marks itself as not homed.
        bool StepTowardTarget()
        {
            if (_toward_home && SwitchPressed())
            {
                _homed = false;
                SendData(static_cast<uint8_t>(kCustomStatusCodes::kSwitchHit));
                return true;
            }
            if (_position == _target) return true;
            if (_step_timer < _step_interval) return false;

            Pulse();
            if (_position == _target) return true;
            _step_interval = RampInterval();
            return false;
        }

        /// Moves the spout to the target position with acceleration, then waits for the settle time before reporting
        /// the arrival.
        void Move(const uint32_t target_position, const bool moving_in)
        {
            switch (get_command_stage())
            {
                // Rejects the move if the motor has not been homed, as its position is unknown. Otherwise, reports the
                // start of the movement.
                case 1:
                    if (!_homed)
                    {
                        SendData(static_cast<uint8_t>(kCustomStatusCodes::kNotHomed));
                        AbortCommand();
                        return;
                    }
                    EnableDriver(true);
                    StartMove(static_cast<int32_t>(target_position));
                    SendData(
                        static_cast<uint8_t>(
                            moving_in ? kCustomStatusCodes::kMovingIn : kCustomStatusCodes::kMovingOut
                        )
                    );
                    AdvanceCommandStage();
                    return;

                // Steps toward the target position.
                case 2:
                    if (!StepTowardTarget()) return;
                    if (!_homed)
                    {
                        AbortCommand();  // The home switch was hit; kSwitchHit has been reported.
                        return;
                    }
                    AdvanceCommandStage();
                    return;

                // Waits for the spout to settle and reports the arrival.
                case 3:
                    if (!WaitForMicros(_custom_parameters.settle_time)) return;
                    if (_custom_parameters.release_when_idle != 0) EnableDriver(false);
                    SendData(static_cast<uint8_t>(moving_in ? kCustomStatusCodes::kIn : kCustomStatusCodes::kOut));
                    CompleteCommand();
                    return;

                default: AbortCommand();
            }
        }

        /// Drives the motor toward the home switch at home_speed until the switch is pressed, backs off by
        /// home_backoff steps, and sets that position as home (0). Then retracts the spout to the 'out' position.
        void Home()
        {
            switch (get_command_stage())
            {
                // Starts the search for the switch. If the switch is already pressed, goes straight to backing off.
                case 1:
                    SendData(static_cast<uint8_t>(kCustomStatusCodes::kHoming));
                    _homed = false;
                    EnableDriver(true);
                    _position      = 0;
                    _steps_taken   = 0;
                    _step_interval = IntervalForSpeed(static_cast<float>(_custom_parameters.home_speed));
                    SetDirection(true);
                    _step_timer = 0;
                    AdvanceCommandStage();
                    return;

                // Steps toward the switch until it is pressed.
                case 2:
                    if (SwitchPressed())
                    {
                        _steps_taken = 0;
                        SetDirection(false);
                        _step_timer = 0;
                        AdvanceCommandStage();
                        return;
                    }
                    if (_steps_taken >= _custom_parameters.max_home_steps)
                    {
                        if (_custom_parameters.release_when_idle != 0) EnableDriver(false);
                        SendData(static_cast<uint8_t>(kCustomStatusCodes::kHomeFailed));
                        AbortCommand();
                        return;
                    }
                    if (_step_timer >= _step_interval) Pulse();
                    return;

                // Backs off the switch and sets the home position. If the switch is still pressed after backing off,
                // homing fails, as the switch or its wiring is faulty.
                case 3:
                    if (_steps_taken < _custom_parameters.home_backoff)
                    {
                        if (_step_timer >= _step_interval) Pulse();
                        return;
                    }
                    if (SwitchPressed())
                    {
                        if (_custom_parameters.release_when_idle != 0) EnableDriver(false);
                        SendData(static_cast<uint8_t>(kCustomStatusCodes::kHomeFailed));
                        AbortCommand();
                        return;
                    }
                    _position = 0;
                    _homed    = true;
                    SendData(static_cast<uint8_t>(kCustomStatusCodes::kHomed));
                    StartMove(static_cast<int32_t>(_custom_parameters.out_position));
                    SendData(static_cast<uint8_t>(kCustomStatusCodes::kMovingOut));
                    AdvanceCommandStage();
                    return;

                // Retracts the spout to the 'out' position.
                case 4:
                    if (!StepTowardTarget()) return;
                    if (!_homed)
                    {
                        AbortCommand();
                        return;
                    }
                    AdvanceCommandStage();
                    return;

                // Waits for the spout to settle and reports the arrival.
                case 5:
                    if (!WaitForMicros(_custom_parameters.settle_time)) return;
                    if (_custom_parameters.release_when_idle != 0) EnableDriver(false);
                    SendData(static_cast<uint8_t>(kCustomStatusCodes::kOut));
                    CompleteCommand();
                    return;

                default: AbortCommand();
            }
        }
};

#endif  //AXMC_STEPPER_MODULE_H
