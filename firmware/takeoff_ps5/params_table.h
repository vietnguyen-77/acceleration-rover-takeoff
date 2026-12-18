// every live tunable setting
// PARAM ( name, default, min, max, description)

// Defaults set for a weak 5 V supply (servos + ESP32 share it): gentle arm, wheels
// stop while an arm joint moves, soft motor start, short brake.

// drive: speed and feel
PARAM(max_speed,     1.00f,  0.10f,  1.00f, "Top speed, normal mode")
PARAM(turn_rate,     0.60f,  0.05f,  1.00f, "Turn strength, normal mode")
PARAM(acc_drive,     0.15f,  0.05f,  1.00f, "Top speed, accuracy mode (Triangle): slow crawl")
PARAM(acc_steer,     0.20f,  0.05f,  1.00f, "Turn strength, accuracy mode")
PARAM(steer_expo,    0.50f,  0.00f,  1.00f, "Steering softness near centre (0 = linear)")
PARAM(throttle_expo, 0.20f,  0.00f,  1.00f, "Throttle softness near centre (0 = linear)")
PARAM(hs_turn,       0.50f,  0.10f,  1.00f, "Turn strength left at full speed (1 = no reduction)")

// drive: ramps and braking
PARAM(accel,         1.50f,  0.50f, 20.00f, "Speed-up rate (full scale per second)")
PARAM(decel,         6.00f,  0.50f, 40.00f, "Slow-down rate (full scale per second)")
PARAM(turn_accel,    4.00f,  0.50f, 20.00f, "Turn build-up rate")
PARAM(turn_decel,   12.00f,  0.50f, 40.00f, "Turn stop rate (high = no overshoot)")
PARAM(brake_ms,     60.00f,  0.00f,500.00f, "Active brake after letting go, ms (0 = coast)")
PARAM(brake_min,     0.15f,  0.00f,  1.00f, "Only brake if a wheel was above this")

// drive: motor calibration
PARAM(min_duty,    150.00f,  0.00f,255.00f, "Smallest PWM that moves the rover (deadband)")
PARAM(acc_min_duty,120.00f,  0.00f,255.00f, "Smallest PWM in accuracy mode (lower = slower crawl)")
PARAM(acc_kick_ms, 100.00f,  0.00f,400.00f, "Accuracy mode: each start gets min_duty this long, ms (breaks the wheels free)")
PARAM(max_duty,    255.00f,  0.00f,255.00f, "PWM at full stick")
PARAM(trim,          0.00f, -0.30f,  0.30f, "Straight-line trim: + slows left, - slows right")
PARAM(invert_left,   0.00f,  0.00f,  1.00f, "1 = left side spins backward")
PARAM(invert_right,  0.00f,  0.00f,  1.00f, "1 = right side spins backward")
PARAM(swap_sides,    0.00f,  0.00f,  1.00f, "1 = left and right are swapped")

// safety
PARAM(servo_cap,     0.00f,  0.00f,  1.00f, "Max wheel speed while an arm joint moves")
PARAM(timeout_ms,  1000.00f,100.00f,2000.00f,"Stop if the controller goes quiet this long")
PARAM(deadzone,     55.00f,  0.00f,200.00f, "Stick deadzone (raw units out of 512)")

// arm speed and directions
PARAM(base_speed,   40.00f,  5.00f,300.00f, "Base rotation speed, deg/s")
PARAM(elbow_speed,  40.00f,  5.00f,300.00f, "Elbow speed, deg/s")
PARAM(claw_speed,   60.00f,  5.00f,300.00f, "Claw speed, deg/s")
PARAM(arm_acc,       0.40f,  0.10f,  1.00f, "Arm speed factor in accuracy mode")
PARAM(arm_ramp,      0.40f,  0.00f,  1.50f, "Arm gradual start: seconds to full speed (base/elbow: at least BIG_SERVO_RAMP_S)")
PARAM(invert_base,   0.00f,  0.00f,  1.00f, "1 = stick right turns the base the wrong way")
PARAM(invert_elbow,  0.00f,  0.00f,  1.00f, "1 = stick up moves the elbow the wrong way")

// arm limits and degrees
PARAM(base_min,     10.00f,  0.00f,180.00f, "Base soft limit, low")
PARAM(base_max,    170.00f,  0.00f,180.00f, "Base soft limit, high")
PARAM(elbow_min,    20.00f,  0.00f,180.00f, "Elbow soft limit, low")
PARAM(elbow_max,   160.00f,  0.00f,180.00f, "Elbow soft limit, high")
PARAM(claw_open,   150.00f,  0.00f,180.00f, "Claw fully open")
PARAM(claw_closed,  30.00f,  0.00f,180.00f, "Claw just gripping a block (never past it)")

// arm presets
PARAM(stow_base,    90.00f,  0.00f,180.00f, "Stow pose: base (D-pad left)")
PARAM(stow_elbow,   90.00f,  0.00f,180.00f, "Stow pose: elbow (D-pad left)")
PARAM(grab_elbow,   40.00f,  0.00f,180.00f, "Grab pose: elbow down (D-pad down)")
PARAM(lift_elbow,  120.00f,  0.00f,180.00f, "Lift pose: clears the 1-inch wall (D-pad up)")
