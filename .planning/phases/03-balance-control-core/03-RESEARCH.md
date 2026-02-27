# Phase 3: Balance Control Core - Research

**Researched:** 2026-03-01
**Domain:** STM32 embedded balance PID controller — codebase archaeology
**Confidence:** HIGH (all findings come from reading the actual source code)

---

## Summary

Phase 3 adds a balance PID controller (`balance_controller.c`) that reads `IMU_GetTiltDeg()` at
250 Hz, computes a speed setpoint from the tilt error, and drives both motors via the existing
`Speed_SetTarget()` / `Speed_Tick()` path. The `ControlMode` enum lives in `main.c` (not a
separate header), so a new `MODE_BALANCE` value must be added there. The balance state machine
(IDLE → ARMING → BALANCING → FALLEN) is best implemented as a module-internal enum inside
`balance_controller.c`, with `main.c` holding only the single top-level `g_mode = MODE_BALANCE`
flag.

The motor deadzone constant (`MOTOR_DEADZONE_PWM = 430`) is defined in `board_config.h` but is
**not enforced** anywhere in `Motor_SetOutput()` — the motor driver sends whatever PWM the PID
produces without a deadzone gap. This has an important implication for balance: small corrections
below ~430 permille will go through to the hardware (they will just produce very little torque),
so explicit deadzone bypass is not needed but should be noted for tuning.

The existing `PIDController` struct and `PID_Update()` function are fully reusable for the
balance outer loop. The balance PID output becomes a speed setpoint in counts/second, passed to
`Speed_SetTarget()`. The inner speed PI loop runs independently. No new PID struct is needed.

**Primary recommendation:** Build `balance_controller.c` as a self-contained module that calls
only `IMU_GetTiltDeg()`, `Speed_SetTarget()`, and `Speed_Stop()`. Integration into `main.c` is
a surgical addition: add `MODE_BALANCE` to the enum, add a `Balance_Tick()` call in the 250 Hz
block guarded by that mode, add BAL UART commands, and add a BAL telemetry frame.

---

## Standard Stack

There are no external libraries involved — this is entirely embedded C within the existing STM32
firmware. All infrastructure needed already exists.

### Existing Infrastructure (reuse directly)

| Component | File | API to Use | Notes |
|-----------|------|------------|-------|
| PID struct | `pid_controller.h` | `PID_Init`, `PID_Update`, `PID_Reset`, `PID_SetGains` | Reuse as-is for balance outer loop |
| Tilt angle | `imu_filter.h` | `IMU_GetTiltDeg()` returns float degrees | Already updated at 250 Hz before controller tick |
| Speed inner loop | `speed_controller.h` | `Speed_SetTarget(sc, cps)`, `Speed_Stop(sc)`, `Speed_Tick(sc, dt)` | Balance drives this; mode must be MODE_SPEED |
| Motor direct stop | `motor_driver.h` | `Motor_Stop(drv)`, `Motor_EmergencyStop(drv)` | Fall detection uses Motor_Stop or Speed_Stop |
| UART output | `uart_protocol.h` | `UART_Send`, `UART_Sendf` | Command responses and telemetry |
| Telemetry | `telemetry.h` | `Telemetry_IsStreaming()`, emit custom "BAL," frame | Custom frame, not TelemetryFrame struct |
| Control mode enum | `main.c` (lines 29-36) | Add `MODE_BALANCE` to the static enum | Enum is local to main.c |

### New Files to Create

| File | Purpose |
|------|---------|
| `firmware/Core/Inc/balance_controller.h` | Public API: init, tick, start, stop, fall detect, trim, gains, state query |
| `firmware/Core/Src/balance_controller.c` | Balance state machine + outer PID |

---

## Architecture Patterns

### Existing Control Mode Enum (in main.c, lines 29-36)

```c
// Source: firmware/Core/Src/main.c lines 29-36
typedef enum {
    MODE_IDLE = 0,
    MODE_SPEED,
    MODE_POSITION,
    MODE_OPEN_LOOP
} ControlMode;

static ControlMode g_mode[NUM_MOTORS] = { MODE_IDLE, MODE_IDLE };
```

**How to extend:** Add `MODE_BALANCE` to this enum. Balance mode is global (both motors), so
only one flag is needed conceptually. However, since `g_mode` is per-motor, both motors should
be set to `MODE_BALANCE` when balance is active. This prevents the per-motor speed/position
ticks from firing (they check `g_mode[i]`).

```c
typedef enum {
    MODE_IDLE = 0,
    MODE_SPEED,
    MODE_POSITION,
    MODE_OPEN_LOOP,
    MODE_BALANCE       /* Phase 3: balance controller owns both motors */
} ControlMode;
```

### Balance Controller Internal State Machine

The roadmap specifies IDLE → ARMING → BALANCING → FALLEN. This internal state should live
inside `balance_controller.c`, not `main.c`. `main.c` only knows `MODE_BALANCE` vs not.

```c
// Inside balance_controller.c
typedef enum {
    BAL_IDLE = 0,
    BAL_ARMING,
    BAL_BALANCING,
    BAL_FALLEN
} BalanceState;
```

**ARMING state purpose:** Wait N ticks (e.g., 50 ticks = 200 ms at 250 Hz) for tilt to be
within ±X degrees of setpoint before engaging motors. This prevents the robot spinning on the
floor if `BAL START` is issued while flat.

**FALLEN transition:** When `|tilt - setpoint| > 35°`, immediately call `Speed_Stop()` on both
motors and transition to BAL_FALLEN. Report via UART.

**Recommended entry guard for ARMING:** tilt must be within ±15° of setpoint for 50 consecutive
ticks before transitioning to BALANCING.

### Balance PID Output Mapping

The balance PID output is a **speed setpoint in CPS** for both motors.

```c
// Inside Balance_Tick()
float tilt_error = g_setpoint_deg - IMU_GetTiltDeg();  /* negative when leaning forward */
float speed_cmd  = PID_Update(&g_bal_pid, tilt_error, dt);

/* Both motors must push the SAME physical direction.
 * Motor 1 CW = positive CPS. Motor 2 CCW = positive CPS (mirrored).
 * "Forward" for the vehicle = positive speed on both motors.
 * If tilt_error is positive (leaning backward), robot must drive backward (negative speed)
 * to bring CM over wheels. If leaning forward, drive forward (positive speed).
 *
 * Convention verified in Phase 1 (01-02): positive PWM -> M1 CW, M2 CCW = vehicle forward.
 * Speed_SetTarget with positive CPS drives forward on both motors. */
Speed_SetTarget(&g_speed[0], speed_cmd);
Speed_SetTarget(&g_speed[1], speed_cmd);
```

**Sign convention confirmation:** Motor 1 positive = CW. Motor 2 positive = CCW. When mounted
on the same axle, both positive = vehicle moves forward. So the balance PID output sign is
**the same for both motors** — no negation needed.

The balance PID error sign: if robot leans forward (positive tilt), wheels need to chase the
lean forward (positive speed). So: `error = tilt - setpoint`. A positive error (leaning
forward) produces positive speed (drive forward). This is **negative feedback** — the standard
PID sign convention works correctly without sign flips.

However: the physical trim (setpoint) is not 0.0° — it's the angle at which the robot is
balanced. This must be tuned empirically. Default initial value: 0.0°.

### Integration Point in main.c 250 Hz Block

Current 250 Hz block structure (from actual code):

```c
if ((now - last_control_ms) >= CONTROL_LOOP_MS) {
    float dt = (float)(now - last_control_ms) / 1000.0f;
    last_control_ms = now;

    IMU_Filter_Update(dt);            /* << tilt updated here (already placed by Phase 2) */

    if (g_sync.mode != SYNC_INACTIVE) {
        Sync_Tick(&g_sync, dt);       /* sync modifies speed targets */
    }

    for (int i = 0; i < NUM_MOTORS; i++) {
        if (g_mode[i] == MODE_SPEED) {
            Speed_Tick(&g_speed[i], dt);
        } else if (g_mode[i] == MODE_POSITION) {
            Position_Tick(&g_position[i], dt);
            ...
        }
        Safety_Tick(...);
        /* fault handling */
    }
}
```

**Insertion point for balance:** After `IMU_Filter_Update(dt)` and BEFORE the per-motor loop.
Balance_Tick() calls Speed_SetTarget() internally, so the speed tick that follows in the loop
will pick up the new targets immediately.

```c
IMU_Filter_Update(dt);

/* Balance controller (Phase 3): sets speed targets for both motors */
if (g_mode[0] == MODE_BALANCE) {
    Balance_Tick(&g_balance, dt);
}

/* Sync + per-motor speed/position ticks follow */
```

**Mode exclusion:** When `g_mode[0] == MODE_BALANCE`, both motors are set to MODE_BALANCE. The
existing per-motor loop checks `g_mode[i] == MODE_SPEED` and `g_mode[i] == MODE_POSITION` —
neither will fire in balance mode. Balance_Tick() manages Speed_SetTarget/Speed_Tick directly.
Position controller is automatically excluded.

**Critical:** Balance_Tick() must call `Speed_Tick()` for both motors itself (since g_mode is
MODE_BALANCE, not MODE_SPEED, the outer loop won't call Speed_Tick). Alternatively, after
Balance_Tick() sets targets, the outer loop can be extended to handle MODE_BALANCE by calling
Speed_Tick. The cleanest pattern (matching sync controller precedent) is for Balance_Tick() to
call Speed_Tick internally for both motors.

### Recommended balance_controller.h API

```c
// Source: designed based on speed_controller.h and sync_controller.h patterns

typedef struct {
    PIDController pid;
    SpeedController *speed[NUM_MOTORS];
    BalanceState state;          /* internal state machine */
    float setpoint_deg;          /* trim angle, default 0.0 */
    uint16_t arming_ticks;       /* counter for arming gate */
    uint8_t active;
} BalanceController;

void  Balance_Init(BalanceController *bc, SpeedController *speed0, SpeedController *speed1);
void  Balance_Start(BalanceController *bc);
void  Balance_Stop(BalanceController *bc);
void  Balance_Tick(BalanceController *bc, float dt);
void  Balance_SetTrim(BalanceController *bc, float setpoint_deg);
void  Balance_SetGains(BalanceController *bc, float kp, float ki, float kd);
BalanceState Balance_GetState(const BalanceController *bc);
float Balance_GetSetpoint(const BalanceController *bc);
```

### Recommended Project Structure Addition

```
firmware/Core/
├── Inc/
│   ├── balance_controller.h    (new)
│   └── ... (existing)
├── Src/
│   ├── balance_controller.c    (new)
│   └── main.c                  (modified: MODE_BALANCE, Balance_Tick call, BAL commands)
```

### Anti-Patterns to Avoid

- **Calling Motor_SetOutput() directly from balance_controller.c:** The design decision is that
  balance calls Speed_SetTarget() only, preserving the PI integral state in the speed loop.
  Direct PWM output bypasses the speed PI and removes the smoothing benefit of the inner loop.

- **Fighting the safety monitor:** Safety_Tick() fires on stall and windup. In balance mode,
  the motors will oscillate through near-zero speed constantly (that's normal). The stall
  detector triggers if `|pwm| > 100` and `|speed_cps| < 5.0` for 3 seconds. This WILL fire
  during normal balancing if the robot is well-balanced (standing still = near-zero speed).
  The safety monitor must be notified differently in balance mode — see Pitfalls section.

- **Forgetting Speed_Stop() flush on mode exit:** Speed_Stop() calls PID_Reset(), which clears
  the integral. When balance mode exits (fall or stop), both Speed_Stop() calls must be issued
  to prevent residual integral from causing a jerk when re-entering.

- **Using MODE_BALANCE for only one motor:** Both motors must enter MODE_BALANCE simultaneously.
  Setting one to MODE_BALANCE and one to MODE_SPEED will cause the speed controller to fight
  the balance controller.

---

## Don't Hand-Roll

| Problem | Don't Build | Use Instead | Why |
|---------|-------------|-------------|-----|
| Balance PID computation | Custom PD loop | `PIDController` + `PID_Update()` | Anti-windup, derivative, output clamping all handled |
| Speed setpoint delivery | Direct `Motor_SetOutput()` | `Speed_SetTarget()` → `Speed_Tick()` | Pre-decided: preserves PI integral state |
| UART frame formatting | Custom integer serializer | `UART_Sendf()` | Already handles vsnprintf, 256-byte tx buffer |
| Tilt angle | Any other filter | `IMU_GetTiltDeg()` | Phase 2 completed and validated this |
| Motor direction logic | Per-motor sign logic | Same positive CPS to both | Convention: positive CPS = vehicle forward for both motors |

---

## Common Pitfalls

### Pitfall 1: Safety Stall Detection Trips During Balancing

**What goes wrong:** `Safety_Tick()` declares `FAULT_ENCODER_STALL` when `|pwm| > 100` and
`|speed_cps| < 5.0` for 3 seconds (`SAFETY_STALL_TIMEOUT_MS = 3000`). A well-balanced robot
stands still — speed near 0, but PWM may be non-zero. After 3 seconds, the safety monitor kills
the motor, the robot falls.

**Why it happens:** Stall detection is designed for position control where stuck = fault. For
balance, near-zero speed with active PWM is the normal operating condition.

**How to avoid:** In `main.c`, bypass the stall check in the Safety_Tick call when
`g_mode[0] == MODE_BALANCE`. The simplest approach: pass `pwm = 0` to Safety_Tick (making it
ignore stall), or pass the speed controller's `integral` as zero so the windup check also
relaxes. Alternatively, disable `stall_detect_active` by ensuring the speed signal looks valid.

**Best approach:** In the per-motor safety tick call inside the 250Hz loop, pass `pwm_val = 0`
when `g_mode[i] == MODE_BALANCE`. This disables stall detection (stall check requires
`|pwm| > 100`). The windup guard still protects against runaway integral buildup.

**Warning signs:** Robot falls after exactly 3 seconds of standing. UART shows
`ERR FAULT 1 motor=1` or similar.

### Pitfall 2: Command Timeout Fires During Extended Balancing

**What goes wrong:** `FAULT_CMD_TIMEOUT` fires after 10 seconds (`SAFETY_CMD_TIMEOUT_MS =
10000`) if the motor is driven but no new UART command is received. The BAL START command only
sends one command, then balance mode runs indefinitely.

**Why it happens:** The safety timeout was designed to stop motors if the host disappears. In
balance mode, autonomous operation is intended.

**How to avoid:** Call `Safety_NotifyCommand(&g_safety[i], now)` each tick while in balance
mode, or bypass the cmd timeout check (like stall: pass zero PWM to Safety_Tick). The simpler
fix is to call `Safety_NotifyCommand` once per 250Hz tick when MODE_BALANCE is active.

**Warning signs:** Robot falls after exactly 10 seconds. Log shows `ERR FAULT`.

### Pitfall 3: Position Controller Fights Balance Controller

**What goes wrong:** If `g_mode[i] == MODE_POSITION` while balance is active,
`Position_Tick()` will call `Speed_SetTarget()` with its own target, fighting the balance PID.

**How to avoid:** When entering balance mode, set `g_mode[0] = g_mode[1] = MODE_BALANCE` and
call `Position_Stop()` on both motors. The per-motor dispatch loop checks `g_mode[i]` before
calling any tick, so MODE_BALANCE is sufficient to exclude both speed and position ticks.

**Warning signs:** Robot oscillates wildly or drives to a wall.

### Pitfall 4: Speed_Tick Not Called in Balance Mode

**What goes wrong:** `Speed_Tick()` is only called in the per-motor loop when
`g_mode[i] == MODE_SPEED`. If `g_mode[i] == MODE_BALANCE`, Speed_Tick is skipped — the speed
controller `active` flag is set by Speed_SetTarget, but without Tick being called, the motor
gets no PWM output.

**How to avoid:** `Balance_Tick()` must call `Speed_Tick(&sc[0], dt)` and `Speed_Tick(&sc[1],
dt)` internally, after setting the targets. This mirrors how `Position_Tick()` calls
`Speed_Tick()` internally (see `position_controller.c` line 78).

**Warning signs:** Balance command is accepted, state transitions to BALANCING, but motors do
nothing.

### Pitfall 5: dt Spike at Mode Transition

**What goes wrong:** `dt = (now - last_control_ms) / 1000.0` uses wall clock. If a UART
command takes time to process before the first balance tick, `dt` can be large (tens of ms),
causing a huge derivative spike and motor jerk.

**How to avoid:** `Balance_Init()` or `Balance_Start()` should reset the PID
(`PID_Reset(&bc->pid)`) before the first tick. PID_Reset() sets `prev_error = 0` and
`integral = 0`, so the derivative term on the first tick is 0 regardless of dt.

**Warning signs:** Robot jerks violently when BAL START is issued.

### Pitfall 6: Sync Controller Interfering

**What goes wrong:** The sync controller modifies `Speed_SetTarget()` on both motors in
`Sync_Tick()`. If sync is active when balance starts, sync will overwrite the balance targets.

**How to avoid:** When entering balance mode via BAL START, call `Sync_Stop()` and set
`g_sync.mode = SYNC_INACTIVE`. The sync tick is guarded by `g_sync.mode != SYNC_INACTIVE`, so
this is sufficient.

**Warning signs:** Balance output is ignored; motors track sync targets instead.

---

## Code Examples

### PID Init for Balance Outer Loop

```c
// Source: pid_controller.h / speed_controller.c pattern
// Balance PID output = speed command in CPS
// Output limits: ±MOTOR_MAX_SPEED_CPS = ±(251 * 2231 / 60) ≈ ±9332 CPS
// Start with small limits during tuning, e.g. ±500 CPS

#define BALANCE_KP_DEFAULT      8.0f
#define BALANCE_KI_DEFAULT      0.0f
#define BALANCE_KD_DEFAULT      1.0f
#define BALANCE_OUTPUT_LIMIT    500.0f   /* Start conservative; expand after Kp/Kd tuned */
#define BALANCE_INTEGRAL_LIMIT  100.0f   /* Small Ki → small integral limit */
#define BALANCE_FALL_THRESHOLD  35.0f    /* Degrees from setpoint → cut motors */
#define BALANCE_ARMING_TICKS    50U      /* 50 * 4ms = 200ms of "upright" before engaging */
#define BALANCE_ARMING_GATE_DEG 15.0f   /* Must be within 15° of setpoint to enter BALANCING */

void Balance_Init(BalanceController *bc, SpeedController *s0, SpeedController *s1)
{
    bc->speed[0]     = s0;
    bc->speed[1]     = s1;
    bc->state        = BAL_IDLE;
    bc->setpoint_deg = 0.0f;
    bc->arming_ticks = 0;
    bc->active       = 0;

    PID_Init(&bc->pid,
             BALANCE_KP_DEFAULT, BALANCE_KI_DEFAULT, BALANCE_KD_DEFAULT,
             -BALANCE_OUTPUT_LIMIT, BALANCE_OUTPUT_LIMIT,
             BALANCE_INTEGRAL_LIMIT);
}
```

### Balance_Tick() Core Pattern

```c
// Source: adapted from position_controller.c and speed_controller.c patterns
void Balance_Tick(BalanceController *bc, float dt)
{
    float tilt     = IMU_GetTiltDeg();
    float tilt_err = tilt - bc->setpoint_deg;   /* positive = leaning forward */
    float speed_cmd;

    switch (bc->state) {
        case BAL_IDLE:
            return;

        case BAL_ARMING:
            /* Wait until tilt is close to setpoint for BALANCE_ARMING_TICKS consecutive ticks */
            if (tilt_err < 0.0f) tilt_err = -tilt_err;   /* abs */
            if (tilt_err <= BALANCE_ARMING_GATE_DEG) {
                bc->arming_ticks++;
                if (bc->arming_ticks >= BALANCE_ARMING_TICKS) {
                    PID_Reset(&bc->pid);   /* fresh start */
                    bc->state = BAL_BALANCING;
                }
            } else {
                bc->arming_ticks = 0;   /* reset on excursion */
            }
            return;

        case BAL_BALANCING:
            /* Fall detection */
            {
                float abs_err = tilt_err < 0.0f ? -tilt_err : tilt_err;
                if (abs_err > BALANCE_FALL_THRESHOLD) {
                    Speed_Stop(bc->speed[0]);
                    Speed_Stop(bc->speed[1]);
                    bc->state  = BAL_FALLEN;
                    bc->active = 0;
                    UART_Send("BAL FALLEN\r\n");
                    return;
                }
            }
            /* PID: positive error (leaning forward) → positive speed (drive forward) */
            speed_cmd = PID_Update(&bc->pid, tilt_err, dt);
            Speed_SetTarget(bc->speed[0], speed_cmd);
            Speed_SetTarget(bc->speed[1], speed_cmd);
            Speed_Tick(bc->speed[0], dt);
            Speed_Tick(bc->speed[1], dt);
            return;

        case BAL_FALLEN:
            return;
    }
}
```

### BAL UART Command Pattern (in main.c UART_ProcessCommand)

```c
// Source: follows cmd_sync() pattern in main.c
static void cmd_bal(const char *args)
{
    args = skip_spaces(args);

    if (starts_with(args, "START")) {
        /* Stop any active control, enter balance mode */
        Sync_Stop(&g_sync);
        for (int i = 0; i < NUM_MOTORS; i++) {
            g_mode[i] = MODE_BALANCE;
            Position_Stop(&g_position[i]);
            Speed_Stop(&g_speed[i]);
            Safety_NotifyCommand(&g_safety[i], HAL_GetTick());
        }
        Balance_Start(&g_balance);
        UART_Send("OK BAL START\r\n");

    } else if (starts_with(args, "STOP")) {
        Balance_Stop(&g_balance);
        for (int i = 0; i < NUM_MOTORS; i++) {
            g_mode[i] = MODE_IDLE;
            Speed_Stop(&g_speed[i]);
        }
        UART_Send("OK BAL STOP\r\n");

    } else if (starts_with(args, "TRIM")) {
        int val;
        args = next_token(args);
        if (!parse_int(args, &val)) {
            UART_Send("ERR BAL TRIM requires <deg_x100>\r\n");
            return;
        }
        Balance_SetTrim(&g_balance, (float)val / 100.0f);
        UART_Sendf("OK BAL TRIM %d\r\n", val);

    } else if (starts_with(args, "GAINS")) {
        int kp_x1000, ki_x1000 = 0, kd_x1000 = 0;
        args = next_token(args);
        if (!parse_int(args, &kp_x1000)) {
            UART_Send("ERR BAL GAINS requires <kp_x1000> [<ki_x1000>] <kd_x1000>\r\n");
            return;
        }
        args = next_token(args);
        parse_int(args, &ki_x1000);
        args = next_token(args);
        parse_int(args, &kd_x1000);
        Balance_SetGains(&g_balance,
                         (float)kp_x1000 / 1000.0f,
                         (float)ki_x1000 / 1000.0f,
                         (float)kd_x1000 / 1000.0f);
        UART_Sendf("OK BAL GAINS kp=%d ki=%d kd=%d\r\n", kp_x1000, ki_x1000, kd_x1000);

    } else if (starts_with(args, "STATUS")) {
        const char *state_str = "IDLE";
        BalanceState st = Balance_GetState(&g_balance);
        if (st == BAL_ARMING)    state_str = "ARMING";
        if (st == BAL_BALANCING) state_str = "BALANCING";
        if (st == BAL_FALLEN)    state_str = "FALLEN";
        UART_Sendf("BAL_STATUS,state=%s,tilt_x100=%d,setpoint_x100=%d\r\n",
                   state_str,
                   (int)(IMU_GetTiltDeg() * 100.0f),
                   (int)(Balance_GetSetpoint(&g_balance) * 100.0f));
    } else {
        UART_Send("ERR BAL: START|STOP|TRIM|GAINS|STATUS\r\n");
    }
}
```

### BAL Telemetry Frame (50 Hz, separate from TEL frames)

```c
// Source: follows Sync_PublishTelemetry() pattern
// Emit as a single "BAL," line alongside the existing per-motor "TEL," lines
// Format: BAL,<ms>,<state>,<tilt_x100>,<setpoint_x100>,<pid_out_x100>,<m0_spd_x100>,<m1_spd_x100>

static void publish_balance_telemetry(uint32_t now)
{
    const char *state_str = "IDL";
    BalanceState st = Balance_GetState(&g_balance);
    if (st == BAL_ARMING)    state_str = "ARM";
    if (st == BAL_BALANCING) state_str = "BAL";
    if (st == BAL_FALLEN)    state_str = "FLN";

    UART_Sendf("BAL,%lu,%s,%d,%d,%d,%d\r\n",
               (unsigned long)now,
               state_str,
               (int)(IMU_GetTiltDeg() * 100.0f),
               (int)(Balance_GetSetpoint(&g_balance) * 100.0f),
               (int)(Encoder_GetSpeedCPS(&g_encoder[0]) * 100.0f),
               (int)(Encoder_GetSpeedCPS(&g_encoder[1]) * 100.0f));
}
```

Call this in the 50Hz telemetry block when `g_mode[0] == MODE_BALANCE`.

---

## Critical Findings: Motor Direction Convention

**Confirmed from Phase 1 plan 01-02 summary:**

> "Motor direction convention: positive PWM → Motor 1 CW, Motor 2 CCW (same-side view) = vehicle forward. No corrections needed."

**Implication for balance:** `Speed_SetTarget(sc, positive_cps)` makes both motors drive forward
(vehicle forward). `Speed_SetTarget(sc, negative_cps)` makes both motors drive backward.

**Balance sign convention:**
- Robot leans forward → tilt angle increases (positive direction, confirmed Phase 2)
- To correct a forward lean, wheels must drive forward (chase the lean)
- PID error = `tilt - setpoint`; positive error → positive speed command
- **Both motors get the same sign speed command** — no negation for Motor 2

---

## Critical Findings: Deadzone

`MOTOR_DEADZONE_PWM = 430` and `MOTOR_DEADZONE_THRESH = 30` are defined in `board_config.h`
but are **not applied in `Motor_SetOutput()`**. The motor driver sends whatever signed permille
value is given, with no deadzone gap enforcement. This means:

1. The PID output clamps to `[-1000, 1000]` (from `PID_Init` with `MOTOR_PWM_MIN/MAX_PERMILLE`)
2. Small PID outputs (e.g., 50 permille) ARE sent to the motor hardware — they just produce
   very little torque since the motor has mechanical friction
3. No explicit deadzone bypass is needed for balance
4. However, during tuning, if the robot oscillates without correcting, the effective deadzone
   (~430 permille based on measurements) means small corrections may not move the robot

**Recommendation:** For initial balance PID tuning, limit output floor: if `|speed_cmd| < 50`
CPS, don't issue (keep previous target or zero). This prevents the speed PI from winding up
trying to hit a speed that's too small to produce motion.

---

## Critical Findings: Safety Monitor in Balance Mode

The `Safety_Tick()` signature is:
```c
void Safety_Tick(SafetyMonitor *sm, uint32_t now_ms, int16_t pwm, float speed_cps,
                 float integral, float integral_limit);
```

Three fault conditions:
1. **FAULT_ENCODER_STALL** — `|pwm| > 100` AND `|speed| < 5 CPS` for 3000ms
2. **FAULT_CMD_TIMEOUT** — no UART command for 10000ms while motor commanded and moving
3. **FAULT_WINDUP** — integral saturated at 95% for 2000ms

In balance mode:
- Stall detection (1) will false-trigger during good balance (standing still = near-zero speed)
- CMD timeout (2) will trigger after 10 seconds if no new BAL commands are sent
- Windup (3) is the only useful check in balance mode

**Fix:** When `g_mode[i] == MODE_BALANCE`, pass `pwm = 0` to `Safety_Tick()` to disable stall
detection, and call `Safety_NotifyCommand()` each control tick to reset the timeout.

---

## State of the Art

| Old Approach | Current Approach | Status |
|--------------|------------------|--------|
| No balance mode | Add MODE_BALANCE to ControlMode enum | Phase 3 adds this |
| Deadzone enforcement (hardware) | Constants defined, not enforced in driver | Leave as-is for balance |
| Safety works for position/speed | Safety bypass needed for balance | Documented above |

---

## Open Questions

1. **PID output limits for balance outer loop**
   - What we know: Speed controller clamps at ±1000 permille (inner loop). Balance output is
     speed in CPS; max speed is ~9332 CPS.
   - What's unclear: What output limit to use for the balance PID. Too wide = oscillation; too
     narrow = insufficient correction.
   - Recommendation: Start with ±500 CPS (about 5% of max). Expand during tuning if needed.
   - Confidence: MEDIUM (this is tuning guidance, not code fact)

2. **Optimal Kp starting point**
   - What we know: Roadmap says Kp range 5-20. For 700 CPR (2231 with 4x decoding at 251 RPM),
     1 degree error should produce some CPS output. Kp=8 means 1° → 8 CPS output.
   - What's unclear: Whether 8 CPS is enough for the physical chassis inertia.
   - Recommendation: Start at Kp=8, observe oscillation period, adjust.
   - Confidence: LOW (physical tuning required)

3. **ARMING threshold degrees**
   - What we know: ARMING is meant to prevent motor engagement when robot is flat.
   - What's unclear: Exact threshold — ±15° is a reasonable starting point for a wheeled robot.
   - Recommendation: 15° gate, 200ms hold time (50 ticks).
   - Confidence: MEDIUM

---

## Sources

### Primary (HIGH confidence)
- `firmware/Core/Src/main.c` — ControlMode enum, 250Hz block structure, UART dispatch, telemetry
- `firmware/Core/Inc/pid_controller.h` + `firmware/Core/Src/pid_controller.c` — PIDController struct and PID_Update API
- `firmware/Core/Inc/speed_controller.h` + `firmware/Core/Src/speed_controller.c` — SpeedController struct, Speed_SetTarget, Speed_Stop, Speed_Tick
- `firmware/Core/Inc/motor_driver.h` + `firmware/Core/Src/motor_driver.c` — Motor_SetOutput, Motor_Stop, Motor_EmergencyStop, deadzone non-enforcement
- `firmware/Core/Inc/imu_filter.h` + `firmware/Core/Src/imu_filter.c` — IMU_GetTiltDeg API, filter update timing
- `firmware/Core/Inc/safety.h` + `firmware/Core/Src/safety.c` — Safety_Tick, fault conditions, thresholds
- `firmware/Core/Inc/telemetry.h` + `firmware/Core/Src/telemetry.c` — TEL frame format, Telemetry_Publish API
- `firmware/Core/Inc/board_config.h` — All constants (deadzone, PWM limits, timing, gains)
- `firmware/Core/Src/sync_controller.c` — Cross-controller pattern (how Sync_Tick calls Speed_SetTarget, Sync_PublishTelemetry format)
- `firmware/Core/Src/position_controller.c` — Inner-loop call pattern (Position_Tick calls Speed_Tick internally)
- `.planning/phases/02-imu-and-angle-estimation/02-03-SUMMARY.md` — Phase 2 completion confirmation, tilt direction validation

---

## Metadata

**Confidence breakdown:**
- Standard stack: HIGH — read directly from source files
- Architecture patterns: HIGH — derived from existing code structure
- Motor sign convention: HIGH — confirmed by Phase 1 and Phase 2 gate tests
- Safety bypass approach: HIGH — read Safety_Tick signature and fault conditions
- Deadzone finding: HIGH — confirmed Motor_SetOutput has no deadzone enforcement
- PID starting gains: LOW — requires physical tuning

**Research date:** 2026-03-01
**Valid until:** Stable — this codebase changes only when new firmware is written
