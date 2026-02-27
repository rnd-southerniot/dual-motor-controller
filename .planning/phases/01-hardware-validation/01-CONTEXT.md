# Phase 1: Hardware Validation - Context

**Gathered:** 2026-03-01
**Status:** Ready for planning

<domain>
## Phase Boundary

Verify Motor 2 functions correctly after pin remap, confirm I2C3 pins are conflict-free, and assemble the physical chassis with all components mounted. No new firmware features — only verification and minor fixes discovered during testing. This phase establishes the physical foundation that all balance software depends on.

</domain>

<decisions>
## Implementation Decisions

### Chassis design
- Use whatever materials are available for initial prototype — 3D printed, acrylic, or improvised (wood/scrap)
- Tall and narrow form factor preferred — higher center of mass makes balance easier (slower fall dynamics)
- Battery selection not yet decided — will be determined during assembly based on available parts
- Wheels already attached to motor shafts — no wheel sourcing needed

### Motor 2 rewiring
- Motor 2 has NOT been physically rewired yet — firmware has new pin config but wires still on old (conflicting) pins
- Wiring uses jumper wires (Dupont) to header pins — easy to reroute
- Motor direction convention: Claude determines from motor mounting orientation on chassis
- Verification with multimeter for continuity before powering up

### Component layout
- STM32 board and battery placement: Claude decides based on balance dynamics for these specific motors
- DBH-12V drivers: Claude decides whether to mount on chassis or keep separate during development
- USB cable stays connected during balance testing (tethered) — provides power and serial, limits movement range but acceptable for v1
- Goal is untethered battery-powered operation eventually, but USB tethered is fine for now

### Testing approach
- Order: Claude determines optimal sequence based on dependencies (likely: pin check → rewire Motor 2 → verify → build chassis)
- Motor 2 verification: Claude determines sequence (manual check and/or gate 3 re-run)
- Balance point calibration: Both hand-feel first, then IMU angle measurement to get exact trim angle
- Minor firmware fixes are allowed in Phase 1 if issues are discovered during verification (e.g., direction swap, pin config adjustment)

### Claude's Discretion
- Exact chassis dimensions and mounting hole patterns
- Battery type and placement optimization
- Motor driver mounting decision (on-chassis vs separate)
- STM32 board orientation relative to motors
- Verification order and specific test procedures
- Whether to do manual motor checks before or after automated gate tests

</decisions>

<specifics>
## Specific Ideas

- Motor 2 new pins are PB7 (PWM/TIM4_CH2), PD4/PD5 (DIR), PD7/PD11 (encoder) — confirmed conflict-free in firmware
- I2C3 uses PA8 (SCL) and PC9 (SDA) — need to verify these don't conflict with any existing pin assignments
- GPIOF and SPI5 clocks are not enabled yet — this is a Phase 2 concern but the pin audit in Phase 1 should note it
- The balance point cannot be 0° — it depends on where the center of mass falls relative to the wheel axle, which is only knowable after chassis assembly

</specifics>

<deferred>
## Deferred Ideas

None — discussion stayed within phase scope

</deferred>

---

*Phase: 01-hardware-validation*
*Context gathered: 2026-03-01*
