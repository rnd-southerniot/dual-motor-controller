# Architecture

## Overview

This project is split into two cooperating layers:

- STM32F429 firmware for real-time sensing, actuation, control, and safety
- Python host tooling for serial orchestration, validation, telemetry, reporting, dashboarding, and supervised tuning

## Firmware Responsibilities

The firmware owns:

- motor PWM and direction control
- encoder sampling and speed estimation
- IMU filtering and balance-state estimation
- speed, position, sync, and balance control loops
- UART command handling
- telemetry emission
- validation telemetry support

The main control loop currently runs from a polling loop keyed off `HAL_GetTick()`, with a nominal 4 ms target period.

## Host Responsibilities

The host layer owns:

- serial transport (`host/serial_link.py`)
- protocol parsing (`host/protocol.py`)
- validation execution and scoring (`host/validation_runner.py`)
- dashboard parsing and web serving
- balance telemetry parsing and staged tuning scaffolding
- report generation and plots

## Control Structure

The repository preserves the existing cascade-style control design rather than replacing it wholesale.

Key elements:

- motor driver layer
- encoder feedback
- speed controller
- position controller
- sync controller
- balance controller
- IMU complementary filter

The validation work extended this architecture rather than rewriting it.

## Validation Data Path

1. firmware records raw and derived validation data
2. firmware emits `VAL,...` frames over UART
3. host parses `VAL` frames
4. host scores timing, IMU, motor, encoder, and pipeline behavior
5. host writes JSON, Markdown, and plot artifacts

## Balance Data Path

Phase 1 scaffolding introduces dedicated balance telemetry on top of the existing stack:

- `BAL` frames for live balance state
- `BALEVENT` frames for safety and rollback events
- `BALGAINS` responses for gain inspection

These support supervised observation, interface verification, characterization, and later tuning without bypassing validation.

Current verified usage:

- observe-only `BAL` telemetry capture
- armed interface/state-machine verification
- short baseline characterization with current gains

These have been exercised successfully using:

- `host/reports/balance_20260325_014918`
- `host/reports/balance_20260325_015153`
- `host/reports/balance_20260325_015422`

## Safety Boundaries

- validation must pass before balance observation or tuning
- gain changes must remain bounded
- last-known-good gains remain restorable
- live robot work is supervised, not unattended
