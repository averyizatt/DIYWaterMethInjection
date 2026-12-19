# Dedicated water/meth PCB and reused sensor prototype

`pio run` now builds `WaterMethPCBFrogDash` for the rev D XIAO board. The original
combined DevKitC-1 remains `pio run -e WaterMethPrototypeV2` with its existing pins
and functionality.

Use `pio run -e EngineSensorsPrototype` for the existing DevKitC-1 when it lives
beside the dedicated water/meth PCB. It reuses `main_esp32.cpp`, ADC sampling,
pressure conversion, knock processing and calibration. `ENGINE_SENSORS_ONLY=1`
holds the pump off and ignores every water/meth command. The initial role change
must be flashed by USB: `pio run -e EngineSensorsPrototype -t upload`.

This build owns firmware target 4, pressure frame 0x313, knock telemetry 0x314/315
and 0x318-31B, commands 0x316 and acknowledgements 0x317. Payloads match the
original knock frames; the shared `engine_sensors.h` specifies the mapping.
Frogdash has a separate Engine sensors update/restart row. The PCB remains target 3.
Do not run the combined target-3 prototype and the target-3 PCB together.

Knock remains built out by default, as in the original combined firmware. After
validating the amplifier, `-DESP32_KNOCK=1` compiles the existing knock implementation
for either prototype build. No new PCB pins or unvalidated gain settings are assumed.

The shared DIYComfortControlModule contract must include `engine_sensors.h` and
`TARGET_ENGINE_SENSORS=4` before building. CI publishes the sensor image to
`engine-sensors-latest` with a separate manifest and role mark; it never replaces
the combined prototype or PCB release assets. The sensor updater refuses images
without its role mark.
