Inverter control firmware for dyno_control_unit(control_unit_v0.6) and power_stage_v0.4.

Compatible with gui v5 for operation and data logging, real time downsampled data or log per control time step with the limitation of USB baud of 12Mbps.

Motor parameters, control method, inverter settings all set from the gui and saved to flash automatically.

Sensored FOC for PMSM with Fieldweakening and Speed Control. Also basic MTPA(accounting for constant Ld-Lq).

Sensored|Sensorless control for IM with DTC|FOC.(DTC Hard limit for switching frequency).

Overcurrent|Overvoltage|Overrun|Watchdog and other general error handling.
