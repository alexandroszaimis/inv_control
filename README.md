Inverter control firmware for dyno_control_unit(control_unit_v0.6) and power_stage_v0.4.

Compatible with gui v5.1 for operation and data logging, real time downsampled data or log per control time step with the limitation of USB baud of 12Mbps.

Motor parameters, control method, inverter settings all set from the gui and saved to flash automatically.

Sensored FOC for PMSM with Fieldweakening and Speed Control.

Sensored|Sensorless control for IM with DTC|FOC.(DTC Hard limit for switching frequency).

Overcurrent|Overvoltage|Overrun|Watchdog and other general error handling.

Auto reolver/abs_encoder calibration, either average offset or offset for every angle(16 bits angle step).

Added PLL for sensored control, tuned correctly to reject electromechanical rotor oscillations, significantly less NVH and current ripple at high speed and deep fieldweakening.


Explicit focus on AMK DD5 PMSM. 

Flux map and Ldq map implemented. Real time current controller gain adaptation, according to Ldq LUT.

ψ(Is),Ldq(Is) from AMK given data files. 

ψ(θ) generated from test bench, effectively cancels 6th harmonic BEMF component, reduces current ripple(torque ripple) at motor saturation, more stable control, prevents overcurrent.

MTPA extended to the more realtistic Ldq from the LUTs.
