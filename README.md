Inverter control firmware, compatible with gui v5 for operation and data logging(log per control time step with the limitation of USB baud of 12Mbps).

Sensored FOC for PMSM with Fieldweakening and Speed Control.

Sensored|Sensorless control for IM with DTC|FOC.(DTC Hard limit for swithcing frequency).

Overcurrent|Overvoltage|Overrun|Watchdog and other general error handling.

Auto reolver/abs_encoder calibration, either average offset or offset for every angle(16 bits angle step).

Added PLL for sensored control, tuned correctly to reject electromechanic rotor oscillations, significantly less NVH at high speed and deep fieldweakening, less current ripple at high speed.


Focus on AMK DD5 PMSM. Flux map and Ldq map implemented. 

ψ(Is) from AMK given data files. 

ψ(θ) generated from test bench, effectively cancels 6th harmonic BEMF component, reduces current ripple(torque ripple) at motor saturation, prevents overcurrent.
