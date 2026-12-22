# Low-Cost PCR Instrument

A low-cost PCR instrument for molecular diagnostics built around **customized printed circuit board heaters**, embedded temperature control, and a supervisory interface.

This repository contains the firmware, hardware documentation, and supervisory project associated with the instrument described in the 2021 *Biomedical Microdevices* article [A low-cost PCR instrument for molecular disease diagnostics based on customized printed circuit board heaters](https://doi.org/10.1007/s10544-021-00563-2).

## The idea

Conventional thermocyclers commonly use machined aluminum blocks and Peltier devices for heating and cooling. This project explored a simpler construction in which double-sided PCBs act directly as heating elements.

The vial holder uses two PCB layers in a sandwich configuration:

- the bottom PCB, with approximately `0.9 Ω`, heats the reaction mixture;
- the top PCB, with approximately `1.1 Ω`, heats the vial body to reduce condensation;
- a computer fan provides active cooling.

During the reported experiments, the top board was maintained at approximately `110 ± 1 °C`.

## System architecture

```text
Temperature sensors
       ↓
Arduino firmware
       ↓
PID temperature control
       ↓
PCB heating elements + cooling fan
       ↕
Modbus communication
       ↕
Elipse E3 supervisory interface
```

The firmware uses NTC temperature sensing and PID control for thermal cycling. The Arduino application also communicates with the Elipse E3 supervisory system through Modbus.

## Reported performance

The published instrument achieved heating and cooling rates of approximately **2.0 °C/s**. It was tested with amplification of *Treponema pallidum* DNA and Zika virus RNA samples, with performance reported as similar to a commercial PCR instrument under the evaluated conditions.

## Repository contents

- [`Arduino/`](Arduino/) contains the embedded firmware, including PID control, thermal-cycle logic, sensor acquisition, fan control, and Modbus communication.
- [`Hardware/`](Hardware/) contains the bill of materials and electrical schematic.
- [`Elipse E3/`](Elipse%20E3/) contains the supervisory application project.

## Technical highlights

- PCB-based resistive heating instead of a conventional aluminum heating block
- PID-based thermal control
- NTC temperature sensing
- forced-air cooling with a computer fan
- Modbus communication between the embedded controller and supervisory software
- calibration routines implemented in firmware

## Publication

**A low-cost PCR instrument for molecular disease diagnostics based on customized printed circuit board heaters**  
*Biomedical Microdevices*, 2021  
[Read the article](https://doi.org/10.1007/s10544-021-00563-2)
