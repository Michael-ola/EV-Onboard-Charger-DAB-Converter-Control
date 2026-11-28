# Dual Active Bridge Converter for EV On-Board Charging

A simulation-based study of an isolated, bidirectional Dual Active Bridge (DAB) DC/DC converter for electric vehicle on-board chargers (OBCs), focusing on switching modulation, closed-loop current control and converter performance analysis.

Developed as an ongoing master's research project at the University of L'Aquila, associated with DEW Lab, within the Erasmus Mundus Joint Master's in Electric Vehicle Propulsion & Control (EPiCo+).

## Project overview

The DAB is the isolated DC/DC stage of a two-stage on-board charger. This project investigates its grid-to-vehicle (G2V) charging operation using a switching-level MATLAB/Simulink model and Python-based performance analysis. The upstream AC/DC power factor correction stage is outside the present scope.

## Converter specifications

The reference design is based on Jarraya et al. (2019), Section 4, Figure 5(a) and Table 1.

| Parameter | Value |
|---|---:|
| Reference rated power | 6.1 kW |
| Switching frequency | 20 kHz |
| Transformer turns ratio (HV:LV) | 6:1 |
| HV DC voltage range | 317.10–342.8 V |
| LV DC voltage range | 52.85–57.3 V |
| HV-referred series inductance | 93.30 µH |
| HV-referred series resistance | 338.50 mΩ |
| Magnetizing inductance | 1.76 mH |
| Switching dead time | 1.25 µs |

## Modelling and control

- Switching-level model of the primary and secondary full bridges, transformer and battery-side filter.
- Single phase-shift (SPS) modulation for power transfer control.
- Transformer parasitics, magnetizing branch and switching dead time.
- Conventional cascaded PI control retained as the baseline model.
- Separate experimental feedforward-assisted PI current control using a steady-state current-to-phase-shift lookup table.
- Investigation of output capacitor equivalent series resistance (ESR) and LC oscillation damping.
- Python-based post-processing of simulation signals and control performance metrics.

The feedforward strategy is an extension investigated in this project, not a feature attributed to the reference paper. RC snubber placement is reconstructed and is not confirmed as part of the original published simulation implementation.

## Selected simulation results

For a 0-to-15 A battery charging-current reference step using the feedforward-assisted PI controller (feedforward gain = 1):

| Performance metric | Result |
|---|---:|
| Current overshoot | 0.126% |
| Settling time | 1.59 ms |
| Final-window current tracking RMSE | 0.009 A |

These are simulation results at a selected operating condition, not hardware measurements or full-rated-power validation. The 6.1 kW rating refers to the reference converter design rather than the power delivered during this current-step test.

## Software and tools

- MATLAB/Simulink R2026b
- Simscape Electrical
- Python: NumPy, pandas, SciPy, Matplotlib, h5py
- MATLAB Engine API for Python

## Model files

| Model | Description |
|---|---|
| `DAB_OBC_Startup_V2_R2026b.slx` | Conventional cascaded PI baseline |
| `DAB_OBC_Startup_V2_FF_R2026b.slx` | Experimental feedforward-assisted PI strategy |

## Running the simulation

1. Open the desired model in MATLAB/Simulink with Simscape Electrical installed.
2. Review the converter parameters, initial conditions and charging-current reference.
3. Run the simulation and inspect battery current, phase-shift command, transformer currents and DC-side power.
4. Export logged signals for Python-based analysis where the corresponding scripts are available.

## Ongoing work

- Input DC voltage disturbance rejection and recovery analysis.
- Evaluation across additional operating points and charging-current references.
- Extension to reverse power flow (V2G) and further controller validation.

## Reference

Jarraya et al., *The Journal of Engineering*, 2019. DOI: [10.1049/joe.2018.5279](https://doi.org/10.1049/joe.2018.5279).

## Author

**Michael Olaitan Ibitoye**  
Erasmus Mundus Joint Master's in Electric Vehicle Propulsion & Control (EPiCo+)  
Specialization: Control and Embedded Systems
