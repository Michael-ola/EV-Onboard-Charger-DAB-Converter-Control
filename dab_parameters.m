%% DAB / DAFB parameters - Jarraya et al. (2019)
% Design considerations, modelling, and control of dual-active full bridge
% for electric vehicles charging applications.
% DOI: 10.1049/joe.2018.5279
% Source: Table 1, journal page 8444 (PDF page 6), and Fig. 5(a).
% All dimensional quantities are in SI units.
% Run this script before opening or simulating the Simulink model.

%% Published converter ratings and voltage ranges
Po       = 6.1e3;       % Rated power [W]
Vin_min  = 317.10;      % Minimum HV-side input voltage [V]
Vin_max  = 342.8;       % Maximum HV-side input voltage [V]
Vout_min = 52.85;       % Minimum LV-side output voltage [V]
Vout_max = 57.3;        % Maximum LV-side output voltage [V]
Q_Ah     = 40;          % Battery capacity [Ah], two batteries in series
Vbat_unit_nom = 26.6;  % Nominal voltage of one battery [V]

%% Initial operating point (selected from published voltage ranges)
Vin  = Vin_min;        % Input DC source voltage [V]
Vout = Vout_min;       % Output DC source voltage [V]

%% Switching and modulation
fs = 20e3;             % Switching frequency [Hz]
Dt = 1.25e-6;          % Dead time [s]
D  = 0.5;              % Bridge duty cycle (50%, SPS)
Ts = 1/fs;             % Full switching period [s] (derived)
T  = Ts/2;             % Half switching period [s], paper notation

%% High-frequency transformer and equivalent AC link
N  = 6;                % Primary-to-secondary turns ratio (6:1)
n  = N;                % Alias used in Fig. 5(a) and the equations
L  = 93.30e-6;         % Equivalent HF inductance [H]
R  = 338.50e-3;        % Equivalent HF resistance [ohm]
Lm = 1.76e-3;          % Magnetizing inductance [H]
Rc = 10e6;             % Core resistance [ohm] (R_C in the paper)
% L and R are equivalent values; do not double-count them by also
% assigning the full values to individual windings or the AC link.

%% DC-port filter capacitors
C1 = 7e-3;             % HV-side capacitor [F]
C2 = 22e-3;            % LV-side capacitor [F]

%% LV-side snubber
Cs = 141e-9;           % Snubber capacitance [F]
Rs = 1.67e-3;          % Snubber resistance [ohm]

%% Input source impedance
Ri = 1e-3;             % HV-side source resistance [ohm]
Li = 1e-6;             % HV-side source inductance [H]

%% Output source impedance
Ro = 1e-6;             % LV-side source resistance [ohm]
Lo = 1e-6;             % LV-side source inductance [H]
