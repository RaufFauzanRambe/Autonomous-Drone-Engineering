"""Physical constants used across the simulation suite."""

# Standard gravity [m/s^2] (ISA definition).
G0 = 9.80665

# WGS-84 ellipsoid.
WGS84_A = 6378137.0                     # semi-major axis [m]
WGS84_F = 1.0 / 298.257223563          # flattening
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)   # first eccentricity squared
EARTH_RATE_RADS = 7.2921159e-5          # Earth rotation rate [rad/s]
M_PER_DEG_LAT = 111320.0                # metres per degree latitude (mean)

# ISA-1976 atmosphere (see physics environment-physics for the model).
ISA_T0_K = 288.15
ISA_P0_PA = 101325.0
ISA_RHO0_KGM3 = 1.225
ISA_LAPSE_K_PER_M = 0.0065
GAS_CONSTANT_AIR = 287.05287            # J/(kg*K)
GAMMA_AIR = 1.4
TROPOPAUSE_M = 11000.0

# ADE-450 reference values (single source: drone-models YAML).
REF_MASS_KG = 1.934
REF_KT = 1.18e-5                         # N per (rad/s)^2
REF_KQ = 2.36e-7                         # N*m per (rad/s)^2
REF_ARM_M = 0.225
REF_MAX_MOTOR_OMEGA_RPS = 1150.0

# Simulation defaults.
DEFAULT_DT = 0.002
DEFAULT_SIM_DURATION_S = 5.0
