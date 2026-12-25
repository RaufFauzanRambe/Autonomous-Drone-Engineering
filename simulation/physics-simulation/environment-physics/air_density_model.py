"""International Standard Atmosphere (ISA) up to 20 km."""

from __future__ import annotations

import math

# ISA constants.
T0_K = 288.15                     # sea-level temperature
P0_PA = 101325.0                  # sea-level pressure
RHO0_KGM3 = 1.225                 # sea-level density
LAPSE_RATE = 0.0065               # K/m in the troposphere
GAS_CONSTANT = 287.05287          # J/(kg*K), dry air
GAMMA = 1.4                       # ratio of specific heats
TROPOPAUSE_M = 11000.0
TROPOPAUSE_T_K = T0_K - LAPSE_RATE * TROPOPAUSE_M   # 216.65 K
MAX_ALTITUDE_M = 20000.0
SUTHERLAND_C = 110.4              # Sutherland constant [K]
MU0 = 1.716e-5                    # dynamic viscosity at T0 [Pa*s]
ISA_G = 9.80665                   # ISA standard gravity [m/s^2]


def atmosphere(altitude_m: float) -> dict:
    """ISA temperature/pressure/density at a geometric altitude [m]."""
    altitude_m = min(max(altitude_m, -500.0), MAX_ALTITUDE_M)
    if altitude_m <= TROPOPAUSE_M:
        temperature = T0_K - LAPSE_RATE * altitude_m
        exponent = ISA_G / (GAS_CONSTANT * LAPSE_RATE)
        pressure = P0_PA * (temperature / T0_K) ** exponent
    else:
        temperature = TROPOPAUSE_T_K
        p11 = P0_PA * (TROPOPAUSE_T_K / T0_K) ** (
            ISA_G / (GAS_CONSTANT * LAPSE_RATE))
        pressure = p11 * math.exp(
            -ISA_G * (altitude_m - TROPOPAUSE_M) /
            (GAS_CONSTANT * TROPOPAUSE_T_K))
    density = pressure / (GAS_CONSTANT * temperature)
    return {
        "altitude_m": altitude_m,
        "temperature_k": temperature,
        "temperature_c": temperature - 273.15,
        "pressure_pa": pressure,
        "density_kgm3": density,
    }


def temperature_k(altitude_m: float) -> float:
    return atmosphere(altitude_m)["temperature_k"]


def pressure_pa(altitude_m: float) -> float:
    return atmosphere(altitude_m)["pressure_pa"]


def density_kgm3(altitude_m: float) -> float:
    return atmosphere(altitude_m)["density_kgm3"]


def speed_of_sound_ms(altitude_m: float) -> float:
    """Speed of sound [m/s]."""
    return math.sqrt(GAMMA * GAS_CONSTANT * temperature_k(altitude_m))


def dynamic_viscosity(altitude_m: float) -> float:
    """Sutherland's law dynamic viscosity [Pa*s]."""
    t = temperature_k(altitude_m)
    return MU0 * ((t + SUTHERLAND_C) / (T0_K + SUTHERLAND_C)) ** 1.5 * (T0_K / t)


def pressure_altitude_m(pressure_pa: float, p0_pa: float = P0_PA) -> float:
    """Inverse ISA: pressure [Pa] -> altitude [m] (troposphere only)."""
    if pressure_pa <= 22632.0:   # tropopause pressure
        return TROPOPAUSE_M
    exponent = GAS_CONSTANT * LAPSE_RATE / ISA_G
    return (T0_K / LAPSE_RATE) * (1.0 - (pressure_pa / p0_pa) ** exponent)
