"""One-dimensional (Webster) model of the horn, from the throat to the mouth.

The horn is cut into short cylindrical steps along the path of params.py and
the plane-wave transfer matrices of the steps are chained. The mouth is
loaded with the radiation impedance of a circular piston in an infinite
baffle; the desk under the mouth is taken as a mirror, so the piston has
twice the mouth area and carries twice the volume velocity. The grille is a
short duct of its open area. Losses in the air and the walls are ignored.

The model gives the acoustic load that the horn presents at the throat slot,
normalised to rho c / S0. The same normalisation for a bare opening of the
throat area in a baffle shows what the phone speaker sees without the horn.
"""

import math

import numpy as np

import params as L


STEP = 1.0                      # mm, length of one cylindrical step
FREQUENCIES = np.array([100.0 * 10.0 ** (2.0 * i / 400) for i in range(401)])
BAND = (700.0, 5000.0)          # band used for the summary numbers


def bessel_j(order, x):
    """J_order(x) from Bessel's integral; numpy has no Bessel functions."""
    tau = np.linspace(0.0, math.pi, 2001)
    phase = order * tau[None, :] - np.asarray(x)[:, None] * L.elementwise(math.sin, tau)[None, :]
    values = L.elementwise(math.cos, phase)
    return np.trapezoid(values, tau, axis=1) / math.pi


def struve_h1(x):
    """Struve H1, approximation of Aarts and Janssen (2003), error below 0.005."""
    x = np.asarray(x, dtype=np.float64)
    return (2 / math.pi - bessel_j(0, x) + (16 / math.pi - 5) * L.elementwise(math.sin, x) / x
            + (12 - 36 / math.pi) * (1 - L.elementwise(math.cos, x)) / x ** 2)


def piston_impedance(frequency, area_m2):
    """Radiation impedance of a baffled circular piston, Pa s / m^3."""
    k = 2 * math.pi * frequency / L.SPEED_OF_SOUND
    radius = math.sqrt(area_m2 / math.pi)
    x = 2 * k * radius
    resistance = 1 - 2 * bessel_j(1, x) / x
    reactance = 2 * struve_h1(x) / x
    return L.AIR_DENSITY * L.SPEED_OF_SOUND / area_m2 * (resistance + 1j * reactance)


def path_steps():
    """(length, area) of each step from the chamber floor to the mouth, mm and mm^2."""
    steps = []
    # Throat duct: from the middle of the slot opening in the V down through
    # the cradle and the lid into the upper layer under the slot: area S0.
    top = (L.SLOT_TOP_Z + L.ceiling_z(L.SLOT_FRONT_Y)) / 2
    duct = top - (L.LID_Z - L.UPPER_HEIGHT / 2) + L.THROAT_DEPTH / 2
    for _ in range(int(round(duct / STEP))):
        steps.append((STEP, L.THROAT_AREA))
    count = int(math.ceil(L.HORN_LENGTH / STEP))
    for i in range(count):
        s = (i + 0.5) * L.HORN_LENGTH / count
        steps.append((L.HORN_LENGTH / count, float(L.area(s))))
    # Slots of the grille in front of the mouth.
    grille = L.grille_open_area(L.FLOOR_MIN, L.CORE_Z)
    for _ in range(int(round(L.WALL / STEP))):
        steps.append((STEP, grille))
    return steps


def throat_impedance(frequencies=FREQUENCIES):
    """Acoustic impedance at the throat slot, normalised to rho c / S0."""
    rho_c = L.AIR_DENSITY * L.SPEED_OF_SOUND
    mouth = L.MOUTH_AREA * 1e-6
    # Mirror in the desk: twice the area and twice the volume velocity.
    load = 2 * piston_impedance(frequencies, 2 * mouth)
    z = load
    for length, step_area in reversed(path_steps()):
        k = 2 * math.pi * frequencies / L.SPEED_OF_SOUND
        kl = k * length * 1e-3
        zc = rho_c / (step_area * 1e-6)
        cos, sin = L.elementwise(math.cos, kl), L.elementwise(math.sin, kl)
        z = zc * (z * cos + 1j * zc * sin) / (zc * cos + 1j * z * sin)
    return z * (L.THROAT_AREA * 1e-6) / rho_c


def bare_throat_impedance(frequencies=FREQUENCIES):
    """Same normalisation for an opening of the throat area in a baffle, no horn."""
    rho_c = L.AIR_DENSITY * L.SPEED_OF_SOUND
    area_m2 = L.THROAT_AREA * 1e-6
    return piston_impedance(frequencies, area_m2) * area_m2 / rho_c


def mouth_frequency():
    """Frequency at which the circumference of the mirrored mouth equals the wavelength."""
    equivalent_diameter = math.sqrt(4 * 2 * L.MOUTH_AREA / math.pi) * 1e-3
    return L.SPEED_OF_SOUND / (math.pi * equivalent_diameter)


def third_octave_mean(frequencies, values):
    """Running mean over one third of an octave on the logarithmic grid."""
    log_f = L.elementwise(math.log2, frequencies)
    return np.array([values[np.abs(log_f - lf) <= 1 / 6].mean() for lf in log_f])


def lower_limit(frequencies, resistance, threshold=0.5):
    """Lowest frequency above which the 1/3-octave mean resistance stays >= threshold."""
    smooth = third_octave_mean(frequencies, resistance)
    below = np.nonzero(smooth < threshold)[0]
    if len(below) == 0:
        return float(frequencies[0])
    if below[-1] + 1 >= len(frequencies):
        return math.inf
    return float(frequencies[below[-1] + 1])


def summary():
    z = throat_impedance()
    bare = bare_throat_impedance()
    band = (FREQUENCIES >= BAND[0]) & (FREQUENCIES <= BAND[1])
    gain = 10 * L.elementwise(math.log10, z.real / bare.real)
    return {
        "flare_cutoff_hz": round(L.cutoff_frequency(), 1),
        "mouth_frequency_hz": round(mouth_frequency(), 1),
        "lower_limit_hz": round(lower_limit(FREQUENCIES, z.real), 1),
        "band_hz": list(BAND),
        "band_mean_resistance": round(float(z.real[band].mean()), 3),
        "band_min_resistance": round(float(z.real[band].min()), 3),
        "gain_db_at_1khz": round(float(np.interp(1000.0, FREQUENCIES, gain)), 1),
        "gain_db_band_mean": round(float(gain[band].mean()), 1),
    }
