"""Units against pint, a library of units that shares no code with Flukt (milestone 23).
Run with: python -m pytest tests/python."""

import math

import numpy as np
import pytest

import flukt

pint = pytest.importorskip("pint")
ureg = pint.UnitRegistry()

# Each of Flukt's symbols as pint writes it.
PINT = {
    "m": "meter", "ft": "foot", "in": "inch", "yd": "yard", "mi": "mile",
    "nmi": "nautical_mile", "NM": "nautical_mile", "au": "astronomical_unit",
    "g": "gram", "t": "metric_ton", "lb": "pound", "lbm": "pound", "slug": "slug",
    "s": "second", "min": "minute", "h": "hour", "d": "day",
    "rad": "radian", "deg": "degree", "°": "degree", "arcmin": "arcminute",
    "arcsec": "arcsecond", "rev": "revolution", "rpm": "revolutions_per_minute",
    "K": "kelvin", "degC": "degree_Celsius", "°C": "degree_Celsius",
    "degF": "degree_Fahrenheit", "°F": "degree_Fahrenheit", "degR": "degree_Rankine",
    "kt": "knot", "kn": "knot", "mph": "mile_per_hour", "g0": "standard_gravity",
    "N": "newton", "lbf": "pound_force", "kgf": "kilogram_force",
    "Pa": "pascal", "bar": "bar", "atm": "standard_atmosphere", "psi": "psi",
    "psf": "pound_force / foot ** 2", "inHg": "inch_Hg", "mmHg": "millimeter_Hg",
    "J": "joule", "W": "watt", "Hz": "hertz", "sfu": "1e-22 * watt / meter ** 2 / hertz",
    "L": "liter", "A": "ampere", "C": "coulomb", "V": "volt", "T": "tesla",
    "mol": "mole", "cd": "candela", "%": "percent",
}
OFFSET = {"degC", "°C", "degF", "°F"}
BASE = {"meter": "m", "kilogram": "kg", "second": "s", "ampere": "A", "kelvin": "K",
        "mole": "mol", "candela": "cd", "radian": "rad"}


def in_base_units(value, expression, offset=False):
    """The value in SI base units by pint, and those units written as Flukt writes units."""
    q = ureg.Quantity(value, expression) if offset else value * ureg(expression)
    q = q.to_base_units()
    factors = []
    for name, power in q.units._units.items():
        p = int(power) if float(power).is_integer() else float(power)
        factors.append(BASE[name] + ("" if p == 1 else f"^{p}"))
    return q.magnitude, " ".join(factors)


def test_every_symbol_matches_pint():
    symbols = [u["symbol"] for u in flukt.unit_symbols()]
    assert sorted(symbols) == sorted(PINT), "a symbol has no counterpart here"
    for symbol in symbols:
        offset = symbol in OFFSET
        for value in ([0.0, 100.0, -40.0] if offset else [1.0, 37.5]):
            expected, si = in_base_units(value, PINT[symbol], offset)
            got = flukt.convert(value, symbol, si)
            assert got == pytest.approx(expected, rel=1e-14, abs=1e-12), (symbol, value, si)


@pytest.mark.parametrize("unit, pint_unit", [
    ("km", "kilometer"), ("mm", "millimeter"), ("nm", "nanometer"), ("ms", "millisecond"),
    ("us", "microsecond"), ("µs", "microsecond"), ("kN", "kilonewton"), ("hPa", "hectopascal"),
    ("MPa", "megapascal"), ("kg", "kilogram"), ("mg", "milligram"), ("nT", "nanotesla"),
    ("mrad", "milliradian"), ("kW", "kilowatt"), ("GHz", "gigahertz"), ("mL", "milliliter"),
    ("mbar", "millibar"), ("kJ", "kilojoule"),
    ("ft^2", "foot ** 2"), ("m³", "meter ** 3"), ("kg m^2", "kilogram * meter ** 2"),
    ("slug ft^2", "slug * foot ** 2"), ("kg m^2/s", "kilogram * meter ** 2 / second"),
    ("N m", "newton * meter"), ("ft lbf", "foot * pound_force"), ("deg/s", "degree / second"),
    ("deg/s^2", "degree / second ** 2"), ("ft/s^2", "foot / second ** 2"),
    ("km/h", "kilometer / hour"), ("lb/ft^3", "pound / foot ** 3"), ("kg/m s", "kilogram / meter / second"),
    ("1/s", "1 / second"), ("m^3/s^2", "meter ** 3 / second ** 2"), ("J/kg", "joule / kilogram"),
    ("m/s^2 / sqrt(Hz)", "meter / second ** 2 / hertz ** 0.5"),
    ("rad/s / sqrt(s)", "radian / second / second ** 0.5"),
    ("deg/sqrt(h)", "degree / hour ** 0.5"), ("ug/sqrt(Hz)", "microgram / hertz ** 0.5"),
    ("degC/s", "delta_degree_Celsius / second"), ("degF/min", "delta_degree_Fahrenheit / minute"),
])
def test_prefixes_powers_products_and_quotients_match_pint(unit, pint_unit):
    for value in [1.0, -2.5, 1234.5]:
        expected, si = in_base_units(value, pint_unit)
        assert flukt.convert(value, unit, si) == pytest.approx(expected, rel=1e-14), (unit, si)


def test_convert_takes_arrays_and_refuses_what_cannot_be_converted():
    feet = np.array([0.0, 1000.0, 35000.0])
    assert np.array_equal(flukt.convert(feet, "ft", "m"), feet * 0.3048)
    assert flukt.convert(100, "degC", "degF") == pytest.approx(212.0, rel=1e-15)
    with pytest.raises(flukt.Error, match="'ft' is a length and 's' a time"):
        flukt.convert(1.0, "ft", "s")
    with pytest.raises(flukt.Error, match="not a unit Flukt knows"):
        flukt.convert(1.0, "furlong", "m")
    # Degrees are an angle, not a pure number: a gain cannot be given in degrees by mistake.
    with pytest.raises(flukt.Error, match="an angle"):
        flukt.convert(1.0, "deg", "")


def test_a_configuration_with_units_flies_as_one_in_si_units():
    def config(speed, elevation, mass, every, units=None):
        record = {"variables": ["time", "geo.altitude", "aero.airspeed"], "every": every}
        if units:
            record["units"] = units
        return {
            "format_version": 1,
            "run": {"central_body": "flat_earth"},
            "setup": {
                "initial_state": {"velocity": {"launch": {"speed": speed, "azimuth": 0,
                                                          "elevation": elevation}}},
                "vehicle": {"mass": mass, "reference_area": 0.01},
                "models": {"gravity": {"type": "constant"}, "atmosphere": {"type": "us1976"},
                           "drag": {"type": "drag_only", "cd": 0.5}},
                "record": {"flight": record},
                "stop": "geo.altitude < 0",
            },
        }

    si = flukt.Simulation.from_dict(config(flukt.convert(120, "kt", "m/s"),
                                           flukt.convert(70, "deg", "rad"),
                                           flukt.convert(10, "lb", "kg"), 0.5))
    given = flukt.Simulation.from_dict(config({"value": 120, "unit": "kt"},
                                              {"value": 70, "unit": "deg"},
                                              {"value": 10, "unit": "lb"},
                                              {"value": 500, "unit": "ms"},
                                              {"geo.altitude": "ft", "aero.airspeed": "kt"}))
    si.run()
    given.run()
    a, b = si.results("flight"), given.results("flight")
    assert np.array_equal(a["time"], b["time"])
    assert np.allclose(b["geo.altitude"], a["geo.altitude"] / 0.3048, rtol=1e-15, atol=0)
    assert np.allclose(b["aero.airspeed"], a["aero.airspeed"] * 3600 / 1852, rtol=1e-15, atol=0)
    assert given.units("flight") == {"time": "s", "geo.altitude": "ft", "aero.airspeed": "kt"}
    assert math.isclose(given.time, si.time, rel_tol=0, abs_tol=0)
