using System;
using FlightPlanner;

internal static class ResonanceChecks
{
    private const double Radius = 6371010;
    private const double Mu = 3.9860043543609598e14;
    private const double Atmosphere = 140000;
    private const double SphereOfInfluence = 924000000;

    private static void Main()
    {
        var outer = Resonance.Phasing(Radius, Mu, Atmosphere, SphereOfInfluence, 400000, 4, 3);
        Near(outer.Periapsis, 400000, .01);
        Near(outer.Apoapsis, 3262968.94036, .01);
        Near(outer.Period / outer.ReferencePeriod, 4.0 / 3, 1e-12);
        Near(outer.RepeatTime, 4 * outer.ReferencePeriod, 1e-8);
        Near(outer.PhaseStep, 120, 1e-10);
        Near(outer.Slots, 3, 0);
        Near(outer.Circularization, 642.59426, .001);

        var inner = Resonance.Phasing(Radius, Mu, Atmosphere, SphereOfInfluence, 8000000, 4, 6);
        Near(inner.Apoapsis, 8000000, .01);
        Near(inner.PhaseStep, -120, 1e-10);
        Near(inner.Slots, 3, 0);
        Near(inner.RepeatTime, 2 * inner.ReferencePeriod, 1e-8);
        Near(Resonance.Phasing(Radius, Mu, Atmosphere, SphereOfInfluence, 400000, 1, 1).Circularization, 0, 1e-8);

        const double day = 86164.09053984;
        var synchronous = Resonance.Rotation(Radius, Mu, Atmosphere, SphereOfInfluence, day, 1, 1);
        Near(synchronous.Periapsis, 35793159.41269, .01);
        Near(synchronous.Periapsis, synchronous.Apoapsis, 0);
        Near(synchronous.RepeatTime, day, 0);
        var repeat = Resonance.Rotation(Radius, Mu, Atmosphere, SphereOfInfluence, day, 2, 4);
        Near(repeat.Period, day / 2, 0);
        Near(repeat.RepeatTime, day, 0);
        Rejected(() => Resonance.Phasing(Radius, Mu, Atmosphere, SphereOfInfluence, 400000, 2, 3));
        Rejected(() => Resonance.Phasing(Radius, Mu, Atmosphere, 9000000, 400000, 4, 3));
        Rejected(() => Resonance.Phasing(Radius, Mu, Atmosphere, SphereOfInfluence, 400000, 4, 0));
        Rejected(() => Resonance.Rotation(Radius, Mu, Atmosphere, SphereOfInfluence, 0, 1, 1));
        Console.WriteLine("Resonance checks passed (4:3 and 2:3 phasing, 1:1 and 1:2 rotation, invalid orbits).");
        var circularSpeed = OrbitalSpeed.AtApsides(Radius, Mu, 400000, 400000);
        Near(circularSpeed.periapsis, 7672.592921, .001);
        Near(circularSpeed.apoapsis, circularSpeed.periapsis, 0);
        var ellipticalSpeed = OrbitalSpeed.AtApsides(Radius, Mu, 400000, 1600000);
        Near(ellipticalSpeed.periapsis, 7978.758748, .001);
        Near(ellipticalSpeed.apoapsis, 6777.592208, .001);
        Console.WriteLine("Orbital speeds checked at both apsides for circular 400 km and elliptical 400 × 1600 km.");
    }

    private static void Near(double actual, double expected, double tolerance)
    {
        if (double.IsNaN(actual) || Math.Abs(actual - expected) > tolerance)
            throw new Exception($"Expected {expected} ± {tolerance}, got {actual}.");
    }

    private static void Rejected(Action calculation)
    {
        try { calculation(); }
        catch (ArgumentException) { return; }
        throw new Exception("Expected an invalid resonance to be rejected.");
    }
}
