using System;
using MechJebLib.Functions;

namespace FlightPlanner
{
    internal sealed class Resonance
    {
        internal double Periapsis, Apoapsis, Period, ReferencePeriod, RepeatTime, PhaseStep, Circularization;
        internal int Slots;

        internal static Resonance Phasing(double radius, double mu, double atmosphere, double sphereOfInfluence,
            double altitude, int numerator, int denominator)
        {
            ValidateRatio(numerator, denominator);
            var referenceRadius = radius + altitude;
            ValidateOrbit(radius, atmosphere, sphereOfInfluence, referenceRadius, referenceRadius);
            var referencePeriod = 2 * Math.PI * Math.Sqrt(referenceRadius / mu) * referenceRadius;
            var period = referencePeriod * numerator / denominator;
            var semiMajor = SemiMajorAxis(mu, period);
            var oppositeApsis = 2 * semiMajor - referenceRadius;
            var low = Math.Min(referenceRadius, oppositeApsis);
            var high = Math.Max(referenceRadius, oppositeApsis);
            ValidateOrbit(radius, atmosphere, sphereOfInfluence, low, high);
            var divisor = GreatestCommonDivisor(numerator, denominator);
            var phase = 360.0 * (numerator % denominator) / denominator;
            if (phase > 180) phase -= 360;
            return new Resonance
            {
                Periapsis = low - radius, Apoapsis = high - radius, Period = period, ReferencePeriod = referencePeriod,
                RepeatTime = period * (denominator / divisor), Slots = denominator / divisor, PhaseStep = phase,
                Circularization = Math.Abs(Astro.VmagFromVisViva(mu, semiMajor, referenceRadius) -
                    Math.Sqrt(mu / referenceRadius)),
            };
        }

        internal static Resonance Rotation(double radius, double mu, double atmosphere, double sphereOfInfluence,
            double rotationPeriod, int numerator, int denominator)
        {
            ValidateRatio(numerator, denominator);
            if (double.IsNaN(rotationPeriod) || double.IsInfinity(rotationPeriod) || rotationPeriod <= 0)
                throw new ArgumentException("Период вращения тела недоступен.");
            var period = rotationPeriod * numerator / denominator;
            var orbitRadius = SemiMajorAxis(mu, period);
            ValidateOrbit(radius, atmosphere, sphereOfInfluence, orbitRadius, orbitRadius);
            return new Resonance
            {
                Periapsis = orbitRadius - radius, Apoapsis = orbitRadius - radius, Period = period,
                ReferencePeriod = rotationPeriod, RepeatTime = period * (denominator / GreatestCommonDivisor(numerator, denominator)),
            };
        }

        private static double SemiMajorAxis(double mu, double period) => Math.Pow(mu * Math.Pow(period / (2 * Math.PI), 2), 1.0 / 3);

        private static void ValidateRatio(int numerator, int denominator)
        {
            if (numerator <= 0 || denominator <= 0)
                throw new ArgumentException("Обе части отношения периодов должны быть положительными целыми числами.");
        }

        private static void ValidateOrbit(double radius, double atmosphere, double sphereOfInfluence, double low, double high)
        {
            if (double.IsNaN(low) || double.IsInfinity(high) || low <= radius + atmosphere)
                throw new ArgumentException(atmosphere > 0 ? "Перигей должен быть выше границы атмосферы."
                    : "Перигей должен быть выше поверхности.");
            if (high >= sphereOfInfluence)
                throw new ArgumentException("Апогей выходит за пределы сферы влияния тела.");
        }

        private static int GreatestCommonDivisor(int a, int b)
        {
            while (b != 0)
            {
                var remainder = a % b;
                a = b;
                b = remainder;
            }
            return a;
        }
    }
}
