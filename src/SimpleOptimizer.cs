using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;

namespace FlightPlanner
{
    internal static class SimpleOptimizer
    {
        internal sealed class Solution
        {
            internal string CraftName;
            internal Ballistics.Trajectory Ideal;
            internal SimpleAscent.Prediction Profile;
            internal double IntegrationDifference;
            internal string[] Notes;
        }

        internal static Solution Calculate(SimpleAscent.Environment body, SimpleRocket rocket, double range,
            double azimuth, double minimum, double dragArea, int lastStage, CancellationToken token)
        {
            if (lastStage < 0) lastStage = rocket.Engines.Min(engine => engine.Stage);
            if (!rocket.Engines.Any(engine => engine.Stage == lastStage))
                throw new ArgumentException("Последняя ступень должна содержать двигатель текущей сборки.");
            var stopStage = Math.Max(0, rocket.Engines.Where(engine => engine.Stage < lastStage)
                .Select(engine => engine.Stage + 1).DefaultIfEmpty(0).Max());
            var ideal = Ballistics.Calculate(body.Radius, body.Mu, body.LaunchAltitude, body.Rotation,
                body.Latitude, azimuth, range, minimum, token);
            var inclination = ideal.Inclination * (Math.Cos(azimuth * SimpleAscent.Rad) < 0 ? -1 : 1);
            Func<SimpleAscent.Settings, double, bool, SimpleAscent.Prediction> simulate = (settings, step, samples) =>
                SimpleAscent.Simulate(body, rocket, settings, range, azimuth, minimum, dragArea, lastStage, step, samples, token);
            Func<SimpleAscent.Prediction, double> cost = prediction =>
            {
                if (double.IsNaN(prediction.DeltaV) || double.IsNaN(prediction.Miss)) return double.PositiveInfinity;
                var error = prediction.Miss / Math.Max(1000, range);
                var altitude = Math.Max(0, minimum - prediction.PeakAltitude) / Math.Max(100000, minimum);
                return prediction.DeltaV / 100000 + error * 20 + altitude * 20 +
                    (prediction.Entered ? 0 : 100) + (prediction.BeyondRating ? 10 : 0) + (prediction.PoweredEntry ? 10 : 0);
            };
            var candidates = new List<SimpleAscent.Prediction>();
            foreach (var start in new[] { 300.0, 1500.0 })
            foreach (var end in new[] { 45000.0, 110000.0 })
            foreach (var final in new[] { 0.0, 15.0, 30.0 })
            foreach (var shape in new[] { .25, .5, .85 })
            {
                token.ThrowIfCancellationRequested();
                candidates.Add(simulate(new SimpleAscent.Settings
                {
                    Apoapsis = Math.Max(minimum + 1000, ideal.Apogee), Inclination = inclination, StopStage = stopStage,
                    StartAltitude = Math.Max(body.LaunchAltitude + 10, start), StartVelocity = 150,
                    EndAltitude = end, FinalAngle = final, Shape = shape,
                }, 2, false));
            }
            var seeds = candidates.OrderBy(cost).Take(4).ToArray();
            SimpleAscent.Prediction best = null;
            foreach (var seed in seeds)
            {
                var refined = Refine(seed.Settings, body, ideal, minimum, settings => simulate(settings, 1, false), cost, token);
                if (best == null || cost(refined) < cost(best)) best = refined;
            }
            best = Refine(best.Settings, body, ideal, minimum, settings => simulate(settings, .25, false), cost, token);
            best = Aim(best.Settings, ideal, settings => simulate(Round(settings), .0625, false), cost, token);
            var profile = simulate(Round(best.Settings), .0625, true);
            // Re-run the settings actually printed/copied, using a second integration resolution.
            var check = simulate(profile.Settings, .03125, false);
            var difference = SimpleAscent.GroundDifference(body, profile, check);
            profile.Reached = profile.Reached && check.Reached && difference <= profile.Tolerance / 2;
            if (difference > profile.Tolerance / 2)
                profile.Failure = "Профиль чувствителен к шагу интегрирования. Требуется уточнение.";
            if (profile.Reached && (best == null || !best.Reached)) profile.Failure = null;
            return new Solution
            {
                CraftName = rocket.Name, Ideal = ideal, Profile = profile, IntegrationDifference = difference,
                Notes = rocket.Notes,
            };
        }

        private static SimpleAscent.Prediction Refine(SimpleAscent.Settings seed, SimpleAscent.Environment body,
            Ballistics.Trajectory ideal, double minimum, Func<SimpleAscent.Settings, SimpleAscent.Prediction> simulate,
            Func<SimpleAscent.Prediction, double> cost, CancellationToken token)
        {
            var best = simulate(seed);
            var steps = new[] { Math.Max(100000, ideal.Apogee * .4), 3.0, 800.0, 80.0, 40000.0, 12.0, .25 };
            for (int pass = 0; pass < 14; pass++)
            {
                var changed = false;
                for (int dimension = 0; dimension < steps.Length; dimension++)
                {
                    var improvedDimension = false;
                    foreach (var sign in new[] { -1, 1 })
                    {
                        token.ThrowIfCancellationRequested();
                        var settings = best.Settings.Copy();
                        Change(settings, dimension, steps[dimension] * sign);
                        settings.Apoapsis = Math.Max(Math.Max(Ballistics.EntryAltitude + 100, minimum),
                            Math.Min(body.SphereOfInfluence * .5 - body.Radius, settings.Apoapsis));
                        settings.Inclination = Math.Max(-180, Math.Min(180, settings.Inclination));
                        settings.Inclination = (settings.Inclination < 0 ? -1 : 1) *
                            Math.Max(Math.Abs(body.Latitude) / SimpleAscent.Rad, Math.Abs(settings.Inclination));
                        settings.StartAltitude = Math.Max(body.LaunchAltitude + 1, Math.Min(15000, settings.StartAltitude));
                        settings.StartVelocity = Math.Max(20, Math.Min(1000, settings.StartVelocity));
                        settings.EndAltitude = Math.Max(settings.StartAltitude + 1000, Math.Min(400000, settings.EndAltitude));
                        settings.FinalAngle = Math.Max(0, Math.Min(60, settings.FinalAngle));
                        settings.Shape = Math.Max(.1, Math.Min(1, settings.Shape));
                        var prediction = simulate(settings);
                        if (cost(prediction) >= cost(best)) continue;
                        best = prediction;
                        changed = true;
                        improvedDimension = true;
                    }
                    if (!improvedDimension) steps[dimension] *= .5;
                }
                if (!changed || pass % 3 == 2)
                    for (int i = 0; i < steps.Length; i++) steps[i] *= .5;
            }
            return best;
        }

        private static SimpleAscent.Prediction Aim(SimpleAscent.Settings seed, Ballistics.Trajectory ideal,
            Func<SimpleAscent.Settings, SimpleAscent.Prediction> simulate, Func<SimpleAscent.Prediction, double> cost,
            CancellationToken token)
        {
            var best = simulate(seed);
            var steps = new[] { Math.Max(10000, ideal.Apogee * .02), .05 };
            for (int pass = 0; pass < 16; pass++)
            for (int dimension = 0; dimension < steps.Length; dimension++)
            {
                var improved = false;
                foreach (var sign in new[] { -1, 1 })
                {
                    token.ThrowIfCancellationRequested();
                    var settings = best.Settings.Copy();
                    Change(settings, dimension, steps[dimension] * sign);
                    if (settings.Apoapsis <= Ballistics.EntryAltitude) continue;
                    var prediction = simulate(settings);
                    if (cost(prediction) >= cost(best)) continue;
                    best = prediction;
                    improved = true;
                }
                if (!improved || pass % 3 == 2) steps[dimension] *= .5;
            }
            return best;
        }

        private static void Change(SimpleAscent.Settings settings, int dimension, double delta)
        {
            switch (dimension)
            {
                case 0: settings.Apoapsis += delta; break;
                case 1: settings.Inclination += delta; break;
                case 2: settings.StartAltitude += delta; break;
                case 3: settings.StartVelocity += delta; break;
                case 4: settings.EndAltitude += delta; break;
                case 5: settings.FinalAngle += delta; break;
                case 6: settings.Shape += delta; break;
            }
        }

        private static SimpleAscent.Settings Round(SimpleAscent.Settings settings)
        {
            var result = settings.Copy();
            result.Apoapsis = Math.Round(result.Apoapsis, 0);
            result.Inclination = Math.Round(result.Inclination, 3);
            result.StartAltitude = Math.Round(result.StartAltitude, 0);
            result.StartVelocity = Math.Round(result.StartVelocity, 1);
            result.EndAltitude = Math.Round(result.EndAltitude, 0);
            result.FinalAngle = Math.Round(result.FinalAngle, 3);
            result.Shape = Math.Round(result.Shape, 5);
            return result;
        }
    }
}
