using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using MechJebLib.FuelFlowSimulation;

namespace FlightPlanner
{
    internal static class SizingTrajectory
    {
        internal sealed class Selection
        {
            internal StageSizing Sizing;
            internal readonly Dictionary<StageSizing.Scheme, (Result result, string error)> Profiles =
                new Dictionary<StageSizing.Scheme, (Result result, string error)>();
        }

        internal static Selection Optimize(Site site, Target target, double reservePercent, double? reference,
            Func<double?, StageSizing> generate, CancellationToken token)
        {
            var selection = new Selection();
            var first = generate(null);
            var budgets = new List<double>();
            var batch = first;
            const int maxPasses = 4;
            for (var pass = 0; pass < maxPasses; pass++)
            {
                budgets.Add(batch.Budget);
                foreach (var scheme in batch.TwoStageOptions.Concat(batch.ThreeStageOptions))
                {
                    token.ThrowIfCancellationRequested();
                    if (selection.Profiles.Keys.Any(previous => SameBuild(scheme, previous))) continue;
                    try { selection.Profiles.Add(scheme, (Calculate(site, target, scheme, token), null)); }
                    catch (InvalidOperationException ex) { selection.Profiles.Add(scheme, (null, ex.Message)); }
                }
                if (pass + 1 == maxPasses) break;
                var margin = 1 + reservePercent / 100;
                var next = new List<double>();
                foreach (var count in new[] { 2, 3 })
                {
                    var candidate = Ranked(selection, count, reservePercent).FirstOrDefault(scheme =>
                    {
                        var profile = selection.Profiles[scheme].result;
                        return profile?.MatchedOrbit == true && !double.IsNaN(profile.TerminalReserve) &&
                            !double.IsInfinity(profile.TerminalReserve);
                    });
                    if (candidate == null) continue;
                    var result = selection.Profiles[candidate].result;
                    var capacity = candidate.Stages.Sum(stage => stage.DeltaV);
                    var correction = StageSizing.ReserveDeltaV(result.Required, reservePercent) - result.TerminalReserve;
                    next.Add(capacity + Math.Max(-1000, Math.Min(1000, correction)));
                }
                if (reference.HasValue) next.Add(reference.Value * margin);
                if (!selection.Profiles.Any(pair => Rank(pair.Key, pair.Value.result, reservePercent) == 0))
                    next.AddRange(new[] { 350, 650, 1000, 1350 }.Select(offset => first.Budget + offset));
                var budget = next.Select(value => Math.Round(value / 100) * 100).FirstOrDefault(value =>
                    value >= first.Budget - 1600 && budgets.All(previous => Math.Abs(previous - value) >= 95));
                if (budget <= 0) break;
                batch = generate(budget / margin);
            }
            selection.Sizing = new StageSizing(first.Budget, first.EngineCount, Shortlist(selection, 2, reservePercent),
                Shortlist(selection, 3, reservePercent));
            return selection;
        }

        private static bool SameBuild(StageSizing.Scheme left, StageSizing.Scheme right) =>
            left.Stages.Length == right.Stages.Length && left.Stages.Zip(right.Stages, (a, b) =>
                StageSizing.SameHardware(a, b) && Math.Abs(a.PropellantMass - b.PropellantMass) < 1 &&
                Math.Abs(a.TankMass - b.TankMass) < 1 && Math.Abs(a.StackWidth - b.StackWidth) < .01).All(same => same);

        private static IEnumerable<StageSizing.Scheme> Ranked(Selection selection, int count, double reservePercent) =>
            selection.Profiles.Keys.Where(scheme => scheme.Stages.Length == count)
                .OrderBy(scheme => Rank(scheme, selection.Profiles[scheme].result, reservePercent))
                .ThenBy(scheme => scheme.Stages[0].WidthOverrun).ThenBy(scheme => scheme.LaunchMass);

        private static IEnumerable<StageSizing.Scheme> Shortlist(Selection selection, int count, double reservePercent)
        {
            var shortlist = new List<StageSizing.Scheme>();
            foreach (var scheme in Ranked(selection, count, reservePercent))
            {
                if (shortlist.Any(other => scheme.Stages.Zip(other.Stages, StageSizing.SameHardware).All(same => same))) continue;
                shortlist.Add(scheme);
                if (shortlist.Count == StageSizing.VariantCount) break;
            }
            return shortlist;
        }

        private static int Rank(StageSizing.Scheme scheme, Result result, double reservePercent)
        {
            if (result?.MatchedOrbit != true) return 3;
            if (!result.HasFuel || !WithinRatedBurn(scheme, result)) return 2;
            return HasReserve(result, reservePercent) && HasRatedBurnTimes(scheme) ? 0 : 1;
        }

        internal static bool HasReserve(Result result, double reservePercent) =>
            result.TerminalReserve + 1 >= StageSizing.ReserveDeltaV(result.Required, reservePercent);

        internal static bool WithinRatedBurn(StageSizing.Scheme scheme, Result result) => result.Stages.All(leg =>
            leg.Seconds <= (scheme.Stages[scheme.Stages.Length - leg.Stage - 1].Motor.BurnLimit ?? double.PositiveInfinity));

        internal static bool HasRatedBurnTimes(StageSizing.Scheme scheme) => scheme.Stages.All(stage => stage.Motor.BurnLimit.HasValue);

        internal static Result Calculate(Site site, Target target, StageSizing.Scheme scheme, CancellationToken token)
        {
            target = target.WithApsides(target.Periapsis, target.Apoapsis);
            target.LastStage = 0;
            target.Fixed = new List<int>(target.Fixed);
            var vacuum = new List<FuelStats>(scheme.Stages.Length);
            var atmosphere = new List<FuelStats>(scheme.Stages.Length);
            for (int index = scheme.Stages.Length - 1; index >= 0; index--)
            {
                var stage = scheme.Stages[index];
                var number = scheme.Stages.Length - index - 1;
                vacuum.Add(Stats(stage, number, stage.Motor.VacuumIsp, stage.Motor.VacuumThrust));
                atmosphere.Add(Stats(stage, number, stage.Motor.SeaIsp, stage.Motor.SeaThrust));
                if (stage.Motor.FixedPropellant > 0) target.Fixed.Add(number);
            }
            return Planner.Calculate(site, target, vacuum, atmosphere, token);
        }

        private static FuelStats Stats(StageSizing.Stage stage, int number, double isp, double newtons)
        {
            var start = stage.IgnitionMass / 1000;
            var end = (stage.CarriedMass + stage.DryMass) / 1000;
            var thrust = newtons * stage.Count / 1000;
            // Keep guidance above the throttle that can empty the stage within its continuous burn rating.
            var ratedThrottle = stage.Motor.BurnLimit.HasValue ? Math.Min(1, stage.Burn / stage.Motor.BurnLimit.Value) : 0;
            return new FuelStats
            {
                KSPStage = number, StartMass = start, EndMass = end, Isp = isp,
                DeltaV = stage.AvailableDeltaV(isp), DeltaTime = stage.Burn,
                MaxThrust = thrust, Thrust = thrust, MinThrust = thrust * Math.Max(stage.Motor.MinimumThrottle, ratedThrottle),
                ControllableMass = double.PositiveInfinity,
            };
        }

        internal static double LateralTwr(double twr, double degrees) => twr * Math.Sin(degrees * Site.Rad);
    }
}
