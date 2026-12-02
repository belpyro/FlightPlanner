using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using MechJebLib.Functions;

namespace FlightPlanner
{
    internal sealed class StageSizing
    {
        internal const double AscentLossAllowance = 1700;
        internal const double StandardGravity = 9.80665;
        private const int MaxEnginesPerStage = 4;
        private const int DeltaVStep = 100;
        private const int MinimumStageDeltaV = 400;
        internal const int VariantCount = 3;

        internal sealed class Engine
        {
            internal readonly string Name, Propellants;
            internal string PartName, Configuration, EngineId;
            internal bool FromVab;
            internal readonly double Mass, VacuumThrust, SeaThrust, VacuumIsp, SeaIsp;
            internal readonly double FixedPropellant, BurnMultiplier, IgnitionThrustFraction;
            internal readonly double? BurnLimit;
            internal readonly bool AirStart, PressureFed;
            internal readonly double Diameter, Length;
            internal readonly double Gimbal, MinimumThrottle;
            internal readonly TankSizing.Fuel[] Mixture;
            internal readonly bool? Purchased;

            internal Engine(string name, string propellants, double mass, double vacuumThrust, double seaThrust,
                double vacuumIsp, double seaIsp, double? burnLimit, bool airStart, bool pressureFed,
                TankSizing.Fuel[] mixture, double diameter, double length, bool? purchased = null, double fixedPropellant = 0, double burnMultiplier = 1,
                double ignitionThrustFraction = 1, double gimbal = 0, double minimumThrottle = 1)
            {
                Name = name;
                Propellants = propellants;
                Mass = mass;
                VacuumThrust = vacuumThrust;
                SeaThrust = seaThrust;
                VacuumIsp = vacuumIsp;
                SeaIsp = seaIsp;
                BurnLimit = burnLimit;
                AirStart = airStart;
                PressureFed = pressureFed;
                Mixture = mixture;
                Diameter = diameter;
                Length = length;
                Purchased = purchased;
                FixedPropellant = fixedPropellant;
                BurnMultiplier = burnMultiplier;
                IgnitionThrustFraction = ignitionThrustFraction;
                Gimbal = gimbal;
                MinimumThrottle = minimumThrottle;
            }
        }

        internal sealed class Stage
        {
            internal readonly Engine Motor;
            internal readonly int Count;
            internal readonly double DeltaV, EffectiveIsp, DryMass, PropellantMass, CarriedMass, Burn, InitialTwr, FinalTwr, IgnitionMass;
            internal readonly TankSizing.Option Tank;
            internal readonly double TankMass, StackHeight, StackWidth, WidthOverrun;
            internal readonly bool TankTooled;
            internal readonly int NewTooling;
            internal double AvailableDeltaV(double isp) => isp * StandardGravity * Math.Log(IgnitionMass / (CarriedMass + DryMass));

            internal Stage(Engine motor, int count, double deltaV, double effectiveIsp, double dryMass,
                double propellantMass, double carriedMass, double burn, double initialTwr, double finalTwr,
                TankSizing.Option tank, double tankMass, double stackHeight, double stackWidth, double widthOverrun, bool tankTooled, int newTooling)
            {
                Motor = motor;
                Count = count;
                DeltaV = deltaV;
                EffectiveIsp = effectiveIsp;
                DryMass = dryMass;
                PropellantMass = propellantMass;
                CarriedMass = carriedMass;
                Burn = burn;
                InitialTwr = initialTwr;
                FinalTwr = finalTwr;
                IgnitionMass = carriedMass + dryMass + propellantMass;
                Tank = tank;
                TankMass = tankMass;
                StackHeight = stackHeight;
                StackWidth = stackWidth;
                WidthOverrun = widthOverrun;
                TankTooled = tankTooled;
                NewTooling = newTooling;
            }
        }

        internal sealed class Scheme
        {
            internal readonly Stage[] Stages;
            internal readonly double LaunchMass;
            internal TankSizing.LimitViolation[] PadViolations { get; private set; } = Array.Empty<TankSizing.LimitViolation>();

            internal Scheme(Stage[] stages)
            {
                Stages = stages;
                LaunchMass = stages[0].IgnitionMass;
            }

            internal void CheckPad(TankSizing.Rules rules)
            {
                PadViolations = rules.Pad.Violations(LaunchMass, Stages[0].StackWidth, Stages[0].StackHeight, FuelMass);
            }

            private double FuelMass(string name)
            {
                var mass = 0d;
                foreach (var stage in Stages)
                {
                    var mixture = stage.Motor.Mixture;
                    var total = mixture.Sum(fuel => fuel.Ratio * fuel.Density);
                    if (total > 0) mass += stage.PropellantMass *
                        mixture.Where(fuel => fuel.Name == name).Sum(fuel => fuel.Ratio * fuel.Density) / total;
                }
                return mass;
            }
        }

        private sealed class MotorOption
        {
            internal readonly Engine Engine;
            internal readonly int Count;
            internal readonly double Isp, SecondsPerKg, HardwareMass, InitialThrust, VacuumThrust, MinimumTwr;
            internal readonly double FixedPropellant, Width;
            internal readonly TankSizing.Option Tank;

            internal MotorOption(Engine engine, int count, bool first, bool final, bool atmosphere, TankSizing.Option tank,
                double otherDryMass)
            {
                Engine = engine;
                Count = count;
                Isp = engine.VacuumIsp;
                VacuumThrust = count * engine.VacuumThrust;
                InitialThrust = (first && atmosphere ? count * engine.SeaThrust : VacuumThrust) * engine.IgnitionThrustFraction;
                SecondsPerKg = StandardGravity * engine.VacuumIsp / VacuumThrust * engine.BurnMultiplier;
                FixedPropellant = count * engine.FixedPropellant;
                HardwareMass = count * engine.Mass + otherDryMass;
                Tank = tank;
                Width = Math.Max(ClusterWidth(engine, count), tank?.Diameter ?? 0);
                MinimumTwr = first ? 1.05 : final ? .35 : .55;
            }
        }

        private struct StageFit
        {
            internal MotorOption Option;
            internal double RatioMinusOne, PropellantPerKg;
        }

        internal readonly double Budget;
        internal readonly int EngineCount;
        internal readonly Scheme[] TwoStageOptions, ThreeStageOptions;
        internal Scheme TwoStages => TwoStageOptions.FirstOrDefault();
        internal Scheme ThreeStages => ThreeStageOptions.FirstOrDefault();
        internal static double ReserveDeltaV(double required, double percent) => required * percent / 100;

        internal StageSizing(double budget, int engineCount, IEnumerable<Scheme> twoStages, IEnumerable<Scheme> threeStages)
        {
            Budget = budget;
            EngineCount = engineCount;
            TwoStageOptions = twoStages.ToArray();
            ThreeStageOptions = threeStages.ToArray();
        }

        internal static StageSizing Estimate(double payload, double radius, double mu, double atmosphere, double sphere,
            double rotationPeriod, double altitude, double latitude, double pe, double ap, double inclination,
            double reservePercent, IReadOnlyList<Engine> engines, TankSizing.Rules tanks, CancellationToken token = default,
            double? referenceDeltaV = null)
        {
            if (!Finite(payload) || payload <= 0 || !Finite(reservePercent) || reservePercent < 0 || reservePercent > 100)
                throw new ArgumentException("Масса нагрузки должна быть положительной, запас Δv — от 0 до 100%.");
            if (!Finite(pe) || pe <= Math.Max(0, atmosphere) || pe <= altitude)
                throw new ArgumentException("Перигей должен быть выше площадки и границы атмосферы.");
            if (!Finite(ap) || ap < pe || ap >= sphere - radius)
                throw new ArgumentException("Апогей должен быть не ниже перигея и внутри сферы влияния.");
            var minimumInclination = Math.Abs(latitude);
            if (!Finite(inclination) || inclination < minimumInclination - 1e-6 ||
                inclination > 180 - minimumInclination + 1e-6)
                throw new ArgumentException($"Для прямого выведения с этой площадки задай наклонение {minimumInclination:F2}–{180 - minimumInclination:F2}°.");

            var startRadius = radius + altitude;
            var apoapsis = radius + ap;
            var transferAxis = (startRadius + apoapsis) / 2;
            var targetAxis = (radius + pe + apoapsis) / 2;
            var speedAtStart = Astro.VmagFromVisViva(mu, transferAxis, startRadius);
            var insertion = Astro.VmagFromVisViva(mu, targetAxis, apoapsis) -
                Astro.VmagFromVisViva(mu, transferAxis, apoapsis);
            // Projection of the rotating launch site's velocity onto the departure direction in the target plane.
            var rotation = rotationPeriod > 0 ? 2 * Math.PI * startRadius / rotationPeriod * Math.Cos(inclination * Math.PI / 180) : 0;
            var required = referenceDeltaV ?? (speedAtStart + insertion - rotation + AscentLossAllowance);
            var budget = required + ReserveDeltaV(required, reservePercent);
            if (!referenceDeltaV.HasValue) budget = Math.Ceiling(budget);
            if (!Finite(budget) || budget <= 0)
                throw new ArgumentException("Не удалось оценить бюджет Δv для заданной орбиты.");
            var surfaceGravity = mu / (startRadius * startRadius);
            var boosters = Options(engines, true, false, atmosphere > 0, tanks);
            var middle = Options(engines, false, false, atmosphere > 0, tanks);
            var final = Options(engines, false, true, atmosphere > 0, tanks);
            var result = Search(payload, budget, surfaceGravity, engines.Count, boosters, middle, final, atmosphere > 0,
                tanks, tanks.Pad.Diameter, token);
            // Width priority changes the beam order. Fill open slots from the search without that priority.
            if (!Finite(tanks.Pad.Diameter) ||
                result.TwoStageOptions.Length == VariantCount && result.ThreeStageOptions.Length == VariantCount)
                return result;
            var fallback = Search(payload, budget, surfaceGravity, engines.Count, boosters, middle, final, atmosphere > 0,
                tanks, double.PositiveInfinity, token);
            return new StageSizing(budget, engines.Count,
                FillVariants(result.TwoStageOptions, fallback.TwoStageOptions, tanks.Pad.Diameter),
                FillVariants(result.ThreeStageOptions, fallback.ThreeStageOptions, tanks.Pad.Diameter));
        }

        private static IEnumerable<Scheme> FillVariants(Scheme[] preferred, Scheme[] fallback, double widthLimit)
        {
            if (preferred.Length == VariantCount) return preferred;
            var results = new List<Scheme>(VariantCount);
            var ranked = preferred.Concat(fallback).OrderBy(scheme => Math.Max(0, scheme.Stages[0].StackWidth - widthLimit))
                .ThenBy(scheme => scheme.LaunchMass).ThenBy(scheme => scheme.Stages[0].NewTooling)
                .ThenBy(scheme => scheme.Stages[0].StackWidth);
            foreach (var candidate in ranked)
            {
                if (results.Count == VariantCount) break;
                if (!results.Any(scheme => scheme.Stages.Zip(candidate.Stages, SameMotor).All(same => same)))
                    results.Add(candidate);
            }
            return results;
        }

        private static MotorOption[] Options(IReadOnlyList<Engine> engines, bool first, bool final, bool atmosphere, TankSizing.Rules rules)
        {
            var result = new List<MotorOption>();
            foreach (var engine in engines)
            {
                if (first ? atmosphere && engine.SeaThrust <= 0 : !engine.AirStart) continue;
                for (int count = 1; count <= MaxEnginesPerStage; count++)
                {
                    if (engine.FixedPropellant > 0)
                        result.Add(new MotorOption(engine, count, first, final, atmosphere, null, rules.OtherDryMass));
                    else
                        foreach (var tank in TankSizing.Options(rules, engine.Mixture, engine.PressureFed, ClusterWidth(engine, count)))
                            result.Add(new MotorOption(engine, count, first, final, atmosphere, tank, rules.OtherDryMass));
                }
            }
            return result.ToArray();
        }

        private static double ClusterWidth(Engine engine, int count) => engine.Diameter * (count == 1 ? 1 : 2);

        private static StageSizing Search(double payload, double budget, double gravity, int engineCount,
            MotorOption[] boosters, MotorOption[] middle, MotorOption[] final, bool atmosphere, TankSizing.Rules rules,
            double widthLimit, CancellationToken token)
        {
            var two = new List<Scheme>(VariantCount);
            var three = new List<Scheme>(VariantCount);
            if (boosters.Length == 0 || final.Length == 0)
                return new StageSizing(budget, engineCount, two, three);

            // Enumerate Δv allocations without prescribing percentages. Use finer bins for small budgets.
            var step = Math.Max(10, (int)Math.Min(DeltaVStep, budget / 40));
            var minimumDeltaV = Math.Min(MinimumStageDeltaV, 4 * step);
            // Keep a distinct atmospheric ascent segment before modeling the upper engines in vacuum.
            var firstMinimum = atmosphere ? Math.Max(minimumDeltaV, Math.Min(1200, budget * .18)) : minimumDeltaV;
            var middleFits = new Dictionary<double, StageFit[]>();
            var boosterFits = new Dictionary<double, StageFit[]>();
            var lastChoices = new Stage[VariantCount];
            var middleChoices = new Stage[VariantCount];
            var firstChoices = new Stage[VariantCount];
            for (double lastDeltaV = minimumDeltaV; lastDeltaV <= budget - firstMinimum; lastDeltaV += step)
            {
                token.ThrowIfCancellationRequested();
                FindStages(BuildFits(final, lastDeltaV), payload, rules.PayloadHeight, rules.PayloadDiameter, 0,
                    lastDeltaV, gravity, step, widthLimit, lastChoices);
                foreach (var last in lastChoices)
                {
                    if (last == null) break;
                    var remaining = budget - last.DeltaV;
                    AddBoosters(two, boosters, boosterFits, firstChoices, last, null, remaining, firstMinimum, gravity, step, widthLimit);
                    for (double middleDeltaV = minimumDeltaV; middleDeltaV <= remaining - firstMinimum; middleDeltaV += step)
                    {
                        FindStages(FitsFor(middle, middleFits, middleDeltaV), last.IgnitionMass, last.StackHeight, last.StackWidth,
                            last.NewTooling, middleDeltaV, gravity, step, widthLimit, middleChoices);
                        foreach (var second in middleChoices)
                        {
                            if (second == null) break;
                            AddBoosters(three, boosters, boosterFits, firstChoices, last, second,
                                remaining - second.DeltaV, firstMinimum, gravity, step, widthLimit);
                        }
                    }
                }
            }
            foreach (var scheme in two.Concat(three)) scheme.CheckPad(rules);
            return new StageSizing(budget, engineCount, two, three);
        }

        private static void AddBoosters(List<Scheme> schemes, MotorOption[] options, Dictionary<double, StageFit[]> cache,
            Stage[] firstChoices, Stage last, Stage middle, double deltaV, double minimum, double gravity, double step, double widthLimit)
        {
            if (deltaV < minimum) return;
            // A fixed-grain upper stage produces a continuous, off-grid remainder. Cache only the regular grid.
            var onGrid = last.Motor.FixedPropellant <= 0 && (middle == null || middle.Motor.FixedPropellant <= 0);
            var fits = onGrid ? FitsFor(options, cache, deltaV) : BuildFits(options, deltaV);
            var above = middle ?? last;
            FindStages(fits, above.IgnitionMass, above.StackHeight, above.StackWidth, above.NewTooling,
                deltaV, gravity, step, widthLimit, firstChoices);
            foreach (var first in firstChoices)
            {
                if (first == null || schemes.Count == VariantCount && !Better(first, schemes[VariantCount - 1].Stages[0])) break;
                var existing = schemes.FindIndex(scheme => SameMotor(scheme.Stages[0], first) &&
                    SameMotor(scheme.Stages[scheme.Stages.Length - 1], last) &&
                    (middle == null || SameMotor(scheme.Stages[1], middle)));
                if (existing >= 0)
                {
                    if (!Better(first, schemes[existing].Stages[0])) continue;
                    schemes.RemoveAt(existing);
                }
                var insert = schemes.FindIndex(scheme => Better(first, scheme.Stages[0]));
                var stages = middle == null ? new[] { first, last } : new[] { first, middle, last };
                schemes.Insert(insert < 0 ? schemes.Count : insert, new Scheme(stages));
                if (schemes.Count > VariantCount) schemes.RemoveAt(VariantCount);
            }
        }

        internal static bool SameHardware(Stage first, Stage second) =>
            first.Count == second.Count && first.Motor == second.Motor && first.Tank?.Name == second.Tank?.Name &&
            first.Tank?.Part == second.Tank?.Part;

        private static bool SameMotor(Stage first, Stage second) => SameHardware(first, second) &&
            first.TankTooled == second.TankTooled && first.Tank?.FromVab == second.Tank?.FromVab;

        private static bool Better(Stage first, Stage second) =>
            Better(first.WidthOverrun, first.NewTooling, first.IgnitionMass, first.StackWidth, second);

        private static bool Better(double overrun, int newTooling, double ignition, double width, Stage other)
        {
            if (other == null) return true;
            if (overrun != other.WidthOverrun) return overrun < other.WidthOverrun;
            if (ignition != other.IgnitionMass) return ignition < other.IgnitionMass;
            if (newTooling != other.NewTooling) return newTooling < other.NewTooling;
            return width < other.StackWidth;
        }

        private static StageFit[] FitsFor(MotorOption[] options, Dictionary<double, StageFit[]> cache, double deltaV)
        {
            if (!cache.TryGetValue(deltaV, out var fits)) cache.Add(deltaV, fits = BuildFits(options, deltaV));
            return fits;
        }

        private static StageFit[] BuildFits(MotorOption[] options, double deltaV)
        {
            var fits = new List<StageFit>(options.Length);
            foreach (var option in options)
            {
                var ratioMinusOne = Math.Exp(deltaV / (option.Isp * StandardGravity)) - 1;
                var denominator = 1 - (option.Tank?.DryPerKg ?? 0) * ratioMinusOne;
                if (denominator <= 0) continue;
                fits.Add(new StageFit { Option = option, PropellantPerKg = ratioMinusOne / denominator, RatioMinusOne = ratioMinusOne });
            }
            return fits.ToArray();
        }

        private static void FindStages(StageFit[] fits, double carried, double heightAbove, double widthAbove, int toolingAbove,
            double deltaV, double gravity, double step, double widthLimit, Stage[] best)
        {
            Array.Clear(best, 0, best.Length);
            foreach (var fit in fits)
            {
                var option = fit.Option;
                var adjustable = option.FixedPropellant <= 0;
                var propellant = option.FixedPropellant;
                var tankMass = 0d;
                var height = heightAbove + option.Engine.Length;
                var width = Math.Max(widthAbove, option.Width);
                var overrun = Math.Max(0, width - widthLimit);
                var newTooling = toolingAbove;
                var tankTooled = false;
                if (adjustable)
                {
                    var tank = option.Tank;
                    var baseMass = carried + option.HardwareMass + tank.DryBase;
                    propellant = (baseMass + tank.ShellPerLitre * tank.MinimumVolume) * fit.PropellantPerKg;
                    if (propellant * tank.LitresPerKg > tank.MinimumVolume)
                    {
                        var denominator = 1 - (tank.DryPerKg + tank.ShellPerLitre * tank.LitresPerKg) * fit.RatioMinusOne;
                        if (denominator <= 0) continue;
                        propellant = baseMass * fit.RatioMinusOne / denominator;
                    }
                    if (propellant > tank.MaxFuel) continue;
                    tankMass = tank.DryBase + tank.ShellPerLitre * tank.Volume(propellant) +
                        tank.DryPerKg * propellant;
                    var length = tank.Length(propellant);
                    height += length;
                    tankTooled = tank.IsTooled(length);
                    if (!tankTooled && (!tank.FromVab || tank.InstalledTooling == false)) newTooling++;
                }
                var burn = propellant * option.SecondsPerKg;
                if (burn > option.Engine.BurnLimit) continue;
                var dry = option.HardwareMass + tankMass;
                var burnout = carried + dry;
                var ignition = burnout + propellant;
                if (!Finite(ignition) || !Better(overrun, newTooling, ignition, width, best[best.Length - 1])) continue;
                var initialTwr = option.InitialThrust / (ignition * gravity);
                var finalTwr = option.VacuumThrust / (burnout * gravity);
                if (initialTwr < option.MinimumTwr || finalTwr > 8) continue;
                var actual = adjustable ? deltaV : option.Isp * StandardGravity * Math.Log(ignition / burnout);
                if (actual < deltaV || actual >= deltaV + step) continue;
                var index = 0;
                // Keep a single representative of the same motor and tank type in the shortlist.
                for (int i = 0; i < best.Length && best[i] != null; i++)
                {
                    var previous = best[i];
                    if (previous.Count != option.Count || previous.Motor != option.Engine ||
                        previous.Tank?.Name != option.Tank?.Name || previous.Tank?.FromVab != option.Tank?.FromVab ||
                        previous.TankTooled != tankTooled) continue;
                    if (!Better(overrun, newTooling, ignition, width, previous))
                    {
                        index = best.Length;
                        break;
                    }
                    for (int j = i; j < best.Length - 1; j++) best[j] = best[j + 1];
                    best[best.Length - 1] = null;
                    break;
                }
                while (index < best.Length && !Better(overrun, newTooling, ignition, width, best[index])) index++;
                if (index == best.Length) continue;
                for (int i = best.Length - 1; i > index; i--) best[i] = best[i - 1];
                best[index] = new Stage(option.Engine, option.Count, actual, option.Isp, dry, propellant, carried,
                    burn, initialTwr, finalTwr, option.Tank, tankMass, height, width, overrun, tankTooled, newTooling);
            }
        }

        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);

        internal static double? RatedBurnLimit(params double?[] ratings)
        {
            return ratings.Where(value => value.HasValue && value.Value > 0 && Finite(value.Value)).Min();
        }
    }
}
