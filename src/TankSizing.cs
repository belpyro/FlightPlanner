using System;
using System.Collections.Generic;
using System.Linq;

namespace FlightPlanner
{
    internal static class TankSizing
    {
        internal readonly struct Dimensions
        {
            internal readonly double Diameter, Length;
            internal Dimensions(double diameter, double length) { Diameter = diameter; Length = length; }
        }

        internal sealed class Fuel
        {
            internal readonly string Name;
            internal readonly double Ratio, Density;
            internal Fuel(string name, double ratio, double density) { Name = name; Ratio = ratio; Density = density; }
        }

        internal sealed class Definition
        {
            internal string Name, Part;
            internal bool PressureFed;
            internal double Utilization, BaseKg, KgPerLitre, MliKgPerSquareMetre;
            internal double MinDiameter, MaxDiameter, MinLength, MaxLength, MinVolume, MaxVolume;
            internal readonly Dictionary<string, (double utilization, double lining)> Fuels =
                new Dictionary<string, (double utilization, double lining)>(StringComparer.Ordinal);
        }

        internal sealed class Option
        {
            internal string Name, Part;
            internal double Diameter, LitresPerKg, DryBase, DryPerKg, MinimumVolume, MaximumVolume;
            internal double FixedLength, FixedMaxFuel;
            internal bool Tooled;
            internal bool? InstalledTooling;
            internal double[] TooledLengths = Array.Empty<double>();
            internal double ShellPerLitre;
            internal double LitresPerMetre => CylinderLitres(Diameter, 1);
            internal bool FromVab => FixedLength > 0;
            internal double Volume(double fuel) => Math.Max(MinimumVolume, fuel * LitresPerKg);
            internal double Length(double fuel) => FromVab ? FixedLength : Volume(fuel) / LitresPerMetre;
            internal double MaxFuel => FromVab ? FixedMaxFuel : MaximumVolume / LitresPerKg;
            internal bool IsTooled(double length)
            {
                if (Tooled) return true;
                foreach (var known in TooledLengths)
                    if (MatchesTooling(length, known)) return true;
                return false;
            }
        }

        internal sealed class InstalledTank
        {
            internal string Name, Part;
            internal double Diameter, Length, GrossVolume, DryMass;
            internal bool PressureFed;
            internal bool? Tooled;
            internal readonly Dictionary<string, double> Capacity = new Dictionary<string, double>(StringComparer.Ordinal);
        }

        internal sealed class Limits
        {
            internal string Name;
            internal double MinMass, MaxMass = double.PositiveInfinity;
            internal double Diameter = double.PositiveInfinity, Height = double.PositiveInfinity;
            internal readonly List<string> ResourceNames = new List<string>();
            internal readonly List<double> ResourceKg = new List<double>();

            internal LimitViolation[] Violations(double mass, double width, double height, Func<string, double> resourceMass)
            {
                var issues = new List<LimitViolation>();
                if (mass < MinMass) issues.Add(new LimitViolation("Минимальная масса", mass, MinMass, "кг", belowMinimum: true));
                if (mass > MaxMass) issues.Add(new LimitViolation("Максимальная масса", mass, MaxMass, "кг"));
                if (width > Diameter) issues.Add(new LimitViolation("Ширина", width, Diameter, "м"));
                if (height > Height) issues.Add(new LimitViolation("Высота", height, Height, "м"));
                // RP-1 exempts a restricted resource when its mass is at most 0.5% of vehicle mass.
                for (int i = 0; i < ResourceKg.Count; i++)
                {
                    var actual = resourceMass(ResourceNames[i]);
                    if (actual > ResourceKg[i] && actual > .005 * mass)
                        issues.Add(new LimitViolation(ResourceNames[i], actual, ResourceKg[i], "кг"));
                }
                return issues.ToArray();
            }
        }

        internal readonly struct LimitViolation
        {
            internal readonly string Label, Unit;
            internal readonly double Actual, Limit;
            internal readonly bool BelowMinimum;

            internal LimitViolation(string label, double actual, double limit, string unit, bool belowMinimum = false)
            {
                Label = label;
                Actual = actual;
                Limit = limit;
                Unit = unit;
                BelowMinimum = belowMinimum;
            }
        }

        internal sealed class Rules
        {
            internal readonly Limits Pad = new Limits();
            internal Definition[] Definitions = Array.Empty<Definition>();
            internal InstalledTank[] Installed = Array.Empty<InstalledTank>();
            internal readonly Dictionary<string, Dimensions[]> Tooling = new Dictionary<string, Dimensions[]>(StringComparer.Ordinal);
            internal double PayloadHeight, PayloadDiameter, OtherDryMass, PreferredDiameter;
        }

        internal static double CylinderLitres(double diameter, double length) => 250 * Math.PI * diameter * diameter * length;
        private static bool MatchesTooling(double dimension, double known) => dimension >= .96 * known && dimension <= 1.04 * known;

        // Units mirror the RealFuels formula, with mass expressed in kilograms.
        internal static double DryMass(double baseKg, double kgPerLitre, double baseVolume, double liningKg,
            double mliKg, double multiplier) => (baseKg + kgPerLitre * baseVolume + mliKg < 0)
            ? 0 : (baseKg + kgPerLitre * baseVolume + liningKg + mliKg) * multiplier;

        internal static Option[] Options(Rules rules, IReadOnlyList<Fuel> fuels, bool pressureFed, double engineDiameter)
        {
            if (fuels.Count == 0) return Array.Empty<Option>();
            var kgPerRatio = fuels.Sum(fuel => fuel.Ratio * fuel.Density);
            if (!(kgPerRatio > 0)) return Array.Empty<Option>();
            var options = new List<Option>();
            foreach (var tank in rules.Installed)
            {
                if (tank.Diameter < engineDiameter || pressureFed && !tank.PressureFed ||
                    fuels.Any(fuel => !tank.Capacity.ContainsKey(fuel.Name))) continue;
                // Existing RealFuels compartments keep their configured capacity and dry mass at partial fill.
                var maxFuel = fuels.Min(fuel => tank.Capacity[fuel.Name] / fuel.Ratio) * kgPerRatio;
                if (!(maxFuel > 0)) continue;
                options.Add(new Option
                {
                    Name = tank.Name, Part = tank.Part, Diameter = tank.Diameter, FixedLength = tank.Length,
                    DryBase = tank.DryMass, MinimumVolume = tank.GrossVolume, FixedMaxFuel = maxFuel,
                    Tooled = tank.Tooled == true, InstalledTooling = tank.Tooled,
                });
            }
            foreach (var def in rules.Definitions)
            {
                if (pressureFed && !def.PressureFed || fuels.Any(fuel => !def.Fuels.ContainsKey(fuel.Name))) continue;
                var grossPerKg = fuels.Sum(fuel => fuel.Ratio / def.Fuels[fuel.Name].utilization) / kgPerRatio / def.Utilization;
                var liningPerKg = fuels.Sum(fuel => fuel.Ratio / def.Fuels[fuel.Name].utilization *
                    def.Fuels[fuel.Name].lining) / kgPerRatio;
                var maxDiameter = def.MaxDiameter;
                var maxLength = def.MaxLength;
                var minimumDiameter = Math.Max(def.MinDiameter, engineDiameter);
                if (maxDiameter < minimumDiameter || maxLength < def.MinLength) continue;
                var preferred = Math.Max(.3, Math.Ceiling(minimumDiameter * 10) / 10);
                var diameters = new[] { preferred, Math.Max(preferred, rules.PreferredDiameter), preferred * 1.5,
                    Math.Min(maxDiameter, Math.Max(preferred * 2, 2)), rules.Pad.Diameter };
                if (!rules.Tooling.TryGetValue(def.Name, out var sizes)) sizes = Array.Empty<Dimensions>();
                foreach (var diameter in diameters.Distinct())
                    AddOption(options, def, diameter, def.MinLength, maxLength, grossPerKg, liningPerKg, minimumDiameter, maxDiameter,
                        sizes.Where(size => MatchesTooling(diameter, size.Diameter)).Select(size => size.Length).ToArray());
                foreach (var size in sizes)
                    if (size.Length >= def.MinLength && size.Length <= maxLength)
                        AddOption(options, def, size.Diameter, size.Length, size.Length, grossPerKg, liningPerKg,
                            minimumDiameter, maxDiameter, Array.Empty<double>(), tooled: true);
            }
            return options.ToArray();
        }

        private static void AddOption(List<Option> choices, Definition definition, double diameter, double minLength,
            double maxLength, double litresPerKg, double liningPerKg, double minimumDiameter, double maximumDiameter,
            double[] tooledLengths, bool tooled = false)
        {
            if (!(diameter >= minimumDiameter && diameter <= maximumDiameter && diameter > 0) || double.IsInfinity(diameter)) return;
            var minVolume = Math.Max(definition.MinVolume, CylinderLitres(diameter, minLength));
            var maxVolume = Math.Min(definition.MaxVolume, CylinderLitres(diameter, maxLength));
            if (maxVolume < minVolume || !(maxVolume > 0)) return;
            if (tooled && maxVolume < CylinderLitres(diameter, minLength)) return;
            // A cylinder's exterior area has a fixed contribution from its ends and a linear contribution from the wall.
            var endMass = .5 * Math.PI * diameter * diameter * definition.MliKgPerSquareMetre;
            var shellPerLitre = definition.KgPerLitre + .004 / diameter * definition.MliKgPerSquareMetre;
            choices.Add(new Option
            {
                Name = definition.Name, Part = definition.Part, Diameter = diameter,
                DryBase = definition.BaseKg + endMass, DryPerKg = liningPerKg, LitresPerKg = litresPerKg,
                MinimumVolume = minVolume, MaximumVolume = maxVolume, Tooled = tooled,
                ShellPerLitre = shellPerLitre, TooledLengths = tooledLengths,
            });
        }
    }
}
