using System;
using System.Collections.Generic;
using System.Linq;
using FlightPlanner;

internal static class StageSizingChecks
{
    // Parameters from the RO configuration cache. This fixture represents unlocked options for the solver,
    // independent of which upgrades are purchased in the current save.
    private static readonly StageSizing.Engine[] Catalog =
    {
        Motor("LR43-NA-3", 870, 756.8, 278, 245, 135, airStart: false),
        Motor("S-3D", 945, 766.34, 288, 248, 182, airStart: false),
        Motor("XLR35-RM-1", 185, 37.56, 234.4, 211, 220, fuels: "Ethanol75 + LqdOxygen"),
        Motor("AJ10-37", 84, 33.8, 271, 122, 115, pressureFed: true, fuels: "UDMH + IWFNA"),
        Motor("LR91-AJ-3", 590, 358.54, 312.5, 210, 160),
        Motor("RL10A-1", 131.1, 65.6, 422, 182, 430, hydrogen: true, fuels: "LqdHydrogen + LqdOxygen", purchased: false),
    };

    private static StageSizing.Engine Motor(string name, double kg, double kilonewtons, double vacuumIsp,
        double seaIsp, double? seconds, bool airStart = true, bool pressureFed = false, bool hydrogen = false,
        string fuels = "RP-1 + LqdOxygen", bool? purchased = null) =>
        new StageSizing.Engine(name, fuels, kg, kilonewtons * 1000, kilonewtons * 1000 * seaIsp / vacuumIsp,
            vacuumIsp, seaIsp, seconds, airStart, pressureFed, Mixture(fuels, hydrogen), .7, 1, purchased);

    private static TankSizing.Fuel[] Mixture(string fuels, bool hydrogen) => fuels.Split(new[] { " + " }, StringSplitOptions.None)
        .Select(name => new TankSizing.Fuel(name, hydrogen && name == "LqdHydrogen" ? .7 : .5, FuelDensity(name))).ToArray();

    private static double FuelDensity(string name)
    {
        switch (name)
        {
            case "LqdOxygen": return 1.141;
            case "LqdHydrogen": return .07085;
            case "IWFNA": return 1.513;
            case "RP-1": return .81;
            default: return .8;
        }
    }

    private static TankSizing.Rules Rules()
    {
        var standard = new TankSizing.Definition { Name = "Tank-Iso-Al", Utilization = .98, KgPerLitre = .015,
            MinDiameter = .01, MaxDiameter = 8, MinLength = .01, MaxLength = 40, MaxVolume = 500000 };
        var pressurized = new TankSizing.Definition { Name = "Tank-Iso-Al-HP", Utilization = .93, KgPerLitre = .0509053,
            MinDiameter = .01, MaxDiameter = 8, MinLength = .01, MaxLength = 40, MaxVolume = 500000, PressureFed = true };
        foreach (var name in Catalog.SelectMany(engine => engine.Mixture).Select(fuel => fuel.Name).Distinct())
        {
            standard.Fuels[name] = (1, .016);
            pressurized.Fuels[name] = (1, .052);
        }
        return new TankSizing.Rules { Definitions = new[] { standard, pressurized }, OtherDryMass = 35 };
    }

    private static StageSizing Estimate(double payload = 100, double reserve = 5, double inclination = 90,
        double pe = 400000, double ap = 1600000, IReadOnlyList<StageSizing.Engine> engines = null, TankSizing.Rules rules = null,
        double? referenceDeltaV = null) =>
        StageSizing.Estimate(payload, 6371010, 3.9860043543609598e14, 140000, 924000000,
            86164.09053984, 37, 28.53207617, pe, ap, inclination, reserve, engines ?? Catalog, rules ?? Rules(),
            referenceDeltaV: referenceDeltaV);

    private static void Main()
    {
        CheckRocketModes();
        CheckRealFuels();
        CheckInstalledArgoTank();
        CheckPadWarnings();
        CheckPadWidthPriority();
        var estimate = Estimate();
        var noReserve = Estimate(reserve: 0);
        Near(estimate.Budget, 10660, 0);
        const double measuredVeles = 10384.7;
        Near(StageSizing.ReserveDeltaV(measuredVeles, 5), 519.235, 1e-9);
        Near(Estimate(reserve: 5, referenceDeltaV: measuredVeles).Budget, 10903.935, 1e-9);
        Near(Estimate(reserve: 0, referenceDeltaV: measuredVeles).Budget, measuredVeles, 0);
        Assert(Estimate(inclination: 30).Budget < estimate.Budget, "A prograde launch should benefit from rotation.");
        Assert(Estimate(ap: 400000).Budget < estimate.Budget, "Raising the apogee should raise the budget.");
        Assert(estimate.Budget >= Math.Ceiling(noReserve.Budget * 1.05) - 1 && estimate.Budget > noReserve.Budget,
            "Reserve wasn't incorporated into the budget.");
        CheckOptions(estimate.TwoStageOptions, 2, estimate.Budget);
        CheckOptions(estimate.ThreeStageOptions, 3, estimate.Budget);
        Assert(estimate.TwoStages.Stages.Any(stage => stage.Motor.Purchased == false),
            "Research availability should not depend on purchase.");
        Near(estimate.EngineCount, Catalog.Length, 0);
        var heavier = Estimate(payload: 150);
        Near(heavier.Budget, estimate.Budget, 0);
        foreach (var scheme in new[] { estimate.TwoStages, estimate.ThreeStages })
            Assert(scheme.Stages.Max(stage => stage.DeltaV) - scheme.Stages.Min(stage => stage.DeltaV) > 500,
                "Performance-limited stages should have unequal allocations in this fixture.");
        var heavierSchemes = heavier.TwoStageOptions.Concat(heavier.ThreeStageOptions).ToArray();
        Assert(heavierSchemes.Length > 0 && heavierSchemes.All(scheme => scheme.Stages.Last().CarriedMass == 150),
            "Carry the specified payload mass into each variant.");
        Neither(Estimate(engines: new[] { Catalog[0], Catalog[1] }), "Ground-only engines cannot serve as upper stages.");
        var earlyCatalog = Catalog.Take(4).ToArray();
        var early = Estimate(engines: earlyCatalog);
        Assert(early.TwoStageOptions.Concat(early.ThreeStageOptions).SelectMany(scheme => scheme.Stages)
            .All(stage => earlyCatalog.Contains(stage.Motor)),
            "A missing engine must never appear in a solution.");
        Neither(Estimate(engines: Catalog.Select(motor => new StageSizing.Engine(motor.Name, motor.Propellants, motor.Mass,
            motor.VacuumThrust, motor.SeaThrust, motor.VacuumIsp, motor.SeaIsp, 1, motor.AirStart, motor.PressureFed,
            motor.Mixture, motor.Diameter, motor.Length)).ToArray()),
            "The TestFlight duration must constrain the available designs.");
        Neither(Estimate(engines: Array.Empty<StageSizing.Engine>()), "The planner must not invent missing engines.");
        Assert(StageSizing.RatedBurnLimit(null, -1, 220, 155, 0) == 155, "Use the stricter positive TestFlight rating.");
        Assert(StageSizing.RatedBurnLimit(null, double.NaN, 0) == null, "Missing ratings must stay unknown.");
        var unknown = Motor("RL10A-1", 131.1, 65.6, 422, 182, null, hydrogen: true);
        var unknownRating = Estimate(engines: Catalog.Take(Catalog.Length - 1).Append(unknown).ToArray());
        Assert(unknownRating.TwoStages.Stages.Any(stage => stage.Motor.BurnLimit == null),
            "An available configuration with no TestFlight module should remain usable and marked unknown.");
        CheckFixedGrain();
        Rejected(() => Estimate(inclination: 0));
        Rejected(() => Estimate(pe: 140000));
        Rejected(() => Estimate(ap: 200000));
        Rejected(() => Estimate(ap: 924000000));
        Rejected(() => Estimate(payload: 0));
        Console.WriteLine($"Stage sizing 100 kg to 400 x 1600 km at 90 deg: {estimate.Budget:F0} m/s;");
        Print(estimate.TwoStages);
        Print(estimate.ThreeStages);
    }

    private static void CheckRocketModes()
    {
        Assert(!StageEngineCatalog.IsRocketMode(EngineType.Turbine, "ModuleEnginesAJEJet", new[] { "Kerosene" }),
            "The AJE turbojet can express its need for air without an intake propellant.");
        Assert(!StageEngineCatalog.IsRocketMode(EngineType.Generic, "ModuleEnginesAJERamjet", new[] { "Kerosene" }),
            "An AJE air-breathing module can have a generic mode label.");
        Assert(!StageEngineCatalog.IsRocketMode(EngineType.Generic, "ModuleEnginesFX", new[] { "LiquidFuel", "IntakeAtm" }),
            "Required intake resources rule out a mode even when omitted from Isp.");
        Assert(!StageEngineCatalog.IsRocketMode(EngineType.Piston, "ModuleEngines", new[] { "AvGas" }),
            "Piston propulsion is not a rocket mode.");
        Assert(StageEngineCatalog.IsRocketMode(EngineType.LiquidFuel, "ModuleEnginesRF", new[] { "Kerosene", "LqdOxygen" }),
            "The self-contained rocket mode of a mixed engine should remain available.");
        Assert(StageEngineCatalog.IsRocketMode(EngineType.SolidBooster, "ModuleEnginesRF", new[] { "PBAN" }),
            "A solid motor does not need an external oxidizer.");

        var vacuum = Motor("Vacuum fixture", 131.1, 65.6, 422, 0, 430, hydrogen: true);
        var booster = Catalog[1];
        var sizing = Estimate(engines: new[] { booster, vacuum });
        Assert(sizing.TwoStages?.Stages[0].Motor == booster && sizing.TwoStages.Stages[1].Motor == vacuum,
            "A zero sea-level thrust engine can be used in vacuum above a working first stage.");
        Neither(Estimate(engines: new[] { vacuum }), "A vacuum engine with zero sea-level thrust cannot launch from Earth.");
    }

    private static void Neither(StageSizing sizing, string message) =>
        Assert(sizing.TwoStages == null && sizing.ThreeStages == null, message);

    private static void Print(StageSizing.Scheme scheme)
    {
        Console.WriteLine($"  {scheme.Stages.Length} stages: {scheme.LaunchMass / 1000:F2} t");
        foreach (var stage in scheme.Stages)
            Console.WriteLine($"    {stage.Count} x {stage.Motor.Name}: {stage.DeltaV:F0} m/s, " +
                $"{stage.Burn:F1}/{stage.Motor.BurnLimit:F0} s, {stage.IgnitionMass:F0} kg at ignition");
    }

    private static void CheckOptions(StageSizing.Scheme[] schemes, int stages, double budget)
    {
        Assert(schemes.Length == 3 && schemes.Select(scheme =>
            string.Join("/", scheme.Stages.Select(stage => $"{stage.Count} × {stage.Motor.Name} · {stage.Tank?.Name}"))).Distinct().Count() == 3,
            "The results should offer three distinct engine and tank combinations.");
        Assert(schemes.Select(scheme => scheme.LaunchMass).SequenceEqual(schemes.Select(scheme => scheme.LaunchMass).OrderBy(mass => mass)),
            "List the variants in order of launch mass.");
        foreach (var scheme in schemes) CheckStages(scheme, stages, budget);
    }

    private static void CheckFixedGrain()
    {
        // Purpose-built motor fixture isolates the full-grain, non-linear thrust model.
        var solid = new StageSizing.Engine("Fixed grain", "PBAN", 1500, 280000, 242666.7, 270, 234,
            140, false, false, Array.Empty<TankSizing.Fuel>(), 1, 2, fixedPropellant: 8750, burnMultiplier: 1.15);
        var upper = Motor("Vacuum sustainer", 131.1, 29, 422, 0, 430, hydrogen: true, fuels: "LqdHydrogen + LqdOxygen");
        var sizing = Estimate(engines: new[] { solid, upper });
        var stage = sizing.TwoStages?.Stages[0];
        Assert(stage != null && stage.Motor == solid, "A fixed-grain motor from the catalogue should be considered.");
        Near(stage.PropellantMass, stage.Count * solid.FixedPropellant, 1e-8);
        Near(stage.Burn, stage.PropellantMass * 1.15 * StageSizing.StandardGravity * solid.VacuumIsp /
            (stage.Count * solid.VacuumThrust), 1e-8);
        var delta = sizing.TwoStages.Stages.Sum(part => part.DeltaV);
        Assert(delta >= sizing.Budget && delta < sizing.Budget + 100, "An indivisible grain can exceed the budget within a bin.");
    }

    private static void CheckRealFuels()
    {
        const double velesUsableVolume = 5094.6825, velesVabDryMass = 278.867036104202;
        var velesGrossVolume = velesUsableVolume / .93;
        var velesTankMass = TankSizing.DryMass(0, 1000d * .0000509053f, velesGrossVolume, 0, 0, 1);
        Near(velesTankMass, velesVabDryMass, .001);
        Console.WriteLine($"Veles Tank-Iso-Al-HP: {velesGrossVolume:F4} L gross, computed {velesTankMass:F6} kg / VAB {velesVabDryMass:F6} kg.");
        const double filledVelesUsableVolume = 8472.8762, filledVelesVab = 904.368340969086;
        var allocated = 4447.84059506923 + 3941.14574342096 + 83.8898615098173;
        var filledVeles = TankSizing.DryMass(0, 1000d * .0000509053f, filledVelesUsableVolume / .93,
            1000d * .000052f * allocated, 0, 1);
        Near(filledVeles, filledVelesVab, .001);
        Console.WriteLine($"Veles with Ethanol75/LOX/HTP: computed {filledVeles:F6} kg / VAB {filledVelesVab:F6} kg dry.");
        var rules = Rules();
        rules.Tooling["Tank-Iso-Al-HP"] = new[] { new TankSizing.Dimensions(1.5, 3), new TankSizing.Dimensions(3, 5) };
        rules.Pad.Diameter = 2;
        rules.Pad.Height = 8;
        var tanks = TankSizing.Options(rules, Catalog[3].Mixture, true, .7);
        Assert(tanks.All(tank => tank.Name == "Tank-Iso-Al-HP"), "The engine still requires a pressure-fed tank.");
        Assert(tanks.Count(tank => tank.Tooled) == 2 && tanks.Any(tank => tank.Tooled && tank.Diameter > rules.Pad.Diameter),
            "Both physical tooling sizes must remain eligible, including one wider than the pad.");
        var tooled = tanks.Single(tank => tank.Tooled && tank.Diameter == 1.5);
        Assert(tooled.IsTooled(3), "A purchased tooling size should be recognized.");
        Near(tooled.Length(tooled.MaxFuel * .5), 3, .001);
    }

    private static void CheckInstalledArgoTank()
    {
        // Main tank from the saved Argo-1-2ML, with its already allocated RealFuels compartments.
        const double usable = 106964.9612, dry = 3512.95447;
        var tank = new TankSizing.InstalledTank
        {
            Name = "Tank-Iso-Al", Part = "RO-RFTank-Integral", Diameter = 3.2, Length = 14,
            GrossVolume = usable / .95, DryMass = dry,
        };
        tank.Capacity["RP-1"] = 41277.77877286;
        tank.Capacity["LqdOxygen"] = 65687.18242714;
        var mixture = new[] { new TankSizing.Fuel("RP-1", .3859, .807), new TankSizing.Fuel("LqdOxygen", .6141, 1.141) };
        var rules = new TankSizing.Rules { Installed = new[] { tank } };
        var fitted = TankSizing.Options(rules, mixture, false, 3).Single();
        Near(TankSizing.DryMass(0, 1000d * .000016f, usable / .95,
            1000d * .000016f * usable, 0, 1), dry, .005);
        Near(fitted.DryBase, dry, .001);
        Near(fitted.MaxFuel, 108260.24, .1);
        Near(fitted.Volume(fitted.MaxFuel / 2), usable / .95, .001);
        Near(fitted.Length(fitted.MaxFuel / 2), 14, .001);
        Assert(TankSizing.Options(rules, mixture, true, 3).Length == 0, "The installed tank is not high-pressure.");
        Assert(TankSizing.Options(rules, mixture, false, 3.3).Length == 0, "The tank cannot be widened to fit the engines.");
        mixture[0] = new TankSizing.Fuel("Kerosene", .3859, .777);
        Assert(TankSizing.Options(rules, mixture, false, 3).Length == 0, "A fixed tank must preserve its real fuel compartments.");
    }

    private static void CheckPadWarnings()
    {
        var rules = Rules();
        rules.PayloadDiameter = 2.1;
        rules.PayloadHeight = 10;
        var unconstrained = Estimate(rules: rules);
        rules.Pad.Name = "Fixture launch complex";
        rules.Pad.Diameter = .6;
        rules.Pad.Height = 8;
        rules.Pad.MaxMass = 1000;
        rules.Pad.ResourceNames.Add("LqdOxygen");
        rules.Pad.ResourceKg.Add(80);
        var constrained = Estimate(rules: rules);
        Assert(unconstrained.TwoStageOptions.Length > 0 && unconstrained.ThreeStageOptions.Length > 0,
            "The fixture must provide both stage counts.");
        foreach (var variants in new[] { (unconstrained.TwoStageOptions, constrained.TwoStageOptions),
            (unconstrained.ThreeStageOptions, constrained.ThreeStageOptions) })
        {
            Assert(variants.Item2.Length > 0,
                "Each stage count must remain visible even when no variant fits the pad.");
            Assert(variants.Item1.All(scheme => scheme.PadViolations.Length == 0), "An unrestricted pad should have no warning.");
            foreach (var scheme in variants.Item2)
            {
                var issues = scheme.PadViolations;
                Assert(issues.Any(issue => issue.Label == "Максимальная масса" && issue.Actual > issue.Limit) &&
                    issues.Any(issue => issue.Label == "Высота" && issue.Actual > rules.PayloadHeight) &&
                    issues.Any(issue => issue.Label == "Ширина" && issue.Actual >= rules.PayloadDiameter) &&
                    issues.Any(issue => issue.Label == "LqdOxygen" && issue.Actual > issue.Limit),
                    "Each violation must report its own actual and limit values.");
            }
        }
        rules.Pad.MaxMass = double.PositiveInfinity;
        rules.Pad.MinMass = 12000;
        Assert(rules.Pad.Violations(10000, .1, 1, _ => 90).Any(issue => issue.BelowMinimum),
            "Mass below the complex minimum must still be highlighted.");
        Assert(rules.Pad.Violations(20000, .1, 1, _ => 90).Length == 0,
            "The normal RP-1 allowance must still apply to small amounts.");
    }

    private static void CheckPadWidthPriority()
    {
        var rules = Rules();
        rules.Definitions[0].MaxDiameter = 12;
        rules.Tooling[rules.Definitions[0].Name] = new[] { new TankSizing.Dimensions(10, .25) };
        var noWidthLimit = Estimate(rules: rules);
        Assert(noWidthLimit.TwoStageOptions.Concat(noWidthLimit.ThreeStageOptions)
            .Any(scheme => scheme.Stages[0].StackWidth >= 10),
            "The fixture must include an otherwise attractive wide, tooled option.");
        rules.Pad.Diameter = 1.4;
        rules.Pad.Height = 1.5;
        var limited = Estimate(rules: rules);
        var displayed = limited.TwoStageOptions.Concat(limited.ThreeStageOptions).ToArray();
        Assert(limited.TwoStages != null && limited.ThreeStages != null &&
            limited.TwoStages.Stages[0].StackWidth <= 1.4 && limited.ThreeStages.Stages[0].StackWidth <= 1.4,
            "Fit within the pad width when a narrower, taller build is available.");
        Assert(displayed.Any(scheme => scheme.PadViolations.Any(issue => issue.Label == "Высота")),
            "An overheight build should remain available with a warning.");
        rules.Pad.Height = double.PositiveInfinity;
        var tallAllowed = Estimate(rules: rules);
        Assert(displayed.Select(scheme => (scheme.LaunchMass, scheme.Stages[0].StackWidth)).SequenceEqual(
            tallAllowed.TwoStageOptions.Concat(tallAllowed.ThreeStageOptions)
                .Select(scheme => (scheme.LaunchMass, scheme.Stages[0].StackWidth))),
            "The pad height limit must not affect ranking.");
    }

    private static void CheckStages(StageSizing.Scheme scheme, int count, double budget)
    {
        Assert(scheme != null && scheme.Stages.Length == count, "Expected a feasible scheme.");
        Near(scheme.Stages.Sum(stage => stage.DeltaV), budget, 0);
        const double payload = 100;
        var carried = payload;
        foreach (var stage in scheme.Stages.Reverse())
        {
            var first = stage == scheme.Stages[0];
            Assert(Catalog.Contains(stage.Motor) && (first || stage.Motor.AirStart), "Unavailable motor for this stage.");
            Assert(stage.DryMass > stage.Count * stage.Motor.Mass, "Include engines, tanks and structure in dry mass.");
            Near(stage.DryMass, stage.Count * stage.Motor.Mass + stage.TankMass + 35, 1e-8);
            Near(stage.CarriedMass, carried, 1e-8);
            var burnout = carried + stage.DryMass;
            carried = burnout + stage.PropellantMass;
            var massFlow = stage.Count * stage.Motor.VacuumThrust / (9.80665 * stage.Motor.VacuumIsp);
            Near(stage.PropellantMass / massFlow, stage.Burn, 1e-8);
            Assert(stage.Burn <= stage.Motor.BurnLimit, "Above the TestFlight limit.");
            Assert(stage.InitialTwr >= (first ? 1.05 : stage == scheme.Stages.Last() ? .35 : .55), "Insufficient thrust.");
            Assert(stage.FinalTwr <= 8, "Excessive acceleration at cutoff.");
            Near(9.80665 * stage.EffectiveIsp * Math.Log(carried / burnout), stage.DeltaV, 1e-8);
        }
        Near(carried, scheme.LaunchMass, 1e-8);
    }

    private static void Near(double actual, double expected, double tolerance) =>
        Assert(Math.Abs(actual - expected) <= tolerance, $"Expected {expected}, got {actual}.");

    private static void Assert(bool condition, string message)
    {
        if (!condition) throw new Exception(message);
    }

    private static void Rejected(Action calculation)
    {
        try { calculation(); }
        catch (ArgumentException) { return; }
        throw new Exception("Expected invalid inputs to be rejected.");
    }
}
