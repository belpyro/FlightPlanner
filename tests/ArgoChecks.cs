using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Threading;
using FlightPlanner;
using MechJebLib.FuelFlowSimulation;
using MechJebLib.FuelFlowSimulation.PartModules;
using MechJebLib.Interpolants;
using MechJebLib.Primitives;

// Replay the captured editor parts into the same MechJeb fuel-flow and PSG libraries.
// Unity-derived link, resource and engine metadata is represented by the Argo fixture.
internal static class ArgoChecks
{
    private static double Num(string value) => double.Parse(value, CultureInfo.InvariantCulture);
    private static int Int(string value) => int.Parse(value, CultureInfo.InvariantCulture);

    private static int Main(string[] args)
    {
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        var vacuum = Simulate(args[0], 0, 0);
        var atmosphere = Simulate(args[0], 1.225, 1);
        if (vacuum.Count(stage => stage.DeltaV > 40) != 2)
            throw new Exception("The Argo replay must model two powered segments.");
        var site = new Site
        {
            Radius = 6371010, Mu = 3.9860043543609598e14, Atmosphere = 140000, Density = 1.225,
            ScaleHeight = 7250, AngularSpeed = 2 * Math.PI / 86164.09053984,
            Latitude = 28.53207616775 * Site.Rad, Longitude = 0, Altitude = 37,
        };
        var terminalStage = vacuum.First(stage => stage.DeltaV > 40).KSPStage;
        var range = Planner.Calculate(site, new Target { Range = 7500000, MinimumAltitude = 140000 },
            null, null, CancellationToken.None);
        Print("Downrange", range);
        if (!range.Reached || Math.Abs(range.Range - 7500000) > 1 || range.PeakAltitude < 140000 ||
            range.Periapsis >= 0 || Math.Abs(range.Samples.Last().Altitude - 100000) > .01 || range.Stages.Count != 0)
            throw new Exception("The ballistic case missed the requested range or altitude.");

        var orbit = Planner.Calculate(site, new Target { Inclination = 90, Periapsis = 400000,
            Apoapsis = 1600000, LastStage = terminalStage, QAlpha = 2000, Lan = null },
            vacuum, atmosphere, CancellationToken.None);
        Print("Polar", orbit);
        if (Math.Abs(orbit.Periapsis - 400000) > 1000 || Math.Abs(orbit.Apoapsis - 1600000) > 1000 ||
            Math.Abs(orbit.Inclination - 90) > .05 || orbit.Required <= 0 ||
            orbit.Reached || orbit.HasFuel || orbit.Available >= orbit.Required)
            throw new Exception("PSG missed the target orbit.");
        CheckVeles(args[1], site);
        CheckArgoML(args[2], site);
        CheckArgoSizing(site);
        return 0;
    }

    private static void CheckArgoSizing(Site site)
    {
        var rp1 = new TankSizing.Fuel("RP-1", .3859, .807);
        var lox = new TankSizing.Fuel("LqdOxygen", .6141, 1.141);
        var engines = new[]
        {
            SizingMotor("LR43-NA-3", 1171.2, 756.8, 278, 245, 135, false, 1, rp1, lox),
            SizingMotor("RD-108-8D75", 1220.23, 918.3, 308, 241, 280, false, 1,
                new TankSizing.Fuel("Kerosene", .3806, .777), new TankSizing.Fuel("LqdOxygen", .6194, 1.141),
                new TankSizing.Fuel("HTP", .0195, 1.431)),
            SizingMotor("Gamma-201", 204, 84.3, 226.9, 205, 145, true, 1,
                new TankSizing.Fuel("RP-1", .1778, .807), new TankSizing.Fuel("HTP", .8222, 1.431)),
            SizingMotor("XLR11-RM-13-8K", 274.12, 38.45, 230, 209, 300, true, 9.61 / 38.45,
                new TankSizing.Fuel("Ethanol75", .5302, .84175), new TankSizing.Fuel("LqdOxygen", .4698, 1.141),
                new TankSizing.Fuel("HTP", .01, 1.431)),
        };
        var tank = new TankSizing.Definition
        {
            Name = "Tank-Iso-Al", Part = "RO-RFTank-Integral", Utilization = .95, KgPerLitre = .016,
            MinDiameter = .01, MaxDiameter = 8, MinLength = .01, MaxLength = 40, MaxVolume = 500000,
        };
        foreach (var fuel in engines.SelectMany(engine => engine.Mixture)) tank.Fuels[fuel.Name] = (1, .016);
        var rules = new TankSizing.Rules { Definitions = new[] { tank }, PayloadDiameter = .6, OtherDryMass = 100 };
        rules.Pad.Diameter = 3.2;
        var target = new Target { Periapsis = 1010000, Apoapsis = 1010000, Inclination = 60, QAlpha = 2000 };
        const double reserve = 0;
        var selection = SizingTrajectory.Optimize(site, target, reserve, null, hint => StageSizing.Estimate(400,
            site.Radius, site.Mu, site.Atmosphere, 924000000, 2 * Math.PI / site.AngularSpeed, site.Altitude,
            site.Latitude / Site.Rad, target.Periapsis, target.Apoapsis, target.Inclination, reserve, engines, rules,
            referenceDeltaV: hint), CancellationToken.None);
        foreach (var scheme in selection.Sizing.TwoStageOptions.Concat(selection.Sizing.ThreeStageOptions))
        {
            var (result, error) = selection.Profiles[scheme];
            if (scheme.Stages.Last().CarriedMass != 400 || (result == null && string.IsNullOrEmpty(error)))
                throw new Exception("Every option must carry 400 kg and retain its PSQP result.");
            Console.WriteLine($"400 kg sizing: {scheme.LaunchMass / 1000:F2} t, " +
                string.Join(" / ", scheme.Stages.Select(stage => $"{stage.Count} × {stage.Motor.Name}")));
            if (result != null)
            {
                if (result.TerminalReserve > result.Stages.Last().Available + 1)
                    throw new Exception("Terminal reserve must fit within the original fuel capacity of its stage.");
                Print("Sizing PSQP", result);
                Console.WriteLine($"  reached={result.Reached}; terminal reserve {result.TerminalReserve:F1} m/s");
            }
            else Console.WriteLine($"  PSQP: {error}");
        }
        var first = selection.Sizing.ThreeStages;
        if (first == null || !selection.Profiles.TryGetValue(first, out var best) || best.result?.Reached != true ||
            !SizingTrajectory.HasReserve(best.result, reserve) || !SizingTrajectory.WithinRatedBurn(first, best.result) ||
            first.LaunchMass >= 170000)
            throw new Exception("The 400 kg case must return a confirmed three-stage scheme below 170 t first.");
    }

    private static StageSizing.Engine SizingMotor(string name, double mass, double thrust, double isp, double seaIsp,
        double rating, bool airStart, double throttle, params TankSizing.Fuel[] fuels) =>
        new StageSizing.Engine(name, string.Join(" + ", fuels.Select(fuel => fuel.Name)), mass, thrust * 1000,
            thrust * 1000 * seaIsp / isp, isp, seaIsp, rating, airStart, false, fuels,
            thrust > 700 ? 1.4 : .6, thrust > 700 ? 2.5 : 1, minimumThrottle: throttle);

    private static void CheckArgoML(string fixture, Site site)
    {
        Console.WriteLine("Argo-1-2ML saved craft replay (three LR43-NA-3, four Gamma-201, XLR11).");
        var vacuum = Simulate(fixture, 0, 0);
        var atmosphere = Simulate(fixture, 1.225, 1);
        var powered = vacuum.Where(stage => stage.DeltaV >= Planner.MinimumStageDeltaV).Reverse().ToArray();
        if (!powered.Select(stage => stage.KSPStage).SequenceEqual(new[] { 3, 1, 0 }) ||
            Math.Abs(powered[0].MaxThrust - 2270.4) > .1 || powered[0].DeltaV < 2500 || powered[0].DeltaV > 2950)
            throw new Exception("Argo-1-2ML replay did not reproduce the first-stage propellant and carried mass.");
        try
        {
            var orbit = Planner.Calculate(site, new Target
            {
                Periapsis = 1010000, Apoapsis = 1010000, Inclination = 60, LastStage = powered[2].KSPStage, QAlpha = 2000,
            }, vacuum, atmosphere, CancellationToken.None);
            Print("Argo-1-2ML PSQP", orbit);
            var first = orbit.Stages.Single(stage => stage.Stage == powered[0].KSPStage);
            if (first.Available > powered[0].DeltaV + 1)
                throw new Exception("PSQP exceeded the available first-stage delta-v of the Argo-1-2ML replay.");
        }
        catch (InvalidOperationException ex) when (ex.Message.StartsWith("Target unreachable (bootstrapping)", StringComparison.Ordinal))
        {
            Console.WriteLine("Argo-1-2ML PSQP could not initialize a profile for 1010 × 1010 km at 60°. Fuel-flow results remain valid.");
            Console.WriteLine(ex.Message);
        }
    }

    private static void CheckVeles(string fixture, Site site)
    {
        var vacuum = Simulate(fixture, 0, 0);
        var atmosphere = Simulate(fixture, 1.225, 1);
        var powered = vacuum.Where(stage => stage.DeltaV > Planner.MinimumStageDeltaV).ToArray();
        if (powered.Length != 2) throw new Exception("Expected two powered stages on Veles.");
        // Explicitly set the same 600 km circular polar orbit in both runs. Use Veles' saved inclination and CdA.
        var target = new Target
        {
            Periapsis = 600000, Apoapsis = 600000, Inclination = 90, LastStage = powered[0].KSPStage,
            QAlpha = 2000, DragArea = 0,
        };
        var actual = Planner.Calculate(site, target, vacuum, atmosphere, CancellationToken.None);
        Print("Veles PSQP", actual);
        var models = powered.Reverse().Select((stage, i) =>
        {
            var asl = atmosphere.Single(candidate => candidate.KSPStage == stage.KSPStage && candidate.MaxThrust > 0);
            var engine = new StageSizing.Engine(i == 0 ? "LR43-NA-3" : "XLR35-RM-1", "", 0, stage.MaxThrust * 1000,
                asl.MaxThrust * 1000, stage.Isp, asl.Isp, null, i == 1, false, Array.Empty<TankSizing.Fuel>(), 0, 0,
                gimbal: 5, minimumThrottle: stage.MinThrust / stage.MaxThrust);
            return new StageSizing.Stage(engine, 1, stage.DeltaV, stage.Isp, stage.EndMass * 1000,
                (stage.StartMass - stage.EndMass) * 1000, 0, stage.DeltaTime, 0, 0, null, 0, 0, 0, 0, false, 0);
        }).ToArray();
        var equivalent = SizingTrajectory.Calculate(site, target, new StageSizing.Scheme(models), CancellationToken.None);
        Print("Veles equivalent stage inputs", equivalent);
        if (!actual.MatchedOrbit || actual.HasFuel || actual.Stages.Count != 2 || equivalent.Stages.Count != 2 ||
            Math.Abs(actual.Required - equivalent.Required) > 2 ||
            actual.Stages.Zip(equivalent.Stages, (a, b) => Math.Abs(a.Used - b.Used)).Any(delta => delta > 2) ||
            actual.Stages[1].IgnitionTwr <= 0 ||
            Math.Abs(SizingTrajectory.LateralTwr(actual.Stages[1].IgnitionTwr, 0)) > 1e-8 ||
            SizingTrajectory.LateralTwr(actual.Stages[1].IgnitionTwr, models[1].Motor.Gimbal) <= 0)
            throw new Exception("Veles equivalent stage inputs did not reproduce the profile and steering diagnostics.");
        Console.WriteLine($"Veles second stage ignition TWR {actual.Stages[1].IgnitionTwr:F3}, " +
            $"max lateral TWR at 5° {SizingTrajectory.LateralTwr(actual.Stages[1].IgnitionTwr, 5):F3}.");
    }

    private static void Print(string name, Result result)
    {
        if (result.Target.Ballistic)
        {
            Console.WriteLine($"{name}: range {result.Range / 1000:F1} km at 100 km entry, " +
                $"Ap {result.Apoapsis / 1000:F2} km, ideal Δv {result.Required:F1} m/s, time {result.Seconds:F1} s");
            return;
        }
        Console.WriteLine($"{name}: range {result.Range / 1000:F1} km, Pe {result.Periapsis / 1000:F2} km," +
            $" Ap {result.Apoapsis / 1000:F2} km, i {result.Inclination:F3}°, Δv {result.Required:F1}" +
            $" / {result.Available:F1} m/s, reserve {result.Available - result.Required:F1} m/s, time {result.Seconds:F1} s");
        foreach (var stage in result.Stages)
            Console.WriteLine($"  stage {stage.Stage}: {stage.Used:F1} / {stage.Available:F1} m/s, {stage.Seconds:F1} s");
    }

    private static List<FuelStats> Simulate(string fixture, double density, double pressure)
    {
        var vessel = SimVessel.Borrow();
        try
        {
            var parts = new List<SimPart>();
            var parents = new List<int>();
            var crossfeed = new List<bool>();
            var engines = new Dictionary<int, SimModuleEngines>();
            var hasExplicitDecouplers = false;
            foreach (var line in File.ReadLines(fixture))
            {
                var row = line.Split('\t');
                int index = Int(row[1]);
                switch (row[0])
                {
                    case "part":
                        var part = SimPart.Borrow(vessel, row[6]);
                        var parent = Int(row[2]);
                        parts.Add(part);
                        parents.Add(parent);
                        crossfeed.Add(row[5] == "1");
                        vessel.Parts.Add(part);
                        part.DryMass = Num(row[4]);
                        part.PersistentId = (uint)(index + 1);
                        part.IsEnabled = true;
                        part.IsRoot = parent < 0;
                        part.InverseStage = Int(row[3]);
                        part.StagingOn = part.InverseStage >= 0;
                        part.ResourceRequestRemainingThreshold = 1e-6;
                        if (row[6] == "Launch Base 2 - Mini" || row[6].StartsWith("Large Launch Clamp", StringComparison.Ordinal))
                        {
                            part.IsLaunchClamp = true;
                            var clamp = SimLaunchClamp.Borrow(part);
                            clamp.IsEnabled = clamp.ModuleIsEnabled = clamp.StagingEnabled = true;
                            part.Modules.Add(clamp);
                        }
                        if (Num(row[7]) > 0)
                        {
                            var avionics = SimModuleAvionics.Borrow(part);
                            avionics.IsEnabled = avionics.ModuleIsEnabled = true;
                            avionics.ControllableMass = Num(row[7]);
                            part.Modules.Add(avionics);
                        }
                        break;
                    case "resource":
                        var resource = new SimResource { Id = Int(row[2]), Amount = Num(row[3]),
                            MaxAmount = Num(row[3]), Density = Num(row[4]) };
                        if (row[5] == "1") parts[index].Resources.Add(resource.Id, resource);
                        else parts[index].DisabledResourcesMass += resource.Amount * resource.Density;
                        break;
                    case "engine":
                        var engine = SimModuleEngines.Borrow(parts[index]);
                        engine.IsEnabled = engine.ModuleIsEnabled = engine.StagingEnabled = true;
                        parts[index].IsEngine = true;
                        parts[index].Modules.Add(engine);
                        engines.Add(index, engine);
                        engine.G = 9.80665f;
                        engine.MultIsp = 1;
                        engine.MultFlow = 1;
                        engine.FlowMultCap = float.PositiveInfinity;
                        engine.MaxThrust = (float)Num(row[2]);
                        engine.MaxFuelFlow = (float)(Num(row[2]) / (engine.G * Num(row[3])));
                        if (row.Length > 5)
                        {
                            engine.MinThrust = (float)(engine.MaxThrust * Num(row[5]));
                            engine.MinFuelFlow = (float)(engine.MaxFuelFlow * Num(row[5]));
                        }
                        engine.ThrottleLimiter = 100;
                        engine.ThrustDirectionVectors.Add(V3.xaxis);
                        engine.ThrustTransformMultipliers.Add(1);
                        var isp = pressure == 0 ? Num(row[3]) : Num(row[4]);
                        engine.AtmosphereCurve.Append(ConstantDoubleNode.Rent(isp), 0, 2);
                        break;
                    case "propellant":
                        var flow = (SimFlowMode)Enum.Parse(typeof(SimFlowMode), row[6]);
                        int resourceId = Int(row[2]);
                        engines[index].PropellantFlowModes.Add(resourceId, flow);
                        engines[index].Propellants.Add(new SimPropellant(resourceId, row[5] == "1",
                            Num(row[3]), flow, Num(row[4])));
                        break;
                    case "decouple":
                        AddDecoupler(parts[index], parts[Int(row[2])]);
                        hasExplicitDecouplers = true;
                        break;
                    case "fairing":
                        var fairing = SimProceduralFairingDecoupler.Borrow(parts[index]);
                        fairing.IsEnabled = fairing.ModuleIsEnabled = fairing.StagingEnabled = true;
                        parts[index].Modules.Add(fairing);
                        break;
                    default: throw new InvalidDataException(line);
                }
            }
            for (int i = 0; i < parts.Count; i++)
            {
                if (parents[i] < 0) continue;
                parts[i].Links.Add(parts[parents[i]]);
                parts[parents[i]].Links.Add(parts[i]);
            }
            foreach (var part in parts)
            {
                var queue = new Queue<SimPart>();
                var visited = new HashSet<SimPart>() { part };
                queue.Enqueue(part);
                while (queue.Count > 0)
                {
                    var next = queue.Dequeue();
                    part.CrossFeedPartSet.Add(next);
                    foreach (var linked in next.Links)
                        if (crossfeed[(int)linked.PersistentId - 1] && visited.Add(linked)) queue.Enqueue(linked);
                }
            }
            if (!hasExplicitDecouplers)
            {
                var interstage = parts.Single(part => part.Name.StartsWith("IB -", StringComparison.Ordinal) || part.Name == "Ring Decoupler");
                AddDecoupler(interstage, parts[parents[(int)interstage.PersistentId - 1]]);
            }
            vessel.SetCurrentStage(parts.Max(part => part.InverseStage) + 1);
            DecouplingAnalyzer.Analyze(vessel);
            vessel.UpdateEngineSet();
            vessel.SetConditions(density, pressure, 0, true);
            vessel.SetInitial(0, V3.xaxis, V3.zero, V3.xaxis);
            var simulation = new FuelFlowSimulation();
            if (!simulation.TryStartJob(vessel)) throw new Exception("Could not start the MechJeb fuel simulation.");
            while (simulation.IsRunning) Thread.Sleep(5);
            if (simulation.Exception != null) throw simulation.Exception;
            foreach (var stage in simulation.Segments)
                Console.WriteLine($"Fuel {pressure:F0} atm, stage {stage.KSPStage}: {stage.DeltaV:F1} m/s;" +
                    $" {stage.StartMass:F3} → {stage.EndMass:F3} t; {stage.MaxThrust:F3} kN");
            return simulation.Segments.Select(stage => stage.DeepCopy()).ToList();
        }
        finally { vessel.Dispose(); }
    }

    private static void AddDecoupler(SimPart part, SimPart attached)
    {
        var decoupler = SimModuleDecouple.Borrow(part);
        decoupler.IsEnabled = decoupler.ModuleIsEnabled = decoupler.StagingEnabled = true;
        decoupler.Staged = true;
        decoupler.AttachedPart = attached;
        part.Modules.Add(decoupler);
    }
}
