using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Threading;
using FlightPlanner;

internal static class SimpleChecks
{
    private static double N(string text) => double.Parse(text, CultureInfo.InvariantCulture);
    internal static SimpleRocket Load(string path)
    {
        var parts = new List<SimpleRocket.Part>();
        var engines = new Dictionary<int, SimpleRocket.Engine>();
        var crossfeed = new List<bool>();
        var separations = new List<SimpleRocket.Separation>();
        foreach (var line in File.ReadLines(path))
        {
            var row = line.Split('\t');
            var i = int.Parse(row[1]);
            switch (row[0])
            {
                case "part":
                    parts.Add(new SimpleRocket.Part
                    {
                        Parent = int.Parse(row[2]), Stage = int.Parse(row[3]), DryMass = N(row[4]) * 1000,
                        Clamp = row[6].Contains("Launch Base") || row[6].Contains("Launch Clamp"),
                    });
                    crossfeed.Add(row[5] == "1");
                    if (row[6].StartsWith("IB -", StringComparison.Ordinal) || row[6] == "Ring Decoupler")
                        separations.Add(new SimpleRocket.Separation { Stage = int.Parse(row[3]), Branch = i });
                    break;
                case "resource":
                    parts[i].Tanks = parts[i].Tanks.Concat(new[] { new SimpleRocket.Tank
                    {
                        Resource = int.Parse(row[2]), Amount = N(row[3]), Density = N(row[4]) * 1000,
                        Enabled = row[5] == "1", Priority = parts[i].Stage * 10,
                    } }).ToArray();
                    break;
                case "engine":
                    engines.Add(i, new SimpleRocket.Engine
                    {
                        Part = i, Stage = parts[i].Stage, Name = "fixture engine " + i,
                        VacuumThrust = N(row[2]) * 1000, MinimumThrottle = row.Length > 5 ? N(row[5]) : 0,
                        Isp = new SimpleRocket.Curve { Keys = new[]
                        {
                            new SimpleRocket.Curve.Key { X = 0, Y = N(row[3]), Out = N(row[4]) - N(row[3]) },
                            new SimpleRocket.Curve.Key { X = 1, Y = N(row[4]), In = N(row[4]) - N(row[3]) },
                        } },
                    });
                    break;
                case "propellant":
                    engines[i].Propellants = engines[i].Propellants.Concat(new[] { new SimpleRocket.Propellant
                    {
                        Resource = int.Parse(row[2]), Ratio = N(row[3]), Density = N(row[4]) * 1000,
                        IgnoreForIsp = row[5] == "1", UsePriority = row[6].Contains("PRIORITY"),
                    } }).ToArray();
                    break;
                case "decouple":
                    separations.Add(new SimpleRocket.Separation { Stage = parts[i].Stage,
                        Branch = parts[int.Parse(row[2])].Parent == i ? int.Parse(row[2]) : i });
                    break;
                case "fairing":
                    separations.Add(new SimpleRocket.Separation { Stage = parts[i].Stage, Branch = i });
                    break;
            }
        }
        foreach (var pair in engines)
        {
            var reached = new HashSet<int> { pair.Key };
            var queue = new Queue<int>();
            queue.Enqueue(pair.Key);
            while (queue.Count > 0)
            {
                var node = queue.Dequeue();
                for (int j = 0; j < parts.Count; j++)
                    if ((parts[j].Parent == node || parts[node].Parent == j) && crossfeed[j] && reached.Add(j)) queue.Enqueue(j);
            }
            foreach (var prop in pair.Value.Propellants) prop.Sources = reached.ToArray();
        }
        return new SimpleRocket { Name = Path.GetFileNameWithoutExtension(path), Parts = parts.ToArray(),
            Engines = engines.Values.ToArray(), Separations = separations.ToArray() };
    }

    internal static SimpleAscent.Environment Earth() => new SimpleAscent.Environment
    {
        Radius = 6371010, Mu = 3.9860043543609598e14, LaunchAltitude = 37,
        Rotation = 2 * Math.PI / 86164.09053984, Latitude = 28.53207616775 * Math.PI / 180,
        SphereOfInfluence = 924000000,
    };

    private static int Main(string[] args)
    {
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        var rocket = Load(args[0]);
        var fuel = new SimpleRocket.Fuel(rocket);
        fuel.Prepare(0, 1, false, 0);
        var initial = fuel.Mass;
        var dt = Math.Min(10, fuel.RemainingSeconds / 2);
        var expected = fuel.Flow * dt;
        fuel.Consume(dt);
        Require(Math.Abs(initial - fuel.Mass - expected) < 1e-5, "Resource mass must equal integrated mass flow.");
        var reset = new SimpleRocket.Fuel(rocket);
        Require(Math.Abs(reset.Mass - initial) < 1e-5, "A simulation must not mutate the captured craft.");
        var staged = new SimpleRocket.Fuel(rocket);
        staged.Prepare(0, 1, false, 1);
        while (staged.Stage > 0)
        {
            Require(staged.Thrust > 0, "Stage sequence must reach the orbital stage.");
            staged.Consume(Math.Min(1, staged.RemainingSeconds));
            staged.Prepare(0, 1, false, 1);
        }
        Require(staged.Mass > 4100 && staged.Mass < 4300,
            "The interstage must drop lower-stage mass after the last engine's activation event.");
        CheckParallelEngines();
        CheckCoastIntegration();
        var settings = new SimpleAscent.Settings { StartAltitude = 1000, StartVelocity = 100,
            EndAltitude = 100000, FinalAngle = 10, Shape = .4 };
        Require(Math.Abs(SimpleAscent.Pitch(settings, 1000, 1000) - 89.99) < .001, "Pitch at turn start.");
        Require(SimpleAscent.Pitch(settings, 100000, 1000) == 10, "Pitch at turn end.");
        foreach (var fixture in args)
        {
            var model = Load(fixture);
            var solution = SimpleOptimizer.Calculate(Earth(), model, 7500000, 90, 140000, 0, -1, CancellationToken.None);
            var p = solution.Profile;
            Console.WriteLine($"Simple {model.Name}: reached={p.Reached}, range={p.Range / 1000:F2} km, miss={p.Miss / 1000:F2} km, " +
                $"Ap={p.PeakAltitude / 1000:F1} km, dv={p.DeltaV:F1}, end={p.EntryAltitude:F4} m, step error={solution.IntegrationDifference:F1} m");
            Console.WriteLine(p.Settings.ClipboardText());
            if (p.Entered)
                Require(Math.Abs(p.EntryAltitude - 100000) < .01 && p.EntryRadialSpeed < 0, "Entry must be the descending 100 km crossing.");
            if (p.Reached)
                Require(p.Miss <= p.Tolerance && !p.PoweredEntry && solution.IntegrationDifference <= p.Tolerance / 2,
                    "A confirmed ballistic profile must coast through the entry point and satisfy the point constraint and integration check.");
            Require(p.Reached, "The reference rocket must yield a confirmed 7500 km Simple profile.");
        }
        using (var cancellation = new CancellationTokenSource())
        {
            cancellation.Cancel();
            try
            {
                SimpleOptimizer.Calculate(Earth(), rocket, 7500000, 90, 140000, 0, -1, cancellation.Token);
                throw new Exception("Cancellation must stop optimization.");
            }
            catch (OperationCanceledException) { }
        }
        return 0;
    }

    private static void CheckParallelEngines()
    {
        var curve = new SimpleRocket.Curve { Keys = new[] { new SimpleRocket.Curve.Key { X = 0, Y = 100 } } };
        var prop = new SimpleRocket.Propellant { Resource = 1, Ratio = 1, Density = 1, Sources = new[] { 0 } };
        var model = new SimpleRocket
        {
            Parts = new[]
            {
                new SimpleRocket.Part { DryMass = 100, Tanks = new[] { new SimpleRocket.Tank { Resource = 1, Amount = 100, Density = 1 } } },
                new SimpleRocket.Part { Parent = 0, DryMass = 20 },
                new SimpleRocket.Part { Parent = 0, DryMass = 10 },
            },
            Engines = new[]
            {
                new SimpleRocket.Engine { Part = 1, Stage = 1, VacuumThrust = 980.665, Isp = curve, Propellants = new[] { prop }, AllowShutdown = false, BurnLimit = 1 },
                new SimpleRocket.Engine { Part = 2, Stage = 1, VacuumThrust = 980.665, Isp = curve, Propellants = new[] { prop } },
            },
        };
        var fuel = new SimpleRocket.Fuel(model);
        fuel.Prepare(0, 1, false, 1);
        Require(Math.Abs(fuel.RemainingSeconds - 50) < 1e-8, "Parallel engines must share the tank's depletion limit.");
        fuel.Consume(2);
        Require(Math.Abs(fuel.Mass - 226) < 1e-8 && fuel.BeyondRating, "Fuel consumption and rated duration must be tracked per engine.");
        fuel.Prepare(0, 0, true, 1);
        Require(Math.Abs(fuel.Thrust - 980.665) < 1e-8, "A non-shutdown engine must continue after the cutoff command.");
        model.Parts[0].Parent = 3;
        model.Parts = model.Parts.Concat(new[]
        {
            new SimpleRocket.Part { Clamp = true, DryMass = 10000 },
            new SimpleRocket.Part { Parent = 3, DryMass = 500 },
        }).ToArray();
        var padRoot = new SimpleRocket.Fuel(model);
        Require(Math.Abs(padRoot.Mass - 230) < 1e-8,
            "A launch clamp used as the craft root must leave the complete rocket and exclude pad accessories.");
    }

    private static void CheckCoastIntegration()
    {
        var earth = Earth();
        var r = new SimpleAscent.Vector(earth.Radius + 400000, 0, 0);
        var v = new SimpleAscent.Vector(0, Math.Sqrt(earth.Mu / r.Length), 0);
        var initialEnergy = SimpleAscent.Vector.Dot(v, v) / 2 - earth.Mu / r.Length;
        var momentum = SimpleAscent.Vector.Cross(r, v).Length;
        for (int i = 0; i < 1200; i++)
            SimpleAscent.Integrate(earth, ref r, ref v, new SimpleAscent.Vector(), 1000, 0, 5);
        var finalEnergy = SimpleAscent.Vector.Dot(v, v) / 2 - earth.Mu / r.Length;
        Require(Math.Abs(finalEnergy / initialEnergy - 1) < 1e-8 &&
            Math.Abs(SimpleAscent.Vector.Cross(r, v).Length / momentum - 1) < 1e-8,
            "Vacuum integration must conserve orbital energy and angular momentum.");
        earth.AtmosphereHeight = 100000;
        earth.Density = new[] { 1.0, 0.0 };
        r = new SimpleAscent.Vector(earth.Radius + 50000, 0, 0);
        v = new SimpleAscent.Vector(0, 1000, 0);
        var relative = (v - earth.RotationVelocity(r)).Length;
        SimpleAscent.Integrate(earth, ref r, ref v, new SimpleAscent.Vector(), 1000, 1, .1);
        Require((v - earth.RotationVelocity(r)).Length < relative, "Aerodynamic drag must oppose motion through the rotating atmosphere.");
    }

    private static void Require(bool condition, string message)
    {
        if (!condition) throw new Exception(message);
    }
}
