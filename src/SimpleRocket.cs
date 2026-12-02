using System;
using System.Collections.Generic;
using System.Linq;

namespace FlightPlanner
{
    internal sealed class SimpleRocket
    {
        internal sealed class Part
        {
            internal int Parent = -1, Stage = -1;
            internal double DryMass;
            internal double StagedDryMass = double.NaN;
            internal bool Clamp;
            internal Tank[] Tanks = Array.Empty<Tank>();
        }

        internal sealed class Tank
        {
            internal int Resource, Priority;
            internal double Amount, Density;
            internal bool Enabled = true;
        }

        internal sealed class Propellant
        {
            internal int Resource;
            internal double Ratio, Density;
            internal bool IgnoreForIsp, UsePriority;
            internal int[] Sources = Array.Empty<int>();
        }

        internal sealed class Engine
        {
            internal int Part, Stage;
            internal string Name;
            internal double VacuumThrust, MinimumThrottle, BurnLimit = double.PositiveInfinity;
            internal bool AllowShutdown = true;
            internal Curve Isp, ThrustCurve;
            internal Propellant[] Propellants = Array.Empty<Propellant>();
        }

        internal sealed class Separation
        {
            internal int Stage, Branch;
        }

        internal sealed class Curve
        {
            internal struct Key
            {
                internal double X, Y, In, Out;
            }
            internal Key[] Keys = Array.Empty<Key>();
            internal double Evaluate(double x)
            {
                if (Keys.Length == 0) return 0;
                if (x <= Keys[0].X) return Keys[0].Y;
                for (int i = 1; i < Keys.Length; i++)
                {
                    if (x > Keys[i].X) continue;
                    var left = Keys[i - 1];
                    var right = Keys[i];
                    var width = right.X - left.X;
                    var t = (x - left.X) / width;
                    if (double.IsInfinity(left.Out) || double.IsInfinity(right.In)) return left.Y;
                    return (2 * t * t * t - 3 * t * t + 1) * left.Y + (t * t * t - 2 * t * t + t) * width * left.Out +
                        (-2 * t * t * t + 3 * t * t) * right.Y + (t * t * t - t * t) * width * right.In;
                }
                return Keys[Keys.Length - 1].Y;
            }
        }

        internal string Name;
        internal Part[] Parts = Array.Empty<Part>();
        internal Engine[] Engines = Array.Empty<Engine>();
        internal Separation[] Separations = Array.Empty<Separation>();
        internal string[] Notes = Array.Empty<string>();

        // Mutable resource state belongs to one trajectory, never to the captured editor snapshot.
        internal sealed class Fuel
        {
            private readonly SimpleRocket rocket;
            private readonly double[][] amounts;
            private readonly bool[] attached, activated, firing;
            private readonly double[] burned;
            private readonly List<(int part, int tank, double rate)> drains = new List<(int, int, double)>();
            internal int Stage { get; private set; }
            internal double Thrust { get; private set; }
            internal double Flow { get; private set; }
            internal double RemainingSeconds { get; private set; }
            internal bool BeyondRating { get; private set; }
            internal double Mass
            {
                get
                {
                    var total = 0.0;
                    for (int p = 0; p < rocket.Parts.Length; p++)
                    {
                        if (!attached[p]) continue;
                        var part = rocket.Parts[p];
                        total += part.Stage >= Stage && part.Stage >= 0 && !double.IsNaN(part.StagedDryMass)
                            ? part.StagedDryMass : part.DryMass;
                        for (int t = 0; t < amounts[p].Length; t++)
                            total += amounts[p][t] * rocket.Parts[p].Tanks[t].Density;
                    }
                    return total;
                }
            }

            internal Fuel(SimpleRocket rocket)
            {
                this.rocket = rocket;
                amounts = rocket.Parts.Select(part => part.Tanks.Select(tank => tank.Amount).ToArray()).ToArray();
                attached = new bool[rocket.Parts.Length];
                var vehicle = new Queue<int>();
                vehicle.Enqueue(rocket.Engines[0].Part);
                attached[rocket.Engines[0].Part] = true;
                while (vehicle.Count > 0)
                {
                    var part = vehicle.Dequeue();
                    for (int p = 0; p < attached.Length; p++)
                    {
                        if (attached[p] || rocket.Parts[p].Clamp ||
                            (rocket.Parts[p].Parent != part && rocket.Parts[part].Parent != p)) continue;
                        attached[p] = true;
                        vehicle.Enqueue(p);
                    }
                }
                activated = new bool[rocket.Engines.Length];
                firing = new bool[rocket.Engines.Length];
                burned = new double[rocket.Engines.Length];
                Stage = Math.Max(rocket.Engines.Select(engine => engine.Stage).DefaultIfEmpty(-1).Max(),
                    rocket.Separations.Select(item => item.Stage).DefaultIfEmpty(-1).Max()) + 1;
            }

            private bool InBranch(int part, int branch)
            {
                for (int p = part; p >= 0; p = rocket.Parts[p].Parent)
                    if (p == branch) return true;
                return false;
            }

            private List<(int part, int tank)> Sources(Propellant propellant)
            {
                var result = new List<(int part, int tank)>();
                foreach (var p in propellant.Sources)
                {
                    if (!attached[p]) continue;
                    for (int t = 0; t < amounts[p].Length; t++)
                    {
                        var tank = rocket.Parts[p].Tanks[t];
                        if (tank.Resource == propellant.Resource && tank.Enabled && amounts[p][t] > 1e-8)
                            result.Add((p, t));
                    }
                }
                if (propellant.UsePriority && result.Count > 0)
                {
                    var priority = result.Max(source => rocket.Parts[source.part].Tanks[source.tank].Priority);
                    result.RemoveAll(source => rocket.Parts[source.part].Tanks[source.tank].Priority != priority);
                }
                return result;
            }

            private bool HasFuel(Engine engine) => attached[engine.Part] && engine.Propellants.All(prop => Sources(prop).Count > 0);

            internal void Prepare(double pressure, double throttle, bool stopped, int lastStage)
            {
                // Advance stage events when the engines being discarded have flamed out.
                var eventFloor = Math.Max(0, rocket.Engines.Where(engine => engine.Stage < lastStage)
                    .Select(engine => engine.Stage + 1).DefaultIfEmpty(0).Max());
                while (!stopped && Stage > eventFloor)
                {
                    var next = Stage - 1;
                    var drops = rocket.Separations.Where(item => item.Stage == next).ToArray();
                    var droppedEngines = rocket.Engines.Select((engine, i) => new { engine, i })
                        .Where(item => activated[item.i] && attached[item.engine.Part] &&
                            drops.Any(drop => InBranch(item.engine.Part, drop.Branch))).ToArray();
                    var anyRunning = rocket.Engines.Where((engine, i) => activated[i]).Any(HasFuel);
                    if (anyRunning && (droppedEngines.Length == 0 || droppedEngines.Any(item => HasFuel(item.engine)))) break;
                    Stage = next;
                    for (int p = 0; p < attached.Length; p++)
                        if (drops.Any(drop => InBranch(p, drop.Branch))) attached[p] = false;
                    for (int i = 0; i < activated.Length; i++)
                        if (rocket.Engines[i].Stage == Stage && Stage >= lastStage) activated[i] = true;
                }
                Thrust = Flow = 0;
                RemainingSeconds = double.PositiveInfinity;
                drains.Clear();
                Array.Clear(firing, 0, firing.Length);
                for (int i = 0; i < rocket.Engines.Length; i++)
                {
                    var engine = rocket.Engines[i];
                    if (!activated[i] || !HasFuel(engine) || (stopped && engine.AllowShutdown)) continue;
                    var fraction = stopped ? 1 : Math.Max(engine.MinimumThrottle, Math.Min(1, throttle));
                    var vacuumIsp = engine.Isp.Evaluate(0);
                    var flow = engine.VacuumThrust / (9.80665 * vacuumIsp) * fraction;
                    if (engine.ThrustCurve != null)
                    {
                        var main = engine.Propellants.First(prop => !prop.IgnoreForIsp && prop.Density > 0);
                        var remaining = main.Sources.Where(p => attached[p]).Sum(p => rocket.Parts[p].Tanks
                            .Select((tank, t) => tank.Resource == main.Resource ? amounts[p][t] : 0).Sum());
                        var initial = main.Sources.Sum(p => rocket.Parts[p].Tanks.Where(tank => tank.Resource == main.Resource).Sum(tank => tank.Amount));
                        flow *= Math.Max(0, engine.ThrustCurve.Evaluate(initial > 0 ? remaining / initial : 0));
                    }
                    var denominator = engine.Propellants.Where(prop => !prop.IgnoreForIsp).Sum(prop => prop.Ratio * prop.Density);
                    if (denominator <= 0 || flow <= 0) continue;
                    firing[i] = true;
                    Thrust += flow * 9.80665 * Math.Max(0, engine.Isp.Evaluate(pressure));
                    if (burned[i] > engine.BurnLimit) BeyondRating = true;
                    foreach (var prop in engine.Propellants)
                    {
                        var sources = Sources(prop);
                        var available = sources.Sum(source => amounts[source.part][source.tank]);
                        var rate = flow * prop.Ratio / denominator;
                        foreach (var source in sources)
                            drains.Add((source.part, source.tank, rate * amounts[source.part][source.tank] / available));
                        Flow += rate * prop.Density;
                    }
                }
                // Shared tanks must constrain the combined consumption of parallel engines.
                foreach (var group in drains.GroupBy(drain => (drain.part, drain.tank)))
                    RemainingSeconds = Math.Min(RemainingSeconds, amounts[group.Key.Item1][group.Key.Item2] / group.Sum(drain => drain.rate));
            }

            internal void Consume(double seconds)
            {
                foreach (var drain in drains)
                    amounts[drain.part][drain.tank] = Math.Max(0, amounts[drain.part][drain.tank] - drain.rate * seconds);
                for (int i = 0; i < rocket.Engines.Length; i++)
                    if (firing[i])
                    {
                        burned[i] += seconds;
                        if (burned[i] > rocket.Engines[i].BurnLimit + 1e-6) BeyondRating = true;
                    }
            }
        }
    }
}
