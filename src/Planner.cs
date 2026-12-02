using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using MechJebLib.FuelFlowSimulation;
using MechJebLib.Functions;
using MechJebLib.Primitives;
using MechJebLib.PSG;
using MechJebLib.TwoBody;

namespace FlightPlanner
{
    internal sealed class Site
    {
        internal const double Rad = Math.PI / 180;
        internal double Radius, Mu, Atmosphere, Density, ScaleHeight, AngularSpeed, Latitude, Longitude, Altitude;
        internal V3 Direction => Astro.RhatFromLatLng(Latitude, Longitude);
        internal V3 Position => Direction * (Radius + Altitude);
        internal V3 Rotation => AngularSpeed * V3.northpole;
    }

    internal sealed class Target
    {
        internal double Periapsis, Apoapsis, Inclination, Range, MinimumAltitude;
        internal double Azimuth = 90;
        internal double? Lan;
        internal double DragArea, QAlpha;
        internal int LastStage;
        internal List<int> Fixed = new List<int>(), Unguided = new List<int>();
        internal int CoastStage = -1, CoastLocation = -1;
        internal double MaxCoast = 450;
        internal bool Ballistic => Range > 0;
        internal Target WithApsides(double pe, double ap)
        {
            var copy = (Target)MemberwiseClone();
            copy.Periapsis = pe;
            copy.Apoapsis = ap;
            return copy;
        }
    }

    internal sealed class Leg
    {
        internal int Stage;
        internal double Used, Available, Seconds, IgnitionTwr;
    }

    internal struct Sample
    {
        internal double Time, Altitude, Range;
    }

    internal sealed class Result
    {
        internal Target Target;
        internal Ballistics.Trajectory Ballistic;
        internal SimpleOptimizer.Solution Simple;
        internal double Required, Available, Periapsis, Apoapsis, Inclination, Lan, Seconds, Range, CutoffSpeed, Cutoff;
        internal double PeakAltitude, PropellantDeficit, TerminalReserve;
        internal bool Reached, MatchedOrbit;
        internal readonly List<Leg> Stages = new List<Leg>();
        internal readonly List<Sample> Samples = new List<Sample>();
        internal bool HasFuel => PropellantDeficit <= 1 && Stages.All(stage => stage.Used <= stage.Available + 1);
    }

    internal static class Planner
    {
        internal const double MinimumStageDeltaV = 40;

        internal static Result Calculate(Site site, Target target, List<FuelStats> vacuum, List<FuelStats> atmosphere,
            CancellationToken cancellation)
        {
            if (target.Ballistic) return CalculateBallistic(site, target, cancellation);
            var logical = MakeLogicalPlan(vacuum, target);
            var plan = FlightPlan.FromLogicalPlan(logical, vacuum, atmosphere, MinimumStageDeltaV);
            if (plan == null || !plan.Stages.Any(stage => stage.StageType == StageType.BURN))
                throw new InvalidOperationException("MechJeb не нашёл ступеней с тягой.");
            return Solve(site, target, plan, cancellation);
        }

        private static LogicalPlan MakeLogicalPlan(List<FuelStats> vacuum, Target target)
        {
            var editor = new PlanEditor(new LogicalPlan(), vacuum, MinimumStageDeltaV);
            for (int i = 0; i < editor.BurnRows.Count; i++)
            {
                var stage = editor.BurnRows[i].KSPStage;
                editor.SetGuided(i, !target.Unguided.Contains(stage));
                editor.SetFullBurn(i, target.Fixed.Contains(stage));
            }
            var last = editor.BurnRows.FindLastIndex(row => row.KSPStage >= target.LastStage);
            if (last < 0) throw new InvalidOperationException("MechJeb не нашёл ступеней с тягой.");
            editor.EndAt(last);
            if (target.CoastStage >= 0)
            {
                var row = editor.Rows.Find(item => item.KSPStage == target.CoastStage);
                var slot = editor.Slots.ToList().FindIndex(item => row != null && item.VacIndex == row.VacIndex &&
                    item.Kind == PlanEditor.CoastKind.BEFORE);
                if (slot < 0 || !editor.SetCoast(editor.Slots[slot]))
                    throw new InvalidOperationException("Пауза перед указанной ступенью недоступна.");
            }
            return editor.Plan();
        }

        internal static Result CalculateBallistic(Site site, Target target, CancellationToken cancellation)
        {
            var trajectory = Ballistics.Calculate(site.Radius, site.Mu, site.Altitude, site.AngularSpeed,
                site.Latitude, target.Azimuth, target.Range, target.MinimumAltitude, cancellation);
            var result = new Result
            {
                Target = target, Ballistic = trajectory, Required = trajectory.DeltaV,
                Periapsis = trajectory.Perigee, Apoapsis = trajectory.Apogee, PeakAltitude = trajectory.Apogee,
                Seconds = trajectory.Seconds, Range = trajectory.Range, Inclination = trajectory.Inclination,
                Reached = Math.Abs(trajectory.Range - target.Range) <= 1 &&
                    trajectory.Apogee >= target.MinimumAltitude - .01,
            };
            result.Samples.AddRange(trajectory.Points.Select(point => new Sample
                { Time = point.Time, Range = point.Range, Altitude = point.Altitude }));
            return result;
        }

        private static Result Solve(Site site, Target target, FlightPlan original, CancellationToken cancellation)
        {
            cancellation.ThrowIfCancellationRequested();
            var plan = original.DeepCopy();
            var r0 = site.Position;
            var radius = site.Radius;
            var builder = Ascent.Builder()
                .Initial(r0, V3.Cross(site.Rotation, r0), site.Direction, 0, site.Mu, radius)
                .SetTarget(radius + target.Periapsis, radius + target.Apoapsis,
                    radius + target.Periapsis,
                    target.Inclination * Site.Rad, (target.Lan ?? 0) * Site.Rad, 0, 0,
                    original.Stages.All(stage => !stage.AllowShutdown), target.Lan.HasValue, false)
                .AerodynamicConstants(.5, target.DragArea, site.Density, target.QAlpha, 0, site.ScaleHeight, site.Rotation)
                .OptimizerTimeout(4500).FlightPlan(plan);

            var coastFollows = false;
            for (int i = plan.Stages.Count - 1; i >= 0; i--)
            {
                var stage = plan.Stages[i];
                if (stage.Done) continue;
                var stat = stage.FuelStats;
                var start = stat.StartMass * 1000;
                var end = stat.EndMass * 1000;
                if (stage.StageType == StageType.BURN)
                {
                    builder.AddStage(start, end, stat.MaxThrust * 1000, stat.Isp, stage.KSPStage, stage.MJStage,
                        stage.Unguided, stage.AllowShutdown, coastFollows, stage.AtmoISP,
                        stat.MinThrust / stat.MaxThrust, i);
                    coastFollows = false;
                }
                else
                {
                    if (stage.StageType == StageType.COAST_BEFORE) end = start;
                    if (stage.StageType == StageType.COAST_AFTER) start = end;
                    coastFollows = i < plan.Stages.Count - 1;
                    builder.AddCoast(start, end, 0, target.MaxCoast, stage.KSPStage, stage.MJStage,
                        stage.Unguided, coastFollows, i);
                }
            }

            var job = builder.Build();
            if (!job.TryStartJob(null)) throw new InvalidOperationException("Не удалось запустить решатель MechJeb.");
            using (cancellation.Register(job.Cancel))
            {
                job.CancelAfter(TimeSpan.FromSeconds(15));
                while (job.IsRunning) Thread.Sleep(10);
                cancellation.ThrowIfCancellationRequested();
                var optimizer = job.GetOptimizer();
                if (optimizer == null || !optimizer.Success() || optimizer.Solution == null)
                    throw new InvalidOperationException(job.Exception?.GetBaseException().Message ?? "Решатель PSG не сошёлся.");
                using (var solution = optimizer.Solution)
                {
                    if (!solution.Normalized) return Read(site, target, solution, original);
                    using (var physical = solution.DeNormalized()) return Read(site, target, physical, original);
                }
            }
        }

        private static Result Read(Site site, Target target, Solution solution, FlightPlan original)
        {
            var terminal = solution.TerminalStateVectors();
            var r = terminal.Item1;
            var v = terminal.Item2;
            var elements = Astro.KeplerianFromStateVectors(site.Mu, r, v);
            var result = new Result
            {
                Target = target,
                Seconds = solution.Tf - solution.T0,
                Periapsis = elements.Item1 * (1 - elements.Item2) - site.Radius,
                Apoapsis = elements.Item1 * (1 + elements.Item2) - site.Radius,
                Inclination = elements.Item3 / Site.Rad, Lan = (elements.Item4 / Site.Rad + 360) % 360,
                Cutoff = r.magnitude - site.Radius, CutoffSpeed = v.magnitude,
            };
            var phases = new Dictionary<int, Leg>();
            var budgets = new Dictionary<int, double>();
            foreach (var stage in solution.FlightPlan.Stages.Where(stage => stage.StageType == StageType.BURN))
                budgets[stage.MJStage] = stage.FuelStats.DeltaV;
            for (int i = 0; i < solution.Segments; i++)
            {
                if (solution.CoastPhase(i)) continue;
                var index = solution.MJPhase(i);
                if (!phases.TryGetValue(index, out var leg))
                {
                    var start = solution.StartTime(i);
                    var phase = solution.Phases[i];
                    var radius = solution.R(start).magnitude;
                    leg = new Leg
                    {
                        Stage = solution.KSPStage(i), Available = budgets[index],
                        IgnitionTwr = phase.Mdot * phase.VexCurrent * radius * radius / (phase.M0 * site.Mu),
                    };
                    phases.Add(index, leg);
                    result.Stages.Add(leg);
                }
                leg.Used += solution.DV(solution.StartTime(i), i);
                leg.Seconds += solution.EndTime(i) - solution.StartTime(i);
            }
            result.Required = result.Stages.Sum(stage => stage.Used);
            result.Available = budgets.Values.Sum();
            var terminalPhase = solution.Phases.Last(phase => !phase.Coast);
            // The optimizer can relax its terminal mass bound while finding a trajectory.
            // Measure reserve against the fuel-flow mass of the unmodified stage.
            var terminalStage = original.Stages.Single(stage =>
                stage.StageType == StageType.BURN && stage.MJStage == terminalPhase.MJPhase);
            var burnoutMass = terminalStage.FuelStats.EndMass * 1000;
            var finalMass = solution.M(solution.Tf);
            result.PropellantDeficit = Math.Max(0, burnoutMass - finalMass);
            result.TerminalReserve = terminalStage.FuelStats.Isp * StageSizing.StandardGravity * Math.Log(finalMass / burnoutMass);
            for (int i = 0; i <= 96; i++)
            {
                var t = result.Seconds * i / 96;
                AddPoint(site, result, t, solution.R(t + solution.T0));
            }
            result.MatchedOrbit = Math.Abs(result.Periapsis - target.Periapsis) <= 1000 &&
                Math.Abs(result.Apoapsis - target.Apoapsis) <= 1000 &&
                Math.Abs(result.Inclination - target.Inclination) <= .05 &&
                (!target.Lan.HasValue || Math.Abs((result.Lan - target.Lan.Value + 540) % 360 - 180) <= .05);
            result.Reached = result.HasFuel && result.MatchedOrbit;
            CoastOneOrbit(site, result, r, v);
            return result;
        }

        private static void CoastOneOrbit(Site site, Result result, V3 r, V3 v)
        {
            if (result.Periapsis < site.Atmosphere) return;
            var period = Astro.PeriodFromStateVectors(site.Mu, r, v);
            if (double.IsNaN(period) || double.IsInfinity(period) || period <= 0) return;
            for (int i = 1; i <= 128; i++)
            {
                var t = period * i / 128;
                AddPoint(site, result, result.Seconds + t, Shepperd.Solve(site.Mu, t, r, v).Item1);
            }
        }

        private static void AddPoint(Site site, Result result, double t, V3 inertial)
        {
            var fixedPosition = Q3.AngleAxis(-t * site.AngularSpeed, V3.northpole) * inertial;
            var range = site.Radius * Math.Acos(ClampCos(V3.Dot(site.Direction, fixedPosition.normalized)));
            var altitude = inertial.magnitude - site.Radius;
            result.Range = Math.Max(result.Range, range);
            result.PeakAltitude = Math.Max(result.PeakAltitude, altitude);
            result.Samples.Add(new Sample { Time = t, Range = range, Altitude = altitude });
        }

        private static double ClampCos(double x) => Math.Max(-1, Math.Min(1, x));
    }
}
