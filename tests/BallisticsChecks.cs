using System;
using System.Linq;
using System.Threading;
using FlightPlanner;

internal static class BallisticsChecks
{
    private const double Radius = 6371010, Mu = 3.9860043543609598e14;
    private const double Latitude = 28.53207616775 * Math.PI / 180;
    private const double Rotation = 2 * Math.PI / 86164.09053984;

    private struct State
    {
        internal double X, Y, Vx, Vy;
    }

    private static int Main()
    {
        foreach (var bearing in new[] { 90.0, 0.0, 270.0 })
            Verify(7500000, 140000, Rotation, bearing);
        Verify(7500000, 2000000, Rotation, 90);
        Verify(10000, 140000, Rotation, 90);
        Verify(1000, 0, Rotation, 90);
        Verify(7500000, 140000, 0, 90);
        var east = Ballistics.Calculate(Radius, Mu, 37, Rotation, Latitude, 90, 7500000, 140000, CancellationToken.None);
        var west = Ballistics.Calculate(Radius, Mu, 37, Rotation, Latitude, 270, 7500000, 140000, CancellationToken.None);
        Require(east.DeltaV < west.DeltaV, "Surface rotation must favor the eastward throw.");
        var still = Ballistics.Calculate(Radius, Mu, 37, 0, Latitude, 90, 7500000, 140000, CancellationToken.None);
        var angle = 7500000 / Radius;
        var ratio = (Radius + 37) / (Radius + 100000);
        var d = ratio - Math.Cos(angle);
        var expected = Math.Sqrt(Mu / (Radius + 37) * 2 * (1 - Math.Cos(angle)) /
            (d + Math.Sqrt(d * d + Math.Sin(angle) * Math.Sin(angle))));
        Require(Math.Abs(still.DeltaV - expected) < .01, "The optimum must match the analytic minimum-speed transfer.");
        try
        {
            Ballistics.Calculate(Radius, Mu, 37, Rotation, Latitude, 90, Math.PI * Radius, 140000, CancellationToken.None);
            throw new Exception("An antipodal range must be rejected.");
        }
        catch (ArgumentException) { }
        using (var cancel = new CancellationTokenSource())
        {
            cancel.Cancel();
            try
            {
                Ballistics.Calculate(Radius, Mu, 37, Rotation, Latitude, 90, 7500000, 140000, cancel.Token);
                throw new Exception("Cancellation must stop the calculation.");
            }
            catch (OperationCanceledException) { }
        }
        Console.WriteLine("Independent ballistic integration and entry checks passed.");
        return 0;
    }

    private static void Verify(double range, double minimum, double rotation, double bearing)
    {
        var solution = Ballistics.Calculate(Radius, Mu, 37, rotation, Latitude, bearing, range, minimum, CancellationToken.None);
        Console.WriteLine($"Ballistic {range / 1000:F0} km, bearing {bearing:F0}: " +
            $"{solution.DeltaV:F1} m/s, angle {solution.LaunchAngle:F2}°, azimuth {solution.LaunchAzimuth:F2}°, " +
            $"Ap {solution.Apogee / 1000:F1} km, {solution.Seconds:F1} s");
        Require(Math.Abs(solution.Range - range) < 1, "Range must be measured at the entry point.");
        Require(Math.Abs(solution.Points.Last().Altitude - 100000) < .01, "The coast must end at 100 km.");
        Require(solution.Apogee >= minimum - .01, "The minimum apogee constraint must be satisfied.");
        Require(solution.Perigee < 37, "The throw must be suborbital.");
        Require(solution.EntryAngle < 0, "Entry must be descending.");
        Require(solution.Points.Last().Altitude < solution.Points[solution.Points.Count - 2].Altitude,
            "The final sample must be on the descending branch.");
        Require(Math.Abs(solution.Points.Max(p => p.Altitude) - solution.Apogee) < .01,
            "The chart must contain the actual apogee.");

        // Independently integrate Newton's acceleration from the returned launch velocity.
        var vr = solution.DeltaV * Math.Sin(solution.LaunchAngle * Math.PI / 180);
        var vt = Math.Sqrt(solution.LaunchSpeed * solution.LaunchSpeed - vr * vr);
        var state = new State { X = Radius + 37, Vx = vr, Vy = vt };
        var time = 0.0;
        var peak = 37.0;
        var crossed = false;
        while (time < solution.Seconds + 2)
        {
            var next = Step(state, .5);
            var height = Math.Sqrt(next.X * next.X + next.Y * next.Y) - Radius;
            peak = Math.Max(peak, height);
            if (height >= 100000) crossed = true;
            if (crossed && height < 100000)
            {
                var lo = 0.0;
                var hi = .5;
                for (int i = 0; i < 35; i++)
                {
                    var mid = (lo + hi) / 2;
                    var trial = Step(state, mid);
                    if (Math.Sqrt(trial.X * trial.X + trial.Y * trial.Y) - Radius > 100000) lo = mid;
                    else hi = mid;
                }
                state = Step(state, (lo + hi) / 2);
                time += (lo + hi) / 2;
                break;
            }
            state = next;
            time += .5;
        }
        Require(crossed && Math.Abs(time - solution.Seconds) < .01, "Newton integration must reproduce entry time.");
        Require(Math.Abs(peak - solution.Apogee) < 2, "Newton integration must reproduce apogee.");
        var entrySpeed = Math.Sqrt(state.Vx * state.Vx + state.Vy * state.Vy);
        Require(Math.Abs(entrySpeed - solution.EntrySpeed) < .01, "Newton integration must reproduce entry speed.");
        var angle = range / Radius;
        var azimuth = bearing * Math.PI / 180;
        var targetX = Math.Cos(Latitude) * Math.Cos(angle) - Math.Sin(Latitude) * Math.Cos(azimuth) * Math.Sin(angle);
        var targetY = Math.Sin(azimuth) * Math.Sin(angle);
        var targetZ = Math.Sin(Latitude) * Math.Cos(angle) + Math.Cos(Latitude) * Math.Cos(azimuth) * Math.Sin(angle);
        var endX = targetX * Math.Cos(rotation * time) - targetY * Math.Sin(rotation * time);
        var expectedArc = Math.Acos(Math.Max(-1, Math.Min(1, Math.Cos(Latitude) * endX + Math.Sin(Latitude) * targetZ)));
        Require(Math.Abs(Math.Atan2(state.Y, state.X) - expectedArc) * Radius < 1,
            "Newton integration must reach the rotating surface target.");
    }

    private static State Derivative(State s)
    {
        var r = Math.Sqrt(s.X * s.X + s.Y * s.Y);
        return new State { X = s.Vx, Y = s.Vy, Vx = -Mu * s.X / (r * r * r), Vy = -Mu * s.Y / (r * r * r) };
    }

    private static State Add(State s, State d, double dt) => new State
        { X = s.X + d.X * dt, Y = s.Y + d.Y * dt, Vx = s.Vx + d.Vx * dt, Vy = s.Vy + d.Vy * dt };

    private static State Step(State state, double dt)
    {
        var a = Derivative(state);
        var b = Derivative(Add(state, a, dt / 2));
        var c = Derivative(Add(state, b, dt / 2));
        var d = Derivative(Add(state, c, dt));
        return Add(state, new State
        {
            X = (a.X + 2 * b.X + 2 * c.X + d.X) / 6,
            Y = (a.Y + 2 * b.Y + 2 * c.Y + d.Y) / 6,
            Vx = (a.Vx + 2 * b.Vx + 2 * c.Vx + d.Vx) / 6,
            Vy = (a.Vy + 2 * b.Vy + 2 * c.Vy + d.Vy) / 6,
        }, dt);
    }

    private static void Require(bool condition, string message)
    {
        if (!condition) throw new Exception(message);
    }
}
