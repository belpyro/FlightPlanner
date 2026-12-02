using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;

namespace FlightPlanner
{
    internal static class SimpleAscent
    {
        internal const double Rad = Math.PI / 180;
        internal struct Vector
        {
            internal double X, Y, Z;
            internal Vector(double x, double y, double z) { X = x; Y = y; Z = z; }
            internal double Length => Math.Sqrt(Dot(this, this));
            internal Vector Unit => this * (1 / Math.Max(1e-30, Length));
            public static Vector operator +(Vector a, Vector b) => new Vector(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
            public static Vector operator -(Vector a, Vector b) => new Vector(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
            public static Vector operator *(Vector a, double b) => new Vector(a.X * b, a.Y * b, a.Z * b);
            internal static double Dot(Vector a, Vector b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
            internal static Vector Cross(Vector a, Vector b) => new Vector(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
        }

        internal sealed class Environment
        {
            internal double Radius, Mu, Rotation, Latitude, LaunchAltitude, AtmosphereHeight, SphereOfInfluence;
            internal double[] Pressure = Array.Empty<double>(), Density = Array.Empty<double>();
            internal double At(double[] table, double altitude)
            {
                if (table.Length == 0 || AtmosphereHeight <= 0 || altitude >= AtmosphereHeight) return 0;
                if (table.Length == 1) return table[0];
                var index = Math.Max(0, altitude / AtmosphereHeight * (table.Length - 1));
                var low = Math.Min(table.Length - 2, (int)index);
                return table[low] + (table[low + 1] - table[low]) * (index - low);
            }
            internal Vector LaunchDirection => new Vector(Math.Cos(Latitude), 0, Math.Sin(Latitude));
            internal Vector RotationVelocity(Vector r) => new Vector(-Rotation * r.Y, Rotation * r.X, 0);
        }

        internal sealed class Settings
        {
            internal int StopStage;
            internal double Apoapsis, Inclination, StartAltitude, StartVelocity, EndAltitude, FinalAngle, Shape;
            internal Settings Copy() => (Settings)MemberwiseClone();
            internal string ClipboardText() => string.Join("\n", new[]
            {
                "Ascent profile = Classic", "Automatic Altitude Turn = Off", "Skip Circularization = On",
                "Orbit altitude = " + (Apoapsis / 1000).ToString("F3", CultureInfo.InvariantCulture) + " km",
                "Orbit inc. = " + Inclination.ToString("F3", CultureInfo.InvariantCulture) + " deg",
                "Turn start altitude = " + (StartAltitude / 1000).ToString("F3", CultureInfo.InvariantCulture) + " km",
                "Turn start velocity = " + StartVelocity.ToString("F1", CultureInfo.InvariantCulture) + " m/s",
                "Turn end altitude = " + (EndAltitude / 1000).ToString("F3", CultureInfo.InvariantCulture) + " km",
                "Final flight path angle = " + FinalAngle.ToString("F3", CultureInfo.InvariantCulture) + " deg",
                "Turn shape = " + (Shape * 100).ToString("F3", CultureInfo.InvariantCulture) + " %",
                "Limit AoA = Off", "Corrective steering = Off", "Autostage = On",
                "Autostage stop at stage = " + StopStage.ToString(CultureInfo.InvariantCulture),
                "Pre / post stage delay = 0 s", "Limit acceleration = Off", "Limit throttle = Off",
                "Force roll = Off",
            });
        }

        internal sealed class Prediction
        {
            internal Settings Settings;
            internal double Range, Miss, PeakAltitude, DeltaV, Seconds, CutoffTime, CutoffAltitude, CutoffSpeed;
            internal double EntryAltitude, EntryRadialSpeed, EntrySpeed, MinimumTwr = double.PositiveInfinity;
            internal double FinalMass, Tolerance;
            internal bool Entered, Reached, BeyondRating, PoweredEntry;
            internal string Failure;
            internal readonly List<Ballistics.Point> Points = new List<Ballistics.Point>();
            internal Vector EntryPosition, EntryVelocity;
        }

        // Altitude-based manual pitch law, with the first altitude/speed trigger latching turn start.
        internal static double Pitch(Settings settings, double altitude, double actualStart)
        {
            if (altitude >= settings.EndAltitude) return settings.FinalAngle;
            var fraction = Math.Max(0, (altitude - actualStart) / (settings.EndAltitude - actualStart));
            return Math.Max(.01, Math.Min(89.99, 90 - Math.Pow(fraction, Math.Max(.1, settings.Shape)) * (90 - settings.FinalAngle)));
        }

        internal static Prediction Simulate(Environment body, SimpleRocket rocket, Settings settings, double targetRange,
            double azimuth, double minimumAltitude, double dragArea, int lastStage, double step,
            bool samples, CancellationToken cancellation)
        {
            var result = new Prediction { Settings = settings.Copy(), Tolerance = Math.Max(1000, targetRange * .001) };
            var fuel = new SimpleRocket.Fuel(rocket);
            var r = body.LaunchDirection * (body.Radius + body.LaunchAltitude);
            var v = body.RotationVelocity(r);
            var time = 0.0;
            var actualStart = body.LaunchAltitude;
            var turning = false;
            var stopped = false;
            var hasAscended = false;
            var lastSample = -10.0;
            var previousAp = body.LaunchAltitude;
            var previousThrottle = 1.0;
            var rates = new double[3];
            var rateCursor = 0;
            var previousStep = step;
            var target = GroundTarget(body.Latitude, targetRange / body.Radius, azimuth * Rad);
            var maxTime = Math.Min(200000, Math.Max(7200, 6 * Math.Sqrt(Math.Pow(body.Radius + settings.Apoapsis, 3) / body.Mu)));
            while (time < maxTime)
            {
                cancellation.ThrowIfCancellationRequested();
                var radius = r.Length;
                var altitude = radius - body.Radius;
                var radial = Vector.Dot(v, r) / radius;
                result.PeakAltitude = Math.Max(result.PeakAltitude, altitude);
                if (samples && time - lastSample >= 4)
                {
                    result.Points.Add(Point(body, r, time));
                    lastSample = time;
                }
                if (altitude > Ballistics.EntryAltitude) hasAscended = true;
                if (altitude < body.LaunchAltitude - 10 || radius > body.SphereOfInfluence)
                {
                    result.Failure = altitude < body.LaunchAltitude - 10 ? "Ракета не удержалась над поверхностью." : "Траектория вышла за сферу влияния.";
                    break;
                }
                var apogee = Apogee(body.Mu, r, v) - body.Radius;
                if (!stopped && apogee >= settings.Apoapsis)
                {
                    stopped = true;
                    result.CutoffTime = time;
                    result.CutoffAltitude = altitude;
                    result.CutoffSpeed = v.Length;
                }
                var throttle = 1.0;
                if (!stopped && time > 0)
                {
                    var rate = (apogee - previousAp) / (previousStep * Math.Max(.05, previousThrottle));
                    rates[rateCursor++ % rates.Length] = Math.Max(1, rate);
                    var risePerThrottle = rates.Sum() / rates.Length;
                    throttle = Math.Max(.05, Math.Min(1, (settings.Apoapsis - apogee) / Math.Max(1, risePerThrottle)));
                }
                previousAp = apogee;
                previousThrottle = throttle;
                fuel.Prepare(body.At(body.Pressure, altitude), throttle, stopped, lastStage);
                var mass = fuel.Mass;
                if (time == 0 && fuel.Thrust / mass <= body.Mu / (radius * radius))
                {
                    result.Failure = "Тяговооружённость на старте ≤ 1.";
                    break;
                }
                if (fuel.Thrust > 0)
                    result.MinimumTwr = Math.Min(result.MinimumTwr, fuel.Thrust * radius * radius / (mass * body.Mu));
                var relative = v - body.RotationVelocity(r);
                if (!turning && (altitude >= settings.StartAltitude || relative.Length >= settings.StartVelocity)) turning = true;
                if (!turning) actualStart = Math.Max(actualStart, altitude);
                var pitch = turning ? Pitch(settings, altitude, actualStart) : 90;
                var direction = Direction(body, settings, r, v, pitch);
                var dt = Math.Min(fuel.Thrust > 0 ? step : 5, fuel.RemainingSeconds);
                if (dt < 1e-7) dt = Math.Min(step, 1e-5);
                var thrustAcceleration = fuel.Thrust > 0 ? fuel.Thrust / Math.Max(.001, mass - fuel.Flow * dt / 2) : 0;
                var nextR = r;
                var nextV = v;
                Integrate(body, ref nextR, ref nextV, direction * thrustAcceleration, mass, dragArea, dt);
                var nextHeight = nextR.Length - body.Radius;
                if (hasAscended && nextHeight <= Ballistics.EntryAltitude && Vector.Dot(nextR, nextV) < 0)
                {
                    var low = 0.0;
                    var high = dt;
                    for (int i = 0; i < 30; i++)
                    {
                        var mid = (low + high) / 2;
                        var trialR = r;
                        var trialV = v;
                        Integrate(body, ref trialR, ref trialV, direction * thrustAcceleration, mass, dragArea, mid);
                        if (trialR.Length - body.Radius > Ballistics.EntryAltitude) low = mid;
                        else high = mid;
                    }
                    dt = (low + high) / 2;
                    nextR = r;
                    nextV = v;
                    Integrate(body, ref nextR, ref nextV, direction * thrustAcceleration, mass, dragArea, dt);
                    result.Entered = true;
                    result.PoweredEntry = fuel.Thrust > 0;
                }
                result.DeltaV += thrustAcceleration * dt;
                fuel.Consume(dt);
                r = nextR;
                v = nextV;
                time += dt;
                previousStep = dt;
                if (result.Entered) break;
                if (stopped && radial < 0 && altitude < Ballistics.EntryAltitude && !hasAscended) break;
            }
            result.FinalMass = fuel.Mass;
            result.BeyondRating = fuel.BeyondRating;
            result.Seconds = time;
            result.EntryPosition = r;
            result.EntryVelocity = v;
            result.EntryAltitude = r.Length - body.Radius;
            result.EntryRadialSpeed = Vector.Dot(r, v) / r.Length;
            result.EntrySpeed = v.Length;
            var fixedPosition = Fixed(body, r, time).Unit;
            result.Range = Angle(body.LaunchDirection, fixedPosition) * body.Radius;
            result.Miss = Angle(target, fixedPosition) * body.Radius;
            result.Reached = result.Entered && result.Miss <= result.Tolerance &&
                result.PeakAltitude >= minimumAltitude && !result.BeyondRating && !result.PoweredEntry;
            if (samples) result.Points.Add(Point(body, r, time));
            if (!result.Entered && result.Failure == null) result.Failure = "Нет нисходящего пересечения 100 км в расчётном полёте.";
            if (result.BeyondRating) result.Failure = "Длительность горения превышает известный лимит TestFlight.";
            if (result.PoweredEntry) result.Failure = "На входе в атмосферу двигатель продолжает горение.";
            return result;
        }

        private static Vector Direction(Environment body, Settings settings, Vector r, Vector v, double pitch)
        {
            var up = r.Unit;
            var east = new Vector(-r.Y, r.X, 0).Unit;
            var north = Vector.Cross(up, east).Unit;
            var cosineLatitude = Math.Sqrt(up.X * up.X + up.Y * up.Y);
            var sineAzimuth = Math.Max(-1, Math.Min(1, Math.Cos(settings.Inclination * Rad) / Math.Max(1e-12, cosineLatitude)));
            var northward = Math.Sqrt(Math.Max(0, 1 - sineAzimuth * sineAzimuth)) * (settings.Inclination < 0 ? -1 : 1);
            var radial = Vector.Dot(v, up);
            var horizontal = v - up * radial;
            var velocity = Math.Max(1e-8, v.Length);
            var radius = r.Length;
            var goal = body.Radius + settings.Apoapsis;
            var perpendicular = radius * horizontal.Length / velocity;
            var speed = goal > radius ? Math.Sqrt(2 * body.Mu * goal * (goal - radius) /
                (radius * (goal * goal - perpendicular * perpendicular))) : velocity;
            var targetHorizontal = speed * horizontal.Length / velocity;
            var desired = (east * sineAzimuth + north * northward) * targetHorizontal;
            var alternate = (east * sineAzimuth - north * northward) * targetHorizontal;
            var change = desired - horizontal;
            var other = alternate - horizontal;
            var chosen = other.Length < change.Length ? other : change;
            var surface = v - body.RotationVelocity(r);
            var surfaceHorizontal = surface - up * Vector.Dot(surface, up);
            var inclinationChange = desired - horizontal.Unit * targetHorizontal;
            if (surfaceHorizontal.Length / Math.Max(1e-12, inclinationChange.Length) < .05 &&
                Math.Abs(change.Length - other.Length) / Math.Max(1e-12, change.Length) < .05) chosen = change;
            var heading = chosen.Length > 1e-6 ? chosen.Unit : east;
            return up * Math.Sin(pitch * Rad) + heading * Math.Cos(pitch * Rad);
        }

        internal static double Apogee(double mu, Vector r, Vector v)
        {
            var radius = r.Length;
            var energy = Vector.Dot(v, v) / 2 - mu / radius;
            if (energy >= 0) return double.PositiveInfinity;
            var h = Vector.Cross(r, v).Length;
            var eccentricity = Math.Sqrt(Math.Max(0, 1 + 2 * energy * h * h / (mu * mu)));
            return -mu / (2 * energy) * (1 + eccentricity);
        }

        // Fourth-order Runge-Kutta in an inertial frame. Atmosphere co-rotates with the body.
        internal static void Integrate(Environment body, ref Vector r, ref Vector v, Vector thrust, double mass, double cdArea, double dt)
        {
            var a = Acceleration(body, r, v, thrust, mass, cdArea);
            var rb = r + v * (dt / 2);
            var vb = v + a * (dt / 2);
            var b = Acceleration(body, rb, vb, thrust, mass, cdArea);
            var rc = r + vb * (dt / 2);
            var vc = v + b * (dt / 2);
            var c = Acceleration(body, rc, vc, thrust, mass, cdArea);
            var rd = r + vc * dt;
            var vd = v + c * dt;
            var d = Acceleration(body, rd, vd, thrust, mass, cdArea);
            r += (v + vb * 2 + vc * 2 + vd) * (dt / 6);
            v += (a + b * 2 + c * 2 + d) * (dt / 6);
        }

        private static Vector Acceleration(Environment body, Vector r, Vector v, Vector thrust, double mass, double cdArea)
        {
            var radius = r.Length;
            var relative = v - body.RotationVelocity(r);
            var drag = .5 * body.At(body.Density, radius - body.Radius) * cdArea * relative.Length / mass;
            return thrust - r * (body.Mu / (radius * radius * radius)) - relative * drag;
        }

        private static Vector GroundTarget(double latitude, double angle, double azimuth) => new Vector(
            Math.Cos(latitude) * Math.Cos(angle) - Math.Sin(latitude) * Math.Cos(azimuth) * Math.Sin(angle),
            Math.Sin(azimuth) * Math.Sin(angle),
            Math.Sin(latitude) * Math.Cos(angle) + Math.Cos(latitude) * Math.Cos(azimuth) * Math.Sin(angle));
        private static Vector Fixed(Environment body, Vector r, double t) => new Vector(
            r.X * Math.Cos(body.Rotation * t) + r.Y * Math.Sin(body.Rotation * t),
            r.Y * Math.Cos(body.Rotation * t) - r.X * Math.Sin(body.Rotation * t), r.Z);
        internal static double GroundDifference(Environment body, Prediction first, Prediction second) =>
            body.Radius * Angle(Fixed(body, first.EntryPosition, first.Seconds).Unit,
                Fixed(body, second.EntryPosition, second.Seconds).Unit);
        private static double Angle(Vector a, Vector b) => Math.Atan2(Vector.Cross(a, b).Length, Vector.Dot(a, b));
        private static Ballistics.Point Point(Environment body, Vector r, double time) => new Ballistics.Point
            { Time = time, Range = body.Radius * Angle(body.LaunchDirection, Fixed(body, r, time).Unit), Altitude = r.Length - body.Radius };
    }
}
