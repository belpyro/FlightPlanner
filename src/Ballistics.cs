using System;
using System.Collections.Generic;
using System.Threading;

namespace FlightPlanner
{
    // Impulsive launch and two-body coast to a ground target at a fixed entry altitude.
    // This calculator has no dependency on KSP or MechJeb.
    internal static class Ballistics
    {
        internal const double EntryAltitude = 100000;
        private const double Rad = Math.PI / 180;

        internal struct Point
        {
            internal double Time, Altitude, Range;
        }

        internal sealed class Trajectory
        {
            internal double DeltaV, LaunchSpeed, LaunchAngle, LaunchAzimuth, EntrySpeed, EntryAngle;
            internal double Seconds, Range, Apogee, Perigee, Inclination;
            internal readonly List<Point> Points = new List<Point>();
        }

        private sealed class Arc
        {
            internal double Parameter, Eccentricity, Axis, StartAnomaly, EndAnomaly, Seconds;
            internal double RadialSpeed, TangentialSpeed, DeltaV, Apogee, TangentX, TangentY, TangentZ;
        }

        internal static Trajectory Calculate(double radius, double mu, double launchAltitude, double rotation,
            double latitude, double azimuth, double range, double minimumAltitude, CancellationToken cancellation)
        {
            if (!Finite(radius) || !Finite(mu) || radius <= 0 || mu <= 0 || !Finite(launchAltitude) ||
                launchAltitude <= -radius || launchAltitude >= EntryAltitude || !Finite(rotation) ||
                !Finite(latitude) || Math.Abs(latitude) > Math.PI / 2 || !Finite(azimuth) ||
                !Finite(range) || range <= 0 || range >= Math.PI * radius ||
                !Finite(minimumAltitude) || minimumAltitude < 0)
                throw new ArgumentException("Проверь радиус тела, дальность, высоту и направление броска.");

            var startRadius = radius + launchAltitude;
            var endRadius = radius + EntryAltitude;
            var requiredApogee = radius + Math.Max(minimumAltitude, EntryAltitude + 1);
            var cosLat = Math.Cos(latitude);
            var sinLat = Math.Sin(latitude);
            var groundAngle = range / radius;
            var bearing = azimuth * Rad;
            var targetX = cosLat * Math.Cos(groundAngle) - sinLat * Math.Cos(bearing) * Math.Sin(groundAngle);
            var targetY = Math.Sin(bearing) * Math.Sin(groundAngle);
            var targetZ = sinLat * Math.Cos(groundAngle) + cosLat * Math.Cos(bearing) * Math.Sin(groundAngle);

            Func<double, double, Arc> transfer = (arrival, shape) =>
            {
                cancellation.ThrowIfCancellationRequested();
                var turn = rotation * arrival;
                var x = targetX * Math.Cos(turn) - targetY * Math.Sin(turn);
                var y = targetX * Math.Sin(turn) + targetY * Math.Cos(turn);
                var cosine = Clamp(cosLat * x + sinLat * targetZ);
                var tx = x - cosLat * cosine;
                var ty = y;
                var tz = targetZ - sinLat * cosine;
                var sine = Math.Sqrt(tx * tx + ty * ty + tz * tz);
                if (sine < 1e-12)
                    throw new InvalidOperationException("Направление броска вырождено. Измени дальность или азимут.");
                var arc = TransferAtShape(mu, startRadius, endRadius, Math.Atan2(sine, cosine), requiredApogee,
                    rotation * startRadius * cosLat * ty / sine, rotation * startRadius * cosLat, shape);
                arc.TangentX = tx / sine;
                arc.TangentY = ty / sine;
                arc.TangentZ = tz / sine;
                return arc;
            };

            Func<double, Arc> solve = shape =>
            {
                // Match the conic flight time to the rotating destination's arrival epoch.
                var low = 0.0;
                var high = Math.Max(60, transfer(0, shape).Seconds);
                var arc = transfer(high, shape);
                for (int i = 0; arc.Seconds > high && i < 40; i++)
                {
                    high *= 2;
                    arc = transfer(high, shape);
                }
                if (arc.Seconds > high)
                    throw new InvalidOperationException("Не удалось согласовать время полёта с вращением тела.");
                for (int i = 0; i < 64; i++)
                {
                    var time = (low + high) / 2;
                    arc = transfer(time, shape);
                    if (arc.Seconds > time) low = time;
                    else high = time;
                }
                arc = transfer((low + high) / 2, shape);
                if (!Finite(arc.Seconds) || arc.Seconds <= 0 ||
                    Math.Abs(arc.Seconds - (low + high) / 2) > .01)
                    throw new InvalidOperationException("Не удалось согласовать точку входа и время полёта.");
                return arc;
            };
            Func<double, Arc> trySolve = shape =>
            {
                try { return solve(shape); }
                catch (InvalidOperationException) { return null; }
            };

            // Search conic shapes, then refine the least-impulse bracket.
            // Shape zero is the lowest permitted apogee, one approaches escape.
            const int intervals = 48;
            const double maxShape = .999;
            Arc candidate = null;
            var bestIndex = -1;
            for (int i = 0; i <= intervals; i++)
            {
                var arc = trySolve(maxShape * i / intervals);
                if (arc == null || (candidate != null && arc.DeltaV >= candidate.DeltaV)) continue;
                candidate = arc;
                bestIndex = i;
            }
            if (candidate == null)
                throw new InvalidOperationException("Не удалось найти баллистическую траекторию с заданными параметрами.");
            var lowerShape = maxShape * Math.Max(0, bestIndex - 1) / intervals;
            var upperShape = maxShape * Math.Min(intervals, bestIndex + 1) / intervals;
            for (int i = 0; i < 48; i++)
            {
                var left = lowerShape + (upperShape - lowerShape) / 3;
                var right = upperShape - (upperShape - lowerShape) / 3;
                var leftArc = trySolve(left);
                var rightArc = trySolve(right);
                var leftCost = leftArc?.DeltaV ?? double.PositiveInfinity;
                var rightCost = rightArc?.DeltaV ?? double.PositiveInfinity;
                if (leftCost < candidate.DeltaV) candidate = leftArc;
                if (rightCost < candidate.DeltaV) candidate = rightArc;
                if (leftCost < rightCost) upperShape = right;
                else lowerShape = left;
            }

            var horizontal = Math.Sqrt(Math.Max(0, candidate.DeltaV * candidate.DeltaV -
                candidate.RadialSpeed * candidate.RadialSpeed));
            var momentum = Math.Sqrt(mu * candidate.Parameter);
            var entryRadial = mu / momentum * candidate.Eccentricity * Math.Sin(candidate.EndAnomaly);
            var result = new Trajectory
            {
                DeltaV = candidate.DeltaV,
                LaunchSpeed = Math.Sqrt(candidate.RadialSpeed * candidate.RadialSpeed +
                    candidate.TangentialSpeed * candidate.TangentialSpeed),
                LaunchAngle = Math.Atan2(candidate.RadialSpeed, horizontal) / Rad,
                LaunchAzimuth = (Math.Atan2(candidate.TangentialSpeed * candidate.TangentY -
                    rotation * startRadius * cosLat, candidate.TangentialSpeed *
                    (-sinLat * candidate.TangentX + cosLat * candidate.TangentZ)) / Rad + 360) % 360,
                EntrySpeed = Math.Sqrt(mu * (2 / endRadius - 1 / candidate.Axis)),
                EntryAngle = Math.Atan2(entryRadial, momentum / endRadius) / Rad,
                Seconds = candidate.Seconds, Range = range, Apogee = candidate.Apogee - radius,
                Perigee = candidate.Parameter / (1 + candidate.Eccentricity) - radius,
                Inclination = Math.Acos(Clamp(cosLat * candidate.TangentY)) / Rad,
            };
            var anomalies = new List<double>();
            for (int i = 0; i <= 192; i++)
                anomalies.Add(candidate.StartAnomaly + (candidate.EndAnomaly - candidate.StartAnomaly) * i / 192);
            anomalies.Add(Math.PI);
            anomalies.Sort();
            var startMean = MeanAnomaly(candidate.StartAnomaly, candidate.Eccentricity);
            var timeScale = Math.Sqrt(candidate.Axis * candidate.Axis * candidate.Axis / mu);
            foreach (var anomaly in anomalies)
            {
                var time = (MeanAnomaly(anomaly, candidate.Eccentricity) - startMean) * timeScale;
                var angle = anomaly - candidate.StartAnomaly;
                var x = cosLat * Math.Cos(angle) + candidate.TangentX * Math.Sin(angle);
                var y = candidate.TangentY * Math.Sin(angle);
                var z = sinLat * Math.Cos(angle) + candidate.TangentZ * Math.Sin(angle);
                var fixedX = x * Math.Cos(rotation * time) + y * Math.Sin(rotation * time);
                var fixedY = y * Math.Cos(rotation * time) - x * Math.Sin(rotation * time);
                var dot = Clamp(cosLat * fixedX + sinLat * z);
                var cross = Math.Sqrt(Math.Pow(sinLat * fixedX - cosLat * z, 2) + fixedY * fixedY);
                result.Points.Add(new Point
                {
                    Time = time, Range = radius * Math.Atan2(cross, dot),
                    Altitude = candidate.Parameter / (1 + candidate.Eccentricity * Math.Cos(anomaly)) - radius,
                });
            }
            result.Range = result.Points[result.Points.Count - 1].Range;
            if (!Finite(result.DeltaV) || result.EntryAngle >= 0 || Math.Abs(result.Range - range) > 1 ||
                result.Apogee < minimumAltitude - .01)
                throw new InvalidOperationException("Проверка баллистической траектории не пройдена.");
            return result;
        }

        private static Arc TransferAtShape(double mu, double start, double end, double angle, double minimumApogee,
            double rotationAlongTrack, double rotationSpeed, double shape)
        {
            var sine = Math.Sin(angle);
            var chord = 2 * Math.Pow(Math.Sin(angle / 2), 2);
            var ratio = start / end;
            // tan(elevation) bounds enforce an ascending launch and descending, bound arrival.
            var low = Math.Max(0, (1 - ratio) * sine / chord) + 1e-9;
            var high = (sine + Math.Sqrt(2 * chord * ratio)) / chord;
            high -= Math.Max(1, high) * 1e-10;
            Func<double, Arc> evaluate = tangent =>
            {
                var p = start * chord / (ratio - Math.Cos(angle) + tangent * sine);
                var aCos = p / start - 1;
                var aSin = p / start * tangent;
                var e = Math.Sqrt(aCos * aCos + aSin * aSin);
                var axis = p / (1 - e * e);
                var vt = Math.Sqrt(mu * p) / start;
                return new Arc
                {
                    Parameter = p, Eccentricity = e, Axis = axis,
                    StartAnomaly = Math.Atan2(aSin, aCos), RadialSpeed = vt * tangent, TangentialSpeed = vt,
                    Apogee = axis * (1 + e),
                    DeltaV = Math.Sqrt(Math.Max(0, vt * vt * (1 + tangent * tangent) +
                        rotationSpeed * rotationSpeed - 2 * vt * rotationAlongTrack)),
                };
            };
            if (evaluate(low).Apogee < minimumApogee)
            {
                var lower = low;
                var upper = high;
                if (evaluate(upper).Apogee < minimumApogee)
                    throw new InvalidOperationException("Не удалось построить бросок с заданным апогеем.");
                for (int i = 0; i < 64; i++)
                {
                    var mid = (lower + upper) / 2;
                    if (evaluate(mid).Apogee < minimumApogee) lower = mid;
                    else upper = mid;
                }
                low = upper;
            }
            var best = evaluate(low + (high - low) * shape);
            best.EndAnomaly = best.StartAnomaly + angle;
            best.Seconds = Math.Sqrt(best.Axis * best.Axis * best.Axis / mu) *
                (MeanAnomaly(best.EndAnomaly, best.Eccentricity) - MeanAnomaly(best.StartAnomaly, best.Eccentricity));
            return best;
        }

        private static double MeanAnomaly(double anomaly, double eccentricity)
        {
            var eccentric = Math.Atan2(Math.Sqrt((1 - eccentricity) * (1 + eccentricity)) * Math.Sin(anomaly),
                eccentricity + Math.Cos(anomaly));
            if (eccentric < 0) eccentric += 2 * Math.PI;
            return eccentric - eccentricity * Math.Sin(eccentric);
        }

        private static double Clamp(double value) => Math.Max(-1, Math.Min(1, value));
        private static bool Finite(double value) => !double.IsNaN(value) && !double.IsInfinity(value);
    }
}
